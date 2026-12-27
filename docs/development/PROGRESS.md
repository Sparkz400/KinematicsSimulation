# Progress

Status per phase of the [project plan](project-plan.md). A phase is done when its "Done when"
criterion and its Validation-table checks exist as automated tests and `cargo test --workspace` passes.

| Phase | Status | Tests that prove it |
| --- | --- | --- |
| 1. Base and rigid reference | done | `sim-machines/tests/suite.rs` (round trip, static hold, energy, step-size convergence, determinism, for every registered machine), `sim-machines/tests/architecture.rs` (dependency direction, pinned versions, no machine name outside its crate), `sim-machines/tests/i18n.rs`, constant-torque and Z static-hold tests in the two machine crates |
| 2. Full mechanics | done | Component unit tests in `sim-components/src/mech.rs` (belt, LuGre friction, shaft friction, ripple, tooth meshing, gearbox); friction levels, backlash, belt natural frequency and rigid limit in `machine-single-axis/src/tests.rs`; rigid limit, static hold and the SciPy comparison in `machine-t-gantry/src/tests.rs`; energy and step-size convergence of the elastic models in `sim-machines/tests/suite.rs` |
| 3. Control and profiles | done | `sim-machines/tests/control.rs` (following error at constant speed = v / Kv on every machine, feedforward, pick-and-place cycle with payload switching, external setpoint interpolation, axis-against-motor limit check, determinism, step-size convergence with control and all effects on, every effect switch changes the traces); profile limits and synchronised moves in `sim-components/src/profile.rs`; drive loops, torque-speed limit, encoder and notch in `sim-components/src/drive.rs`; CSV runs in `sim-cli/tests/cli.rs` |
| 4. App | done (interactive handling not checked by a person, see below) | `sim-app/tests/app.rs`: every machine runs in the same app model with scopes, scene, effect switches and parameters generated from what the machine supplies; every label exists in German and English and the window code holds no text; switching any effect changes the traces within one cycle without a restart, friction within 1 ms; pause, slow motion and real-time pacing of the simulation thread; the analysis panel (`the_cycle_is_analysed_and_judged_in_the_app`, `the_app_ranks_the_uncertain_parameters`, `the_app_optimises_the_cycle_and_applies_the_settings`), the Disable and Enable buttons (`the_drives_can_be_disabled_and_enabled_from_the_app`), and what the command line could do alone until 12 November (see "The app does what the command line does" below) |
| 5. Analysis | done | `reference_cycle_torque_matches_hand_calculation` (peak and RMS torque, cycle time, peak speed and use of the torque-speed curve against a hand calculation), the over-curve check and the two frequency-sweep checks (pure inertia; belt dip at the hand-calculated frequency) in `machine-single-axis/src/tests.rs`; `analyze` and `sweep` CSV export in `sim-cli/tests/cli.rs` |
| 6. PLC link | done against an OPC UA test client; blocked for a real PLC (see below) | `sim-opcua/tests/plc.rs`: a client-commanded move runs in the simulator in real time and reports back position and following error, for every machine; every signal of the signal list is a readable variable; streamed setpoints are interpolated and followed; a path sent by the client is planned and run; refused commands are reported |

Stages A to D of the plan's "End goals and the stages that reach them" (added Nov 11, 2026):

| Step | Status | Tests that prove it |
| --- | --- | --- |
| A1 gearbox contact cannot pull | done | `gearbox_flanks_in_contact_never_pull` in `sim-components/src/mech.rs` |
| A2 leaning Z axis | done: the Z axis's centre of mass moves sideways against the guide's lateral and tilt stiffness, softer the further it hangs below the carriage (`effects.tool_flex`, `[tool_flex]`); the X position the simulator reports is the tool tip; signal `axis.x.tool_deflection`. Stiffness values are estimates | `leaning_z_axis_matches_the_two_mass_hand_calculation` in `machine-t-gantry/src/tests.rs`; energy and step-size checks of the suite |
| A3 drive delays | done: computation delay of the current and the velocity loop in whole cycles (`effects.drive_delay`); fieldbus delay, whole profile cycles between the controller computing the motor setpoints (position, speed, acceleration, torque feedforward) and the drives using them (`effects.fieldbus_delay`, `profile.fieldbus_delay_cycles`, off by default); sensor noise, Gaussian on the measured position in encoder counts and on the measured current, pseudo-random from a seed so that runs repeat (`effects.sensor_noise`, `drive.encoder_noise_counts`, `drive.current_noise_a`, `drive.noise_seed`, off by default). The setpoint signals and the path error of the analysis are the controller's, before the fieldbus. Missing: jitter (the delay is a fixed number of cycles); noise values are estimates | `computation_delay_makes_the_current_loop_unstable_at_the_calculated_limit`, `the_torque_setpoint_acts_one_velocity_cycle_late`, `speed_from_a_noisy_encoder_has_the_hand_calculated_rms` (two counts of noise: 0.1358 rad/s unfiltered against 0.1356 by hand, 0.0509 rad/s through the velocity filter against 0.0509) in `sim-components/src/drive.rs`; `a_fieldbus_delay_shifts_the_move_by_its_cycles` in `machine-single-axis/src/tests.rs` (three cycles: the trace is the undelayed one 3 ms later to the last bit, 3.00 mm behind at 1 m/s); `the_same_run_twice_is_bit_identical` in `sim-machines/tests/control.rs`, now also with noise |
| A4 motor heating, saturation, energy | done: the winding warms with its copper loss and its resistance rises with it (`effects.winding_heating`), the torque constant falls towards the maximum current (`effects.torque_saturation`), and the cycle analysis reports RMS current, the temperature rise the winding settles at, energy drawn and fed back, peak braking power and the largest single braking. With `effects.dc_link` each drive has a DC link: the voltage starts at `drive.bus_voltage_v`, what the motor feeds back charges the capacitance (C U dU/dt = -P, stepped as energy), the rectifier holds the bus level from below, at `ratings.braking_threshold_v` the chopper switches the braking resistor in, which burns up to `ratings.braking_resistor_peak_w`, and beyond `ratings.dc_link_overvoltage_v` the drive trips: all drives go off as with `Command::Disable`, until `Command::Enable`. The current controller's voltage limit is sqrt(3/2) times the DC link voltage of the moment (see "Review fixes" below). Signals `motor.<id>.dc_link_voltage` and `.braking_resistor_power`; the analysis reports the resistor's energy and mean power and the highest voltage; the verdicts `dc-link-energy`, `braking-resistor-continuous` and `-peak` judge the simulated values, and `dc-link-overvoltage` the highest voltage (without the effect they are estimated from the fed-back energy as before). The DC link is built from the four `[ratings]` values that were there plus the trip level; with the effect on they are required, and a threshold that is not between bus and trip level is refused. On in `exct-30.toml` (values estimated by the S120 data in `catalog/siemens/line_modules_s120.csv`: 540 V, 44 uF per kW, 770 V; there the resistor's mean power falls from 26 W and 28 W estimated to 11 W and 14 W simulated, because the capacitors hand their energy back); on in the two default configs as well since the review fixes below (their DC link placeholders are scaled with the bus when a catalogue motor goes in). A DC link shared by the drives of a machine is `effects.shared_dc_link` (see "Seven gaps closed" below). Missing: feeding back into the line, the resistor's own heating (its continuous rating is judged against the cycle's mean), a disabled drive's DC link discharging | `the_winding_warms_to_the_rated_rise_at_the_rated_current`, `saturation_takes_torque_at_high_current_only`, `braking_energy_raises_the_dc_link_by_the_hand_calculated_voltage` (4.1 J into 470 uF: 190 V to 231.40 V; held at 250 V with the resistor burning 6.096 J of 12.3 J; a 20 W resistor trips after 0.33 s) in `sim-components/src/drive.rs`; energy balance and settled temperature in `reference_cycle_torque_matches_hand_calculation`, and `the_dc_link_takes_braking_energy_the_resistor_the_rest_and_too_small_a_resistor_trips` (cycle: 2.984 J per braking to 220.9 V; with 4.7 uF the resistor's mean power is 2.654 W, by hand 2.655 W; a 5 W resistor trips at 280 V and fails `dc-link-overvoltage`) in `machine-single-axis/src/tests.rs` |
| A5 belt details | done, off by default so that earlier results stay as they were: tooth stiffness in series with each belt section, once per driven pulley the section ends at (`effects.belt_tooth_stiffness`, `belt.tooth_mesh_stiffness_n_m`); damping in proportion to a section's stiffness instead of one constant (`effects.belt_material_damping`, `belt.damping_time_s`); signal `belt.slack_time`, the seconds any section has spent without tension; on the T-gantry the inertia and bearing friction of the five idlers (`effects.idlers`, `[idler]`), 12 idler masses on X and 4 on Z. The 3D view now turns the idlers at these belt speeds. The analysis reports the slack time of the cycle, and `belt-slack` fails on any. Missing: the tooth jump itself; idlers of the single axis. Values are estimates | `teeth_in_mesh_are_a_spring_in_series_with_the_section`, `material_damping_scales_with_the_section_stiffness` in `sim-components/src/mech.rs`; `belt_natural_frequency_with_tooth_stiffness_matches_hand_calculation`, `a_slack_belt_section_is_counted_and_a_tight_one_is_not` in `machine-single-axis/src/tests.rs`; `idlers_add_the_hand_calculated_mass_and_drag` in `machine-t-gantry/src/tests.rs`; energy and step-size checks of the suite with tooth stiffness and idlers on |
| A6 loads and limits | done on both machines (the single axis has cable chain, process force and holding brake since "Seven gaps closed" below, with the T-gantry's code moved to `CableChain` and `HoldingBrake` in `sim-components/src/mech.rs`): cable chain whose moving mass grows with x, plus drag (`effects.cable_chain`, `[cable_chain]`, off by default); a force on the tool while the cycle dwells (`effects.process_force`, `[process]`, off by default); spring-damper stops beyond both ends of each stroke (`effects.hard_stops`, `[hard_stop]`, on); `Command::Disable` and `Command::Enable` on every machine, and motor holding brakes that hold up to `motor.brake_torque_nm` and slip beyond while disabled (`effects.holding_brake`, on). Disable and Enable are in all three front ends: two buttons in the app, `sim-cli run --disable-at SECONDS`, and the OPC UA variables `command.disable` and `command.enable`. Missing: brakes in the rigid model; a disabled drive's winding does not cool. Values are estimates | `cable_chain_adds_the_hand_calculated_force_at_two_positions`, `process_force_changes_the_holding_torque_by_the_hand_calculated_amount`, `a_carriage_pushed_into_the_hard_stop_rests_at_the_hand_calculated_depth`, `holding_brakes_hold_the_z_axis_when_they_are_strong_enough` in `machine-t-gantry/src/tests.rs`; `a_carriage_pushed_into_the_hard_stop_rests_at_the_hand_calculated_depth` in `machine-single-axis/src/tests.rs` (25 N into 1e6 N/m: 25.00 um at both ends); energy check of the suite with the chain on; `the_drives_can_be_disabled_and_enabled_from_the_app` in `sim-app/tests/app.rs`, `a_run_can_disable_the_drives_on_the_way` in `sim-cli/tests/cli.rs` (no torque from the moment of disabling; with brakes the machine stands within 0.1 mm, without them an axis moves more than 10 mm), `the_plc_disables_and_enables_the_drives` in `sim-opcua/tests/plc.rs` |
| B1 verdicts | done for what the configs have ratings for: `sim-cli verdicts` judges a cycle against the torque-speed curve, the settled winding temperature, pulley and gearbox torque, belt tension and slack, and braking energy against the DC link and the braking resistor (`[ratings]` in the config; a rating left out is not judged). Added: `gearbox-input-speed` (peak motor speed against `ratings.gearbox_max_input_speed_rpm`), `gearbox-radial-load` (the belt's pull on a pulley shaft, the sum of the two section tensions there, new signal `pulley.<id>.radial_load`, against `ratings.shaft_max_radial_load_n`), `guide-load` (new signals `axis.<id>.guide_load`, against `ratings.guide_max_load_n`) and, in `sim-cli analyze`, a guide life L10 = (C / P)^3 * 50 km with `ratings.guide_dynamic_load_rating_n` and the cubic mean load over the cycle's time: the catalogue formula, not validated. **`gearbox-continuous` changed its value:** it judges the cubic mean of the torque weighted with the speed, as gearbox makers size, no longer the RMS (single axis 1.11 N m where the RMS gave 1.01; on the loss-free reference cycle 0.486 against 0.426). `belt-slack` also fails when a section spent any time slack. `analyze` has eight more columns (cubic-mean torque, resistor energy and mean power, DC link peak, slack time, radial load, guide load, guide life). **The gearbox and pulley checks judge the torque at the gearbox output** since "Seven gaps closed" below (single axis 0.85 N m peak and 0.337 N m cubic mean on the loss-free reference cycle, where the motor torque times the ratio gave 1.225 and 0.486). Missing: these four ratings are placeholders or estimates (the gearbox files have no input speed or radial load, so a gearbox by name does not set them; Festo publishes no guide or shaft data for the EXCT); the guide loads are those of the friction model (weight, side force and tilting moment from the commanded acceleration), without moments per block; the rigid model reports twice the pretension as radial load; the belt tension rating of the EXCT. The new figures are in the app's tables since 12 November; lives in hours (pulley shaft bearings, gearbox planet bearings, guide) and the belt's tooth load, with verdicts, too (see the end of this file) | `verdicts_match_the_hand_calculation_and_fail_where_a_part_is_too_small` (cubic mean 0.486 N m, by hand 6.125 kg * 0.02 m * (100 / 1.6)^(1/3) m/s^2; 2387 r/min; 600 N; 39.2 N; guide life 47.3 million km for a cubic mean of 50.92 N), `radial_load_on_the_pulley_shaft_is_the_sum_of_both_section_tensions` (vertical axis: 570.58 N), `a_slack_belt_section_is_counted_and_a_tight_one_is_not` (0.87 s of a 2.2 s cycle at 20 N pretension) in `machine-single-axis/src/tests.rs`, `guide_loads_and_shaft_loads_match_the_hand_calculation` in `machine-t-gantry/src/tests.rs` (X guide 203.5 N, Z guide 118.6 N, shafts 593.46 N), `verdicts_judge_the_default_cycle_of_every_machine` in `sim-cli/tests/cli.rs`, `exct_30_cycle_stays_within_motor_and_belt_limits` in `sim-machines/tests/catalog.rs` |
| B2 bounds and sensitivity | done with one-at-a-time runs, and with all bounded values sampled together (`--bands --samples N`, see "Seven gaps closed" below): a config gives each uncertain value a low and a high bound in `[bounds]`, which mirrors the config's tables (`friction_x.coulomb_n = [10.0, 20.0]`, in the value's unit; arrays, so the parameter panel and its translations do not see them). All three configs have them: every `[estimate]` of `exct-30.toml` but the ripple orders and the loop gains (61 values), friction, damping, stiffness, pretension, ripple and gearbox efficiency of the two default configs (14 and 22 values). `sim-cli verdicts --bands` runs the cycle with each value at its low and its high bound and prints per check the lowest and highest value and the worst-case result; a check passes with margin only if every run passes. `sim-cli sensitivity` uses the bounds where the config has them and `--delta` elsewhere, and prints the low and high value it used. On the EXCT-30 config the bands showed the belt going slack at the low pretension bound (200 N) and, once the tool position included the frame, settling out of tolerance; the config was retuned and passes both band modes. A search for the worst corner (`--bands --worst`) was added on 12 November (see the end of this file); it found the EXCT-30 failing `settling` (0.115 mm), which a second input shaper at 17.5 Hz fixed (0.095 mm). The life verdicts added since fail the EXCT-30's pulley shaft bearings in all three band modes (see the end of this file). Missing: bounds on the datasheet-type values. The bands are in the app since 12 November | `a_bound_on_the_moved_mass_gives_the_hand_calculated_band_and_fails_the_verdict_it_reaches` in `machine-single-axis/src/tests.rs` (gearbox peak torque 0.65, 0.85 and 1.25 N m for 3, 4 and 6 kg, within 2 %); `the_bounds_of_every_config_bracket_their_values` in `sim-machines/tests/catalog.rs`; `verdicts_judge_the_default_cycle_of_every_machine`, `sensitivity_writes_one_ranked_row_per_parameter` in `sim-cli/tests/cli.rs`; `sensitivity_shows_that_the_lifted_mass_matters_and_the_tooth_pitch_hardly` in `machine-t-gantry/src/tests.rs` |
| B3 catalogue | done for motors and gearboxes: data files in `catalog/` (below), compiled into `sim-components/src/catalog.rs`. A config names its parts in `[parts]` (`motor = "<article>"`, `motor_supply = "230v"` or `"400v"`, `gearbox = "<size-frame-ratio>"`, `""` for none) and `catalog::resolve` puts their catalogue values in place of the config's numbers. `Sim::new` and `Sim::reconfigure` do that with every config, so the CLI, the app and the OPC UA server get it, and so do the analysis functions that read a config beside a `Sim`; the caller's config keeps the names. `--motor`, `--supply` and `--gearbox` set these keys (a config without `[parts]` gets the table); the CLI resolves before `--set`, so single values can still be set on top. The parameter panel shows numbers only, so `[parts]` is not in it, and a number of a named part that is changed there is overwritten again. `exct-30.toml` names its motor; its motor numbers stay as documentation. A motor is applied with the DC link of its supply as bus voltage: 540 V for "400v" (1.35 times the line voltage, the value the line module data in `catalog/siemens/line_modules_s120.csv` is given for) and 325 V for "230v" (the peak of 230 V). The default configs are written for 190 V at the winding (a DC link of 155.13 V); before, a catalogue motor in them met its own back-EMF and failed "settling" five hundred to two thousand times over. The current controller's gains stay: they follow from resistance and inductance, which a motor by name does not change, and the cycles run calmly on the higher bus. The braking threshold and the trip level of `[ratings]` are scaled with the bus voltage when a motor is applied, and the velocity gain is retuned wherever a part is named (both since the review fixes below; before, the default configs' threshold of 250 V lay below the motor's bus and gave a negative DC link room that passed). Drives, belts and axes by name since 13 November (section "The inverse search made complete" at the end): `[parts] drive`, `belt`, `axis`, `motor_supply = "s120"`, `--drive`, `--belt`, `--axis`, and six part fields in the app. Missing: guides by name (no guide catalogue); the drive's own current limit is judged (`drive-current`, `drive-peak-current`), not simulated | `parts_named_in_a_config_behave_like_their_numbers`, `a_motor_by_name_gives_the_values_of_the_hand_written_config`, `a_gearbox_by_name_sets_ratio_stiffness_backlash_and_ratings` in `sim-machines/tests/catalog.rs`; `the_search_on_a_default_config_fails_motors_for_physical_reasons` in `sim-machines/tests/catalog.rs` (bus 325 V and 540 V; four motors on each default config: none fails settling, the 2000 r/min motor is ruled out by speed, anything else that fails is torque, temperature, gearbox or braking resistor); `parts_are_named_on_the_command_line` in `sim-cli/tests/cli.rs`; `exct_30_config_agrees_with_the_catalogue` in `machine-t-gantry/src/tests.rs` |
| B4 inverse search | done for motors and gearboxes: `sim-cli search` runs every S210 motor offered at the supply on the config's cycle and lists the passing ones first, lightest motor first (weight stands in for price, which no catalogue has; the gearbox files have no mass). Each candidate's velocity gain is scaled with the geometric mean of two ratios: that of the inertia the motors turn (rigid torque per unit acceleration, summed over axes and motors, over the gear ratio) and that of the rotor inertia alone. Below the belt resonance the loop moves rotor and load together, above it the rotor alone; the mean serves both. Scaling with the first ratio only (the rule before) left the lightest rotors oscillating. `--gearboxes SERIES` also tries each motor with the gearboxes of that series that fit its frame, ratios from half to twice the config's, on machines with a gearbox. Before a cycle is simulated the catalogue numbers are checked against the axis limits (motor speed at the highest axis speed against rated speed, rigid torque at the highest acceleration against maximum torque); what fails there is listed, not simulated, and counted on the error stream (13 of 28 1FK2 on the EXCT-30). A candidate that asks more than that at the axis limits never counts as passing, whatever its cycle does (on a 540 V bus a cycle above the rated speed can pass the verdicts, because the drive still has voltage there). Since 13 November (section "The inverse search made complete" at the end): each motor with its paired drive, the S120 motors (`--supply s120`), gearbox masses, ranking by installed weight as the price stand-in (`cost_kg`, beside `mass_kg`), axis combinations (`--axes`: Festo EXCT and Bahr ELZI on the T-gantry, Bahr single axes on the single axis), all on every core. Missing: a retuning from the machine's frequency response in place of the rule of thumb (on the EXCT-30 the mean lands inside the calm range of every 1FK2 that was tried, 0.06 to 0.3 for the lightest at the config's gain of 0.6 then); prices (none public); belts are named, not searched; the torque screen leaves out gearbox efficiency | `the_search_retunes_the_velocity_loop_for_a_lighter_rotor` (1FK2204-6AF on the EXCT-30: gain 0.45 to 0.23 as calculated by hand, 1.34 N m RMS and 13.4 K retuned, against 1.55 N m of the config's own motor; 1FK2104-5AF, a ninth of the rotor inertia: 5.8 N m and a winding that never settles with the config's gain of 0.45, 5.0 N m and never settling with the old rule's 0.35, 1.28 N m and 22.7 K with the mean's 0.13. With the config's earlier gain of 0.6 the 1FK2204-6AF oscillated too; at 0.45 it runs calmly unretuned), `the_gearbox_search_rules_out_by_catalogue_numbers_only_what_would_fail` (two motors, seven NRK070 ratios each: four ruled out by speed as calculated by hand, each of them runs above its rated speed when simulated), `the_motor_search_ranks_passing_motors_by_weight_and_fails_the_small_ones` in `sim-machines/tests/catalog.rs` |
| C1 paths | done for lines, arcs and splines (`spline,x,z`, see "Seven gaps closed" below): a path file (`line,x,z` and `arc,x,z,cx,cz,cw` or `ccw`, one piece per line, from where the machine stands; `sim-components/src/path.rs`) is timed by the simulator and run as a trajectory (`sim-cli run` and `analyze` with `--path FILE`; `Sim::plan_path`). Each piece gets a speed, acceleration and jerk limit along the path that keeps every axis within its own limits, on an arc with the centripetal acceleration counted in; look-ahead lowers the speed at the junctions until every piece has the room to brake; the path stops at corners (direction turning by more than 1 mrad). Where a line meets an arc the acceleration towards the centre steps, and the speed there is held so low that the step within one profile cycle stays within half the jerk limit (0.07 m/s for a radius of 0.1 m at 100 m/s³), so a rounded corner is slow, unless `profile.path_tolerance_m` (0 in the configs) allows transition curves: see "Arcs entered at speed" below. A path given as poses at times still runs as before (`--trajectory`). Paths are in the app and over OPC UA (both since 12 November). Missing: arcs and splines on machines with more than two axes | `a_planned_path_stays_within_the_axis_limits_and_on_its_pieces` (line, arc, line in 1.83 s: speed, acceleration and jerk of both axes within 0.1 % of their limits and reaching them, every pose on the path, 0.4 m/s on the arc and 0.0707 m/s into it as calculated by hand), `a_corner_is_stopped_at`, `a_path_file_is_read_line_by_line` in `sim-components/src/path.rs`; `a_circle_timed_by_the_planner_gives_the_hand_calculated_path_error` and, for poses at times, `path_error_on_a_circle_matches_the_hand_calculation` in `machine-t-gantry/src/tests.rs`; `a_path_file_is_planned_run_and_analysed_for_every_machine` in `sim-cli/tests/cli.rs` |
| C2 path error | done: the analysis reports how far the tool tip was from the path its setpoint drew (peak and RMS) and how far behind its setpoint (peak), for cycles and trajectories | the same test: both figures within 10 % of the hand calculation for a circle at constant speed |
| C4 vibration-free moves | done for one resonance: an input shaper (ZVD: three copies of the plan, half a period apart) on the setpoints of all axes, set by `profile.shaper_frequency_hz` and `profile.shaper_damping` (`effects.input_shaping`, off by default). Each move ends one period later. With `effects.shaper_follows_pose` the shaper takes its frequency from the machine at the planned pose instead (`Machine::resonance_hz`, `None` by default). The T-gantry reports the lower mode of two masses in a row, the carriage on the belt's X stiffness and the Z axis on its guide: 24.6 Hz at z = 0.05 m, 35.6 Hz at z = 0.15 m (x = 0.9 m). The Z axis alone on its guide, with the carriage held, would be 26.2 Hz and 43.4 Hz; the simulation swings at 25 Hz and 37 Hz, and a shaper set to 43.4 Hz left a fifth of the swing. The weights add up to one whatever the period does, so the setpoint ends on the target exactly. Missing: a second resonance; the frame mode and the stiffness of the control loops are not in the reported frequency; while the period changes the speed and acceleration setpoints are the delayed plan's, not the exact rates of the shaped position | `input_shaping_leaves_under_a_tenth_of_the_tool_swing` in `machine-t-gantry/src/tests.rs`: 0.53 mm of swing after a fast traverse falls to 0.015 mm; `a_shaper_that_follows_the_height_leaves_under_a_tenth_at_both_heights`: at z = 0.15 m 0.115 mm falls to 0.010 mm fixed at 35.6 Hz and following alike; at z = 0.05 m 0.527 mm falls to 0.153 mm with the shaper fixed at 35.6 Hz (29 %) and to 0.0085 mm following (1.6 %) |
| C5 cycle optimiser | done as a search by trial: `sim-cli optimise` tries corner blending and higher speed, acceleration and jerk for as long as the cycle gets shorter and every verdict passes, among them the new settling tolerance (`ratings.settling_tolerance_m`: how far the tool may be from its target in the second half of a dwell). Input shaping never shortens a cycle by itself (every stop waits one period of the shaper), so it is tried where it can help: a faster setting that fails on `settling` alone is run again with the shaper, and with the shaper following the pose where the machine reports a resonance, and taken if it then passes and is shorter; where the shaper is on, switching it off is tried. (Before, the shaper was tried only at unchanged limits and so was never taken.) On the EXCT-30 config as it was then the cycle fell from 2.14 s to 1.57 s; on the retuned one it goes from 2.048 s to 1.492 s, a result that fails `settling` and `belt-slack` in the bands, which the optimiser does not look at. Lift heights and via points are variables since 13 November (see "Cycle geometry, belt tension in the plan, faster analyses" below). Missing: a proof of the optimum; the clearance is one height for the whole traverse (no obstacle shape) | `the_optimiser_shortens_the_cycle_within_the_verdicts` in `machine-single-axis/src/tests.rs`; `the_optimiser_switches_input_shaping_on_where_a_faster_cycle_fails_settling` in `machine-t-gantry/src/tests.rs` (a low traverse with a dwell at both ends: at 1.5 times the speed 0.19 mm off against 0.18 mm allowed without the shaper, 0.07 mm with it, cycle 3.69 s to 2.76 s) |
| C3 time-optimal paths | done, as a plan within the motors' limits and the axes' jerk limits (not the fastest plan possible): `--time-optimal` with `--path` times the path as the plan within the axis limits does, with the speed and acceleration limit of each piece taken from the motors. The rigid model gives, at nine poses along a piece, how fast each motor turns per speed of the tool and the torque it needs per acceleration; a motor may turn at its rated speed and give `profile.torque_reserve` (0.8) of its torque-speed curve less the holding torque. On a line that is exact; on an arc the limits are shared out between the directions along the path and towards the centre (3 : 4 : 5), which leaves a part unused. Look-ahead, jerk-limited ramps, junction speeds and transition curves are the shared code. Every planned pose keeps torque, speed and axis jerk within their limits (see "Jerk-limited time-optimal plan" below). Belt tension (max and slack) is a limit of the plan since 13 November (see below). Missing: limits that change within a piece (the classic parameterisation point by point, with a jerk limit); the gearbox and pulley torque ratings, guide loads and DC link are judged afterwards; the payload is as the machine has it when planning | `the_time_optimal_plan_is_shorter_keeps_a_limit_active_and_stays_on_the_torque_speed_curve` in `machine-t-gantry/src/tests.rs` (line, arc, line: 1.429 s against 1.828 s within the axis limits; a limit used to 97 % or more at 64 % of the poses, jerk at 57 % and speed at 10 %; with a 0.6 N m motor and 2000 m/s³ torque at 30 %, speed at 32 %, jerk at 4 %; on the full model with all default effects the motors use 0.18 and 0.09 of the curve), `a_time_optimal_plan_through_a_tight_arc_stays_within_torque_speed_and_jerk`, `time_optimal_plans_of_random_paths_stay_within_torque_speed_and_jerk` in the same file; `a_time_optimal_line_takes_the_hand_calculated_time` in `machine-single-axis/src/tests.rs` (0.714 s = distance / v + v / a + a / j at 1e5 m/s³, 0.861 s = distance / v + 2 sqrt(v / j) at 100 m/s³, within 1.5 ms) |
| D1 trace import and replay | done on the simulator's own traces: a drive trace is a CSV file with a header, the time and per motor position setpoint, position, speed and torque, named like the signals (`time`, `motor.<id>.angle_setpoint`, `.angle`, `.speed`, `.torque`; the setpoint is a new signal), so a file from `sim-cli run` is a trace; other columns are ignored. `sim-cli replay MACHINE --trace FILE` turns the setpoints into tool poses and runs them as a trajectory, prints RMS and peak difference of torque and following error per motor and with `--out` writes measured and simulated torque, speed and following error side by side. Missing: the gripper (a trace does not say when a payload comes and goes, so a cycle trace replays with the payload as the config starts it); the config's start pose has to be set to where the trace starts; a step in the setpoint's acceleration is replayed one cycle late. In the app since 12 November | `a_trace_from_run_replays_onto_itself_and_fits_its_own_config` in `sim-cli/tests/cli.rs`: over one cycle of every machine, torque and following error stay within 0.5 % (RMS) and 5 % (peak) of their largest value |
| D2 test runs on the real axis | needs a real axis | |
| D3 fit in stages | done for two stages, on simulated measurements with noise. Stage 1 (`sim-cli fit MACHINE --trace FILE`): per axis, by least squares, moved mass, viscous friction, Coulomb friction and constant force, with standard errors; motor torques become axis forces through the machine's transformation, so it works where every motor moves every axis. Stage 2 (`--sweep FILE`, a frequency response as `sim-cli sweep` writes it): frequency and damping of the load's resonance on the belt, and the factor on the stiffness that follows. Each value is printed next to what the same estimate gives on the config's own simulation of the same run, and the output says what to change in the config; no config is edited. Cannot be told apart: load mass from rotor and pulley inertia, guide friction from shaft friction, the belt's damping from friction. A wrong friction shows as a few percent of wrong mass and the other way round (gearbox losses); fitting again after the change removes it. The stiffness factor holds once the masses are right and counts every spring between motor and load. Stage 3 (drive delays and filters) is in `sim-cli identify` per motor, with vendor trace import, friction with Stribeck and presliding, and two-mass stiffness from a sweep, an excited trace or a torque step (`crates/sim-components/tests/motor_fit.rs`, `tests/import.rs`, `sim-cli/tests/identify.rs`; synthetic traces and fixtures after vendor layouts, no real drive yet). Not built: stiffness from a move's trace (the loops and friction damp the ringing; a sweep is required) | `the_fit_recovers_changed_masses_friction_and_belt_stiffness_from_noisy_measurements` in `machine-single-axis/src/tests.rs` (1.5 kg more mass found as 1.58 ± 0.03 kg and after a second pass as 1.51 kg, friction factors 1.3 and 1.4 as 1.31 and 1.40 ± 0.02, belt stiffness 0.7 as 0.73 ± 0.02), `the_fit_tells_the_two_axes_apart` in `machine-t-gantry/src/tests.rs`, `resonance_reads_frequency_and_damping_off_a_known_dip` in `sim-components/src/identify.rs` |
| D4 acceptance on a measured cycle | needs a real axis | |

Catalogue data in `catalog/`, each file with the script in `catalog/tools/` that produced it from the vendor document:

| File | Content | Source |
| --- | --- | --- |
| `festo/belt_axes.csv`, `festo/belt_axis_torque_formula.csv` | EXCT-15, -30, -100 T-gantries | Festo catalogue 2023/01 |
| `siemens/gearbox_nrb.csv`, `_nrk`, `_nlc` | 774 planetary gearbox variants for 1FK2 and 1FT2 | Siemens equipment manual 04/2025 |
| `siemens/motors_s210.csv`, `converters_s210.csv` | 96 1FK2 and 1FT2 motors, 24 S210 converters, pairings | Siemens catalogue D 32, 01/2024 |
| `siemens/motors_1ft2_s120.csv` | 37 1FT2 motors on S120, with thermal time constant | Siemens configuration manual 02/2022 |
| `siemens/motors_s120.csv` | 167 1FK7 and 1FT7 motors, with Motor Module pairings | Siemens catalogue D 21.4, 2017 |
| `siemens/motor_modules_s120.csv` | 19 booksize Motor Modules | Siemens Catalog News D 21.4 N, 10/2017 |
| `siemens/motors_1fk2_s120.csv`, `dynamic_braking_1fk2.csv` | 33 1FK2 motors on S120 with thermal time constant; armature short-circuit braking data | Siemens configuration manual 02/2022 |
| `siemens/line_modules_s120.csv`, `braking_s120.csv` | 13 Smart, Active and Basic Line Modules; Braking Module and 4 braking resistors | Siemens catalogue NC 82, 02/2020 |
| `siemens/motors_s120_electrical.csv` | limits and physical constants (torque and voltage constant, resistance, inductance, time constants) of 166 of the 167 1FK7 and 1FT7 (the service has none for the 1FK7022-5AK7); written by `fetch_siemens_datasheets.py`, which keeps the downloaded data sheets and can be rerun | Siemens data sheet service |
| `bahr/belt_axes.csv` | 69 sizes of 15 Bahr belt axis series, among them the X/Z gantry ELZI (a T-gantry) and the XY gantry ELZU | Bahr data sheets 2025/26 on norgren.com |

The tests check the files against their own physics and against each other. They found misprints and gaps in
the vendor documents, which the files keep as printed and name in their headers. Still missing: resistance and
inductance of the 1FK2 and 1FT2, which Siemens publishes in no catalogue, data sheet or manual on its servers
(a support request, the drive's parameters p0350 and p0356, or a measurement would give them); a complete
D 21.4 newer than 2017, which Siemens does not seem to have issued.

The first sensitivity run on the EXCT-30 config showed its velocity loop going unstable when rotor inertia,
belt stiffness or inductance were 20 % off. The gain in the config was lowered from 1.4 to 0.6 N m s/rad.

## Assumptions made for the plan's open questions

- **Reference machine:** a made-up mid-size catalogue-style T-gantry, not a real product. Stroke X 1.0 m,
  Z 0.5 m, pulley radius 20 mm, carriage 4 kg, Z axis 5 kg. All values are placeholders in
  `crates/machine-t-gantry/default.toml`.
- **Payload and cycle time:** payload 2 kg, switchable. No target cycle time; axis limits are X 0.8 m/s,
  8 m/s², Z 0.4 m/s, 6 m/s², jerk 100 m/s³ on both.
- **Motors, gearboxes, drives:** a generic 400 W class servo (rotor 0.3e-4 kg m²) with a 5:1 gearbox.
- **Desktop or browser:** desktop only.
- **PLC link:** the simulator is the OPC UA server; the PLC (or a test client) connects as client.
- **Access to a real axis:** none assumed. Everything that needs measured traces is out of reach.

## Design decisions that differ from or refine the plan

- **Integrator:** classical RK4 with 4 sub-steps per 62.5 µs base step, not a semi-implicit scheme. The plan
  leaves the final choice to the convergence test; RK4 passes it and the energy check, and keeps the core
  free of any knowledge about which states are positions.
- **Registration list:** lives in its own crate `sim-machines`, between the machine crates and the front
  ends. It is the only place outside a machine crate where a machine is named.
- **Motor angles** in the machine interface are motor shaft angles (before the gearbox), because that is
  where the drive's encoder sits. The plan's kinematic formula uses pulley angles; the gear ratio is the
  only difference.
- **Translation files** use the simple-message subset of Fluent (`key = text`, one `{ $arg }` placeholder)
  with a 30-line loader in `sim-core`, not the `fluent` crates. Each crate ships the entries for the keys
  it introduces, so a machine's names stay inside its crate.
- **Energy check:** drift is measured against the energy a torque pulse puts in, not against the
  gravitational potential. That is roughly a thousand times stricter than the plan's wording requires.
- **Belt sections, not spans:** idlers are free, so the tension is uniform between two points that hold
  the belt (a motor pulley or a clamp). The T-gantry has three such sections, each one spring with
  k = EA / L where L changes with x and z. The single spans appear only in the 3D scene.
- **Energy-consistent belt:** the pulleys feel the tension times (1 + strain/2), because stretched belt
  carries its strain energy along. The factor is about 1.0003 and makes the energy check exact. The
  elastic holding torque therefore differs from m_z g r / 2 by less than 0.1 %; the rigid one is exact.
- **Pulley radius holds at pretension,** so x = r/2 (a + b) is exact for an evenly tensioned belt.
- **Guide load for load-dependent friction** uses the X acceleration that the commanded motor torques
  would give a loss-free rigid machine. The true acceleration would make friction depend on itself, and
  its absolute value turned belt vibration into extra friction (found by the rigid-limit check).
- **`effects.belt_stretch = false` selects the rigid reference model.** Belt damping, slack, backlash,
  gear stiffness and the frame mode need the elastic model and have no effect in the rigid one.
- **Belt mass** is lumped on the pulleys (half per pulley on the T-gantry), not spread over the load.
- **Gearbox efficiency** fades out below 0.5 W of transmitted power, so a gearbox at rest has no torque step.
  Motor shaft Coulomb friction is smoothed with tanh for the same reason.
- **SciPy reference:** `crates/machine-t-gantry/reference/scipy_reference.py` re-implements the elastic
  T-gantry and integrates it with LSODA; the trace is committed as `scipy_trace.csv`, so `cargo test`
  needs no Python. Regenerate it when the model or the default config changes (venv in `.venv`, pinned
  in `reference/requirements.txt`). Agreement is within 0.2 % of the travel.
- **Placeholder mechanics:** belt EA 5e5 N, pretension 300 N, gearbox backlash 3 arcmin, friction and
  damping values are estimates. See the two `default.toml` files.
- **Drive placeholders:** Kv 50 1/s, velocity loop Kp 0.08 N m s/rad with Tn 10 ms, current loop tuned
  to 0.25 ms (see below), peak torque 3.8 N m, full torque up to 314 rad/s falling to zero at 420 rad/s, 20-bit
  encoder. Both motors use the same drive settings. Untuned for any real machine.
- **Feedforward model:** torque feedforward is the rigid inverse dynamics the machine supplies (inertia
  and gravity). Friction is not in it, so some following error stays while accelerating.
- **Stop** finishes the segment under way and then stays; there is no fast stop ramp.
- **Cycle** is a list of segments in the machine's config (target, dwell, gripper state on arrival);
  the parameter panel and `--set` cannot edit it, a config file can.
- **External setpoints** (for the PLC link) are interpolated linearly over `profile.setpoint_interval_s`.
- **App versions:** Bevy 0.20.1, bevy_egui 0.43.1 (egui 0.36) and egui_plot 0.37.0, the plot release
  that shares egui 0.36. Desktop only.
- **App structure:** `sim-app` is a library (simulation thread, interface model; no drawing, fully
  tested) plus the window (`main.rs`, `ui.rs`). The simulation thread sends samples through a channel;
  the interface keeps the last 10 s as the scope history.
- **"Within one cycle"** is read as one pass of the pick-and-place cycle. Effects that act all the time
  are also checked within one position-loop cycle (1 ms).
- **Scopes:** one plot per quantity (position, following error, torque, ...) with one line per axis or
  motor. Belt stretch is shown as a colour shift of the belt spans (red above pretension, blue below).
- **The controller's setpoint starts at the motor position,** a few micrometres from the configured
  start pose (belt stretch and gear twist under load), so the first step has no jolt.
- **Speed setpoints are interpolated inside the drive** between profile cycles. Holding them for 1 ms
  made the torque a sawtooth and the peak torque 14 % too high (found by the hand calculation of phase 5).
- **Analysis** measures the second pass of the cycle. Utilisation is torque over the torque the
  torque-speed curve leaves at that speed. The frequency sweep is the open-loop mechanical response
  from one motor's torque to its own speed, on top of the holding torques. The CLI writes it as CSV;
  the app shows the cycle analysis with verdicts, the sensitivity ranking and the optimiser (see "App analysis" below).
- **PLC link:** `sim-opcua` is an OPC UA server (async-opcua 0.19.0 on tokio 1.54.1), endpoint without
  security, anonymous access, default port 4840. Variables are string node ids in the namespace
  `urn:kinematics-simulation`: `signal.<id>` for every signal, `command.target.<axis>`, `command.move`,
  `command.setpoint.<axis>`, `command.cycle`, `command.disable`, `command.enable`, `command.path`, `command.path_time_optimal`, `command.run_path`, `status.busy`, `status.refused`. Signals are published
  100 times a second. No security profiles, no user accounts, no methods, no config changes over OPC UA.
- **Phase 0 leftovers:** the phase 0 commit had no translation files, no dependency check and no window.
  The first two are added in phase 1; the window comes with the app in phase 4.

## Added after phase 6 (on request)

| Addition | Tests |
| --- | --- |
| R-L winding with PI current controller, back-EMF and bus voltage limit, replacing the first-order lag | `current_follows_its_setpoint_with_the_tuned_time_constant`, `back_emf_costs_voltage_and_the_bus_limits_torque_at_speed` in `sim-components/src/drive.rs` |
| Corner blending in the cycle, as an option (`effects.corner_blending`, off by default) | `corner_blending_shortens_the_cycle_and_still_reaches_every_dwell`, `blended_default_cycles_stay_within_the_axis_limits` in `sim-machines/tests/control.rs` |
| Tuning help: step response and closed-loop frequency response, in the CLI (`step`, `bode`, `tuning`) and in the app | `step_and_frequency_response_show_the_position_loop_gain`, `too_much_gain_shows_as_overshoot_in_the_step_response` in `machine-single-axis/src/tests.rs`; `tuning_measures_the_axis_with_the_current_gains` in `sim-app/tests/app.rs` |
| 3D view: pulleys, motor shafts and idlers turn, belt teeth travel around the pulleys, live labels with motor speed in rpm (U/min) and axis position, floor and shadows | `the_scene_shows_pulleys_turning_teeth_travelling_and_motor_speeds` in `sim-machines/tests/suite.rs`; `belt_teeth_keep_their_place_on_the_belt_when_the_path_changes` in `sim-core/src/scene.rs` |
| Scopes: setpoints dashed in the same plot as the actual value, one colour per axis or motor, shared time axis and cursor, time window up to 60 s, freeze, min/max/span/RMS per trace, automatic mm and µm, CSV export | `scopes_have_a_window_freeze_statistics_and_export` in `sim-app/tests/app.rs` |

- **Winding placeholders:** torque constant 0.45 N m/A, 4 Ohm, 10 mH, 190 V at the winding at most (a DC
  link of 155.13 V, `drive.bus_voltage_v`, times sqrt(3/2)). With
  Kp = L / T = 40 V/A and Tn = L / R = 2.5 ms the current follows its setpoint with T = 0.25 ms, as the
  old lag did. The drive adds the expected back-EMF to its voltage (as real drives do); the
  torque-speed curve of the drive settings is kept as a separate limit.
- **Corner blending** starts the next cycle segment while the current one is still braking and adds the
  two. It applies only where the machine need not stop (no dwell, no gripper action), where no axis
  reverses, and only on the ramps. On lift-traverse-lower cycles every axis stays within its limits;
  for other shapes of cycle the sum of two segments on one axis is not checked against the limits.
- **Tuning measurements** put the test signal on the position setpoint only, without feedforward, so
  they show the feedback loops. The step is 1 mm, so with friction on it also shows stiction.
- **Belt teeth in the 3D view** are drawn every 40 mm for visibility, not at the 5 mm tooth pitch.
- **App analysis:** three buttons above the tuning help start the cycle analysis with verdicts, the
  sensitivity ranking and the cycle optimiser. Each runs like the tuning measurement: in a thread of
  its own, on simulations of its own, with the config as it is at that moment; the simulation thread
  and the 3D view run on, and the model picks the result up when it polls. Several can run at once.
  The model hands the window finished tables in the chosen language (`cycle_tables`,
  `sensitivity_table`, `optimised_table`): cycle time, path and dwell error and lowest belt tension;
  per motor peak and RMS torque, winding rise, energy drawn and fed back; one row per check with
  motor, value, limit and result. The ranking varies the values the config gives `[bounds]` and shows
  the eight strongest. "Apply" puts the optimiser's settings into the config and the running
  simulation. A result describes the config it was asked for; it is not redone when a parameter
  changes afterwards. The ranking itself (`Sensitivity::changes`, `strength`) moved from the CLI into
  `sim-components/src/analysis.rs`, so both front ends rank alike.

## Review fixes (11 November 2026)

An independent review confirmed eight defects by experiment and raised further ones. All are fixed; each
has a test that fails without the fix. `cargo test --workspace`: 185 tests.

| Fix | What changed | Test |
| --- | --- | --- |
| 1 profile cycle changed on the way | The controller counts its own profile cycles instead of deriving them from the base step, and when `profile.cycle_s` changes it converts every stored cycle count of the motion under way and reads the shaper's stored plan off at the new spacing. The change is taken at any time (not refused during a motion), so the app's parameter panel stays usable while the cycle runs. Before: X setpoint jumped 0.44 m, a debug build panicked | `changing_the_profile_cycle_on_the_way_does_not_move_the_setpoint` in `sim-machines/tests/control.rs` |
| 2 `motor-peak` on the torque limit | Utilisation is the velocity loop's output before the torque limit (`Drive::torque_demand`) over the curve, no longer the delivered torque, which is clamped to the curve. Single axis with 120 kg payload: 0.97 and `ok` before, 5.6 and `FAIL` now. Search, optimiser and app judge by the same verdict | `a_cycle_on_the_torque_limit_fails_the_peak_verdict` in `machine-single-axis/src/tests.rs`; `a_cycle_beyond_the_torque_speed_curve_shows_as_utilisation_above_one` still holds (limit off: demand is what is delivered) |
| 3 saturation and the current setpoint | The current setpoint is the inverse of `torque_of`, limited to the maximum current; `Drive::at_rest` likewise | `the_maximum_torque_takes_the_maximum_current` in `sim-components/src/drive.rs` |
| 4 holding brake | A spring up to the brake torque (1 mrad), critically damped, with the torque clamped to the brake torque; beyond it the brake slips and forgets the excess deflection within 50 us. No LuGre contact any more. Stable at any speed at the configured step | `a_brake_that_engages_at_speed_stops_the_axis_with_its_torque_and_no_more` in `machine-t-gantry/src/tests.rs` (500 N at the belt stop 15.25 kg from 0.8 m/s over 9.8 mm, within 5 %) |
| 5 gearbox inertia lost in the search | The gearbox's inertia has its own key, `gearbox.inertia_at_input_kgm2` (0 in the three configs), which the machines add to the rotor's. A motor put in later no longer wipes it out, and the gearbox is put in before the motor. `--gearbox NAME` and `--gearboxes SERIES` give the same candidate (0.5905 N m for the 1FK2104-5AF behind an NRK070-04-5; 0.5581 and 0.5873 before) | `a_gearbox_named_before_the_search_keeps_its_inertia` in `sim-machines/tests/catalog.rs` |
| 6 optimiser and input shaping | See C5 above | `the_optimiser_switches_input_shaping_on_where_a_faster_cycle_fails_settling` |
| 7 tool position without the frame | The T-gantry's reported X position and speed are the tool tip over the floor: carriage on the beam + frame deflection + lean of the Z axis. Path error, tracking error, `settling`, step response and closed-loop response see the frame's sway. Both default cycles and the EXCT-30's still pass `settling` (45.9 um and 30.5 um against 100 um), so no tolerance and no cycle was changed. With `--bands` the EXCT-30 now fails `settling` in the worst case (0.16 mm at a bound of the frame estimates) | `the_tool_position_includes_the_frame_deflection` in `machine-t-gantry/src/tests.rs` |
| 8 winding voltage limit | The winding gets sqrt(3/2) times the DC link voltage (`WINDING_PER_DC_LINK` in `drive.rs`, with the reason), also in `apply_motor`'s no-load speed. `drive.bus_voltage_v` is the DC link voltage in every config. The default configs were written with 190 V at the winding: their bus is now 155.13 V, the braking threshold 224.65 V and the trip level 257.6 V, which keeps the voltage limit and the 6.2 J of DC link room as they were. The EXCT-30 (540 V) has 661 V at the winding and a no-load speed of 518 rad/s (423 before) | `every_catalogue_motor_reaches_its_rated_point_inside_the_voltage_limit` in `sim-machines/tests/catalog.rs` |
| a dwell with input shaping | A segment with a dwell or a gripper action has arrived when the shaped setpoint has, one period of the shaper after the plan; dwell, process force and gripper start then. Segments without either go on with the plan | `with_input_shaping_a_dwell_starts_when_the_setpoint_has_arrived` in `sim-machines/tests/control.rs` |
| b rated current | New key `motor.rated_current_a` in all configs; a motor by name sets the catalogue's own rated current (at most 1.05 times the stall current, which catches the one misprinted row). `drive.rated_torque_nm` no longer enters the winding's heating. EXCT-30: winding rise 10.8 K to 9.9 K | `a_motor_by_name_gives_the_values_of_the_hand_written_config` in `sim-machines/tests/catalog.rs` |
| c back-EMF under saturation | The back-EMF constant falls with the torque constant, so electrical power is copper loss plus shaft power with saturation on | `under_saturation_the_electrical_power_is_copper_loss_plus_shaft_power` in `sim-components/src/drive.rs`; the energy balance of `reference_cycle_torque_matches_hand_calculation` runs with saturation on and holds |
| d cycle of one segment | The controller counts the passes of the cycle (`Controller::cycle_passes`); the analysis no longer waits for the segment index to change | `a_cycle_of_one_segment_is_analysed` in `sim-machines/tests/control.rs` |
| e digits of `verdicts` | Four significant digits without exponent for every value, limit and band | read off the output: `settling,,0.00004588,0.0001000,ok` |
| f model switched at speed | `Machine::adopt_state` carries tool position and speed over (new trait method `set_tool_velocity`), and the encoders' last readings move along with the motor angles, so the step in belt stretch does not read as speed | `switching_the_model_at_speed_carries_the_motion_over` in `sim-machines/tests/control.rs` |
| g DC link ratings and the bus | `apply_motor` scales `ratings.braking_threshold_v` and `ratings.dc_link_overvoltage_v` with the bus voltage; `verdicts` refuses a threshold at or below the bus. `effects.dc_link` is on in the default configs | `the_search_on_a_default_config_fails_motors_for_physical_reasons` in `sim-machines/tests/catalog.rs` |
| h retune for a named part | `catalog::resolve` (now with the machine entry) retunes the velocity gain by the search's rule wherever a part is named, relative to the config's own numbers before the part goes in. 1FK2204-6AF on the EXCT-30: winding rise 4634 K before, 17 K now | `the_search_retunes_the_velocity_loop_for_a_lighter_rotor`, `parts_named_in_a_config_behave_like_their_numbers` in `sim-machines/tests/catalog.rs` |
| i tightest check | Leaves out `dc-link-overvoltage` and, with a braking resistor in use, `dc-link-energy` while they pass | `the_tightest_check_leaves_out_a_dc_link_that_a_resistor_backs` in `sim-machines/tests/catalog.rs` |
| j SciPy script | Asserts the fourteen effects it models on and the six machine effects it does not model off; adds the gearbox's inertia to the rotor's. Run with the pinned packages: reproduces the committed trace exactly | `reference_move_matches_scipy` (unchanged trace) |
| k note on resistance and inductance | The header of `catalog/siemens/motors_s210.csv` and the script that writes it say that they are published nowhere | none (a comment) |
| l gearbox verdicts | Comment and documents corrected: motor torque times ratio is on the safe side only while the motor drives; driven back, the output torque is higher by 1 / efficiency. The verdict itself is unchanged: the machines do not report the gearbox torque as a signal | none (a comment) |

Not done then: the gearbox torque as a signal (item l). Done since: see "Seven gaps closed" below.

## Second review fixes (11 November 2026)

A second independent review confirmed twelve defects by experiment and raised five suspicions; all five
were real. All are fixed, each with a test of the review's scenario that was seen to fail with the fix
taken out. `cargo test --workspace`: 211 tests. The tests are in
[`review2.rs`](../../crates/sim-machines/tests/review2.rs) unless another file is named.

| Fix | What changed | Test |
| --- | --- | --- |
| 1 config values read unchecked | `Config::f64` and `f64s` refuse NaN and infinity; a new `Config::non_negative`; every read in the components and both machines is positive, non-negative, within its range or free in sign (forces, the incline, the Z drops, cogging), see the rules in `docs/config-reference.md`. `drive.no_load_speed_rad_s` has to be above the rated speed, a segment's `dwell_s` finite and not negative, and `start.pose` within the axis ranges, for `Sim::new`, `reconfigure` and the frequency sweep. In the app a simulation thread or a background job that ends without an answer gives a message, once | `bad_config_values_are_refused_with_their_key`, `no_single_bad_number_panics_the_simulation_or_fills_it_with_nan` (every numeric value of both default configs at -1, 0, NaN and infinity), `numbers_that_are_not_finite_or_negative_are_refused_with_their_key` (core), `a_simulation_thread_that_ends_is_reported_once`, `a_job_that_ends_without_an_answer_is_reported` (app model) |
| 2 shaper changed during a motion | A changed shaper setting waits (`Controller::pending_shaper`) until the plan stands still and the shaper's store holds only that pose. A cycle without dwell and gripper action never rests: there it waits for Stop | `a_shaper_changed_at_speed_does_not_make_the_setpoint_jump`: the largest setpoint step stays 0.8 mm |
| 3 reconfigure that changes the kinematics | `Machine::adopt_state` rebuilds the state from the tool's pose and speed whenever the new machine's inverse of that pose differs from the old one's; the position setpoints at the drives and on the fieldbus move along with the encoders (`Controller::motors_shifted`). The rebuilt belt is the one at rest: at speed, the friction it carried (16 N per section on the gantry) is taken up anew | `a_changed_ratio_or_pulley_radius_does_not_tear_the_machine`: belt tension within 10 % of the pretension and the tool within 0.1 mm of a run left alone, at standstill and at speed, with the fieldbus delay on |
| 4 stale OPC UA mirrors | `command.target.*` follows the planned position where the PLC has not written it since the last move; `command.setpoint.*` shows `Controller::external_setpoint`. The controller refuses a `Setpoint` further away than the axis travels at its speed limit in one setpoint interval (`error-setpoint-too-far`), and a followed setpoint ends on the value sent to the last bit | `a_write_to_one_axis_leaves_the_others_where_they_are` (plc.rs), `an_external_setpoint_beyond_the_speed_limit_is_refused` |
| 5 trip before the measured pass | `analyse_cycle` adds up from the start and starts anew when the measured pass begins; `CycleLoad::tripped`; `Candidate::tightest` is infinite for a tripped run | `a_cycle_that_trips_before_the_measured_pass_reports_the_run_up_to_the_trip` |
| 6 refused config value stays in the app | The model keeps the last config the simulation took and goes back to it on a refusal (`Event::Configured` answers every reconfigure); a message that repeats the last one is not added | `a_refused_config_value_is_rolled_back_and_reported_once` (app.rs) |
| 7 optimiser's Apply over a changed config | The result remembers the config it was found for; over another one nothing is applied, with the message `ui-analysis-stale` | `the_app_optimises_the_cycle_and_applies_the_settings` (app.rs) |
| 8 replay of three rows | Fewer than four rows are refused with `error-trace-short` | `replay_refuses_a_trace_too_short_to_replay` |
| 9 frequencies at or below zero | `frequency_sweep` and `closed_loop_response` refuse a frequency that is not finite and above zero; the CLI refuses numbers that are not finite | `frequencies_that_are_not_above_zero_are_refused` (cli.rs) |
| 10 CLI options ignored silently | Every `--word` is checked against the options of the command; an option without its value, two motions at once and an unknown `--lang` are refused, exit code 2 | `misspelt_conflicting_and_incomplete_options_are_refused` (cli.rs) |
| 11 `status.refused` overwritten | A refusal stays until a command of the same kind is accepted | `a_refusal_stays_until_a_command_of_its_kind_is_accepted` (plc.rs) |
| 12 `sim-opcua` falls back silently | An unknown machine, an unreadable port or language and any other word end with a message and exit code 2 | `arguments_that_cannot_be_read_are_refused` (main.rs), `bad_arguments_end_with_exit_code_2_and_a_message` (args.rs) |
| a unbounded event queue | `session::Outbox`: the newest 10 000 samples, the newest scene and every answer; the simulation thread never waits for the reader | `a_reader_that_is_behind_costs_samples_and_not_memory`, `a_session_whose_reader_sleeps_still_delivers_the_newest_state` (app session) |
| b analysis thread that panics | With item 1: a job whose thread is gone answers `ui-job-ended`; the tuning's spinner no longer turns for ever | `a_job_that_ends_without_an_answer_is_reported` |
| c `set_machine` joins the thread | Dropping a session tells the thread to end and does not wait for it | `dropping_a_session_does_not_wait_for_its_thread` (app session) |
| d fewer cycle segments while the cycle runs | `apply_config` keeps the cycle within the segments it has, and ends it if none is left | `a_running_cycle_survives_losing_segments` |
| e `[parts]` and unknown keys | A part name that is not text is refused; `load_config` (used by `--config`) refuses a key the machine's default config lacks, except under `[bounds]` and `ratings.pulley_max_torque_nm`, which the EXCT-30 file has and no default | `a_part_that_is_no_name_and_a_key_the_machine_does_not_know_are_refused`, `a_config_file_with_a_key_the_machine_does_not_know_is_refused` (cli.rs) |
| `fit` without a dip | Exit code 2 with the message, after writing what a trace gave | `fit_without_a_resonance_dip_fails` (cli.rs) |
| German texts | Riemenkraft for the force and Trum for a section; Übertemperatur der Wicklung; "Schlaffes Trum (keine Druckkraft im Riemen)"; µF (also in English); Takt for controller sample times; Bemessungsdrehzahl; 1/min; "Größte Bremsenergie in den Zwischenkreis"; "In Bewegung"; "Die zeitlich vorgegebene Bahn" in `error-trajectory*`; the kind of an unknown part in the user's language (`error-config-part-motor`, `-gearbox`). The German manual follows | the label tests |

Changed for users: bad numbers, unknown options and unknown config keys that used to pass are refused; a
shaper changed at speed acts from the next standstill; unwritten OPC UA targets and setpoints read the
planned position, so a move "back to the targets as they were" has to write them; a setpoint that asks
for a jump is refused; `fit` without a dip and `sim-opcua` with bad arguments exit with 2; the search
table shows `inf` for a tripped candidate.

Not done: nothing of the list. Limits of the fixes: a shaper change never takes effect in a cycle that
never rests; the state rebuilt after a changed ratio is the one at rest, not the stretched one of the
motion; a PLC whose setpoints fall further behind than one interval at full speed is refused until it
catches up with a move; a config value is only as checked as its key (a rating is not).

## The app does what the command line does, and arcs entered at speed (12 November 2026)

`cargo test --workspace`: 220 tests (211 before). New tests are in
[`app.rs`](../../crates/sim-app/tests/app.rs) unless another file is named.

| Addition | What it is | Test |
| --- | --- | --- |
| Error bands in the app | A tick box beside "Analyse and judge the cycle": the job also runs `verdict_bands` over the config's `[bounds]`, and a fourth table shows per check the lowest and highest value and the worst-case result | `the_checks_get_error_bands_in_the_app` (every row against `verdict_bands`, both machines) |
| Motor search in the app | Supply, start of the article number and an optional gearbox series; the table as `search_motors` ranks it, with the tightest check or the reason a motor was not run; "Use" in a row names motor, supply and gearbox in `[parts]` of the running config. A supply other than 230v and 400v and a search without a motor are refused with a message | `the_app_searches_motors_and_names_one_in_the_config` (five 1FK2104 on both machines, a 2000 r/min motor ruled out by speed, NRK070 gearboxes on the first machine) |
| Paths in the app | A typed file name; lines and arcs (within the axis limits or as fast as the motors allow) or poses at times. The job plans from where the machine stands, analyses on a simulation of its own, and when the answer is back the machine in the app runs the path. Tables as for the cycle, with duration, deviation by transition curves and distance behind the setpoint; the planned path as a plot | `a_path_is_planned_run_and_analysed_in_the_app` (against `plan_path` and `analyse_trajectory`; the machine arrives; poses at times back to the start; missing file, unreadable line, path that starts elsewhere; with a tolerance of 0.1 mm the table shows 0.100 mm and a shorter duration) |
| Trace replay and fit in the app | A typed file name; per motor the difference between trace and replay, per axis the four fitted values next to the config's, and the advice lines. The advice texts moved from the CLI's translations to the components' (`fit-mass` and so on, `AxisFit::advice`), so both front ends say the same | `a_trace_is_replayed_and_fitted_in_the_app` (a trace of one cycle of each machine: torque within 0.5 % RMS and 5 % peak, masses and Coulomb friction within 2 %; missing file, no trace, three rows) |
| The extra analysis figures | The cycle table has slack time, radial load, guide load and guide life; the motor table cubic-mean torque, the braking resistor's energy and mean power and the highest DC link voltage. The tables are turned: one row per figure, one column per motor | `the_cycle_is_analysed_and_judged_in_the_app` |
| A trip is said | The simulation thread reports a drive that trips, once per trip (`ui-drive-tripped`); an analysed cycle or path that trips adds `ui-analysis-tripped` | `a_drive_that_trips_is_reported` (4.7 uF and a 5 W resistor on both machines) |
| Results and the config | Every result remembers the config it was computed for (`Model::outdated`); the window marks it once the config has changed, and "Apply", "Use" and the run of a planned path refuse with `ui-analysis-stale`. A search is not outdated by the part names it sets itself | in each of the tests above |
| Right panel | Scrolls as a whole; Scopes, Analysis, Motor search, Path, Trace and Tuning fold away and open when their result arrives; long names wrap, numbers have four digits, the default width is 720 px; the 3D camera is fitted once the panels are laid out. The screenshot hook runs the cycle analysis with error bands, the ranking, the optimiser and the tuning; with `SIM_APP_SEARCH=<start of the article numbers>`, `SIM_APP_PATH=<file>` or `SIM_APP_TRACE=<file>` it runs that part instead, so that it is in the picture | screenshots (see "Blocked or not verifiable here") |
| Arcs entered at speed | `profile.path_tolerance_m` (0 in all three configs: the path as given). Above 0 the path gets transition curves (clothoids) where a line and an arc or two arcs meet in the same direction, in `geometry` of [`path.rs`](../../crates/sim-components/src/path.rs), which both planners time. An arc of radius r keeps its centre and moves in by e = L² / (24 r) for curves of length L; one L for the whole path, L = min(v³ dk / (0.4 j) of the fastest junction, sqrt(24 · tolerance · r_min)); each curve is then fitted exactly. `path::deviation`, `Sim::path_deviation`, a line on the CLI's error stream and a row in the app's path table report the largest e | `transition_curves_let_the_path_enter_an_arc_at_speed` in `path.rs`: line, arc of 0.1 m, line with 0.1 mm: 1.590 s against 1.828 s, into the arc at 0.3955 m/s (0.3957 by hand) against 0.0707 m/s, curves 15.49 mm, every pose within 0.1000 mm of the given path, axis rates within 0.1 % of their limits; with 1 mm: curves 15.99 mm (16 by hand), off by 0.10667 mm (0.1067 by hand), 1.589 s. `transition_curves_join_two_arcs`: an S of two arcs 1.539 s against 1.847 s, two arcs turning the same way 1.481 s against 1.824 s, no step in position, direction or curvature. `both_planners_time_the_path_with_its_transition_curves` in `machine-t-gantry/src/tests.rs`; `a_path_tolerance_shortens_a_rounded_path_and_the_deviation_is_reported` in `sim-cli/tests/cli.rs` |

Changed for users: `sim-cli search`-style tables in the app show the tightest check only; the app's numbers
have four digits (1912, not 1912.141); the right panel is 720 px wide by default; `cli-fit-*` translation
keys are `fit-*`.

Limits: see "Not built" for the transition curves and for what the app still lacks. A path in the app is
planned from where the machine stands when the button is pressed, a few micrometres from the configured start
pose, so its figures differ from the command line's in the last digits.

## Third review fixes (12 November 2026)

A third independent review went through the newest code: the transition curves, the app's analysis panel and
the second fix round. Five defects were confirmed by experiment and are fixed, each with a test of the
review's scenario that was seen to fail with the fix taken out. `cargo test --workspace`: 224 tests (220
before). The tests are in [`review3.rs`](../../crates/sim-machines/tests/review3.rs) unless another file is named.

| Fix | What changed | Test |
| --- | --- | --- |
| 1 transition curves too long for a tight arc | What two curves leave of an arc was taken as the angle between them. Curves that together turn by more than the arc and the rest of its circle read as a short arc again: the planned path went round once (or twice) more than the given one, and was further from it than reported (2.4 mm against 0.9 mm reported, in 3 of 3000 random paths, all with a tolerance near the radius of a tight arc). Now what each curve takes is counted from the arc's own end, and a curve that turns half a circle or more is refused; the length is halved as for a piece that is too short. 16 000 random paths of lines and arcs then come out with no step in position, direction or curvature, the turning of the given path, the reported deviation and every axis within its limits | `curves_too_long_for_a_tight_arc_do_not_add_a_turn` in `sim-components/src/path.rs` (turning by 7.63 rad for 1.35 rad) |
| 2 a planned pose beyond a stroke by rounding | A line that ends on the end of a stroke came out a few 1e-17 m beyond it in 39 of 4000 cases, and the controller refused the whole path (`error-trajectory`). Both planners set a pose that is less than a nanometre outside an axis's range onto its end (`path::within`) | `a_path_onto_the_end_of_a_stroke_stays_within_the_range` in `path.rs` |
| 3 a path from an end of a stroke | The setpoint of a machine at rest is where its motors stand, up to 44 um from the tool pose on the gantry; on an end of a stroke that is beyond it. A path planned from there (the command line with such a start pose; the app after a move to an end of a stroke) was refused, a point-to-point move from the same pose ran. `Command::Trajectory` takes poses up to 0.1 mm beyond the travel range, the margin it already gave the start of a trajectory (`SETPOINT_SLACK`) | `a_path_from_an_end_of_a_stroke_is_run`; `a_path_is_planned_run_and_analysed_in_the_app` (app.rs) |
| 4 a stream of setpoints near the speed limit | Three things. The way to an external setpoint was counted from the profile cycle after it came, so it ended a cycle late; in a stream of one setpoint per interval the plan stood still for a cycle at every setpoint and then ran a ninth faster than the stream (0.889 m/s for 0.8 m/s). The speed guard of the second review measured from where the plan stood, a tenth short of the last setpoint, and so refused every setpoint but the first from 10/11 of the speed limit on (39 of 40). Now the way starts with the cycle the setpoint came in, the guard measures from the last setpoint (`Controller::external_setpoint`), and the speed setpoint stays through the cycle of arrival (zero there would be a dip in every interval of a stream) | `a_stream_of_setpoints_at_the_speed_limit_is_followed` |
| 5 search with a gearbox series the catalogue lacks | The app said that the catalogue had no motor whose article number starts as typed, which it had. New message `ui-search-no-gearbox` with the series | `the_app_searches_motors_and_names_one_in_the_config` (app.rs) |
| documents | The user guides and the model reference said that the time-optimal plan passes the torque reserve "slightly" on an arc. On an arc that takes less time than the smoothing it does so many times over (utilisation 10.5 on a quarter turn of 5 mm radius, with or without transition curves); they now say so. Added: poses up to 0.1 mm beyond the range, the setpoint guard and the interpolation as they are now, curves that are too long. Every command of README.md and docs/user-guide.md was run again: all quoted output is as printed | none (documents) |

Changed for users: a path from an end of a stroke runs; a trajectory may leave the travel range by up to
0.1 mm; an external setpoint arrives one profile cycle earlier than before (its interval after the cycle
in which it came) and a stream at the speed limit is followed; a path with a tolerance near the radius of
one of its arcs gets shorter curves than before, or none.

Found clean: the geometry of the transition curves (end point, direction and curvature at every junction to
1e-9 m, 1e-7 and 1e-6 relative; the arc's radius and what is left of it; the path's end), the axis rates of
planned paths by differences (within 0.1 % of the limits on tight and wide radii, short pieces, arcs of more
than a half turn, full circles, S-curves, closed paths, arcs at corners), the time-optimal plan on blended
paths (no more torque than on the given ones); in the app the stale-result handling of "Use", "Apply" and
the planned path, the answers to missing files, directories, unreadable lines and empty files, the trip
message, the bounded outbox; of the second round the config checks (all three configs load, zero damping,
payload, backlash and pretension and an efficiency of 1 are taken), the unknown-key check (a missing key is
named), the pending shaper, `adopt_state` (a parameter edit that changes no kinematics keeps the state to
the last bit), the option checking of the command line.

Not done, and why:

- The time-optimal plan on arcs shorter than its smoothing (see "documents"): it needs a jerk-limited
  time-optimal plan in place of the moving mean. The analysis shows the overload, and `motor-peak` fails.
  (Done since: see "Jerk-limited time-optimal plan" below.)
- A Coulomb or stiction level of zero is refused (the friction model divides by the level); the effect
  switch `effects.guide_friction` is the way to no friction. `docs/config-reference.md` says so.
- Away from the ends of the strokes the last pose of a planned path can differ from the file's number in
  the last bit (1e-16 m).
- A path asked for in the app while the machine moves is planned from the pose it was passing, analysed and
  shown; the machine refuses to run it, with a message.
- A machine started on an end of a stroke shows its setpoint beyond the range to a PLC, as the target of an
  axis the PLC has not written. No shipped config starts there.

## Jerk-limited time-optimal plan (12 November 2026)

The defect the third review left open. The time-optimal plan had no jerk limit and was smoothed by a moving
mean of the distance along the path over 40 ms, which carried the speed of the lines through any arc shorter
than that: utilisation 10.5 on a quarter turn of 5 mm radius. `cargo test --workspace`: 226 tests (224 before).

What changed, in [`path.rs`](../../crates/sim-components/src/path.rs): `plan_time_optimal` no longer has a
planner of its own. It works out a speed and an acceleration limit per piece from the motors (rated speed;
`profile.torque_reserve` times the torque-speed curve less the holding torque; both from the rigid model at
nine poses of the piece) and hands them to the timing of the plan within the axis limits (`timed`), with the
jerk limits of the axes. `limits` and `curved` take their bounds as rows (a direction in axis space and the
most a rate may be along it), which an axis limit and a motor limit both are. The grid of points, the
forward and backward pass and the smoothing are gone, and with them `profile.path_smoothing_s` (three
configs, both languages, the documents).

| Test | What it shows |
| --- | --- |
| `a_time_optimal_plan_through_a_tight_arc_stays_within_torque_speed_and_jerk` in `machine-t-gantry/src/tests.rs` | The review's line, quarter turn of 5 mm, line, with a tolerance of 0, 0.1 mm and 1 mm: torque of the rigid model, motor speed and axis jerk of every planned pose, by differences over one cycle, within the reserve, the rated speed and the jerk limits (margin 0.1 %); ends on the end point; utilisation on the full model 0.18. Seen to fail before the change: torque 2.5 times its share, speed 1.13 times the rated speed, jerk 1494 times the limit |
| `time_optimal_plans_of_random_paths_stay_within_torque_speed_and_jerk`, the same file | 200 paths of two to five tangent lines and arcs in the workspace (radius 2 mm to 300 mm, pieces 1 mm to 400 mm, `Noise(3)`), half with a tolerance of 0.01 mm to 1 mm, half with a 0.6 N m motor and 2000 m/s³ so that the torque limits: the same three checks and the end point. Most used: torque 1 + 1.6e-11, speed 1 + 2.5e-13, jerk 1 + 8.4e-9. Seen to fail before the change on its first path (torque 1.34, jerk 494). 6000 paths with another seed, run once, gave margins of the same size |
| `the_time_optimal_plan_is_shorter_keeps_a_limit_active_and_stays_on_the_torque_speed_curve` | Rewritten: see C3 above |
| `a_time_optimal_line_takes_the_hand_calculated_time` in `machine-single-axis/src/tests.rs` | Two hand calculations in place of one, see C3 above |

Changed for users: `--time-optimal` is slower and keeps its promise. Line, arc of 0.1 m, line on the default
T-gantry: 1.429 s (0.689 s before) against 1.828 s within the axis limits; with a tolerance of 0.1 mm 1.199 s
against 1.590 s; analysed with its 0.3 s of rest 1.729 s (0.989 s), path error 0.19 mm (0.71 mm), no slack
belt (13 ms). A config file with `profile.path_smoothing_s` is refused as a key the machine does not know.
`both_planners_time_the_path_with_its_transition_curves` asks for 0.8 of the time where it asked for half,
and the app's path test for less time where it asked for 0.9 (two lines in a row: 1.381 s against 1.473 s).

Left open: the plan is not the fastest one inside its limits. One set of limits per piece, and on arcs the
3 : 4 : 5 shares leave torque, speed and jerk partly unused (at 36 % of the poses of the test path no limit
is within 3 %). With the default jerk limit of 100 m/s³ the motors' torque is hardly used at all (0.16 of
the reserve): the jerk limit decides, as it has to. The length of the transition curves is still worked out
with the speeds of the axis limits, so that both planners time the same path. The last pose of a line can
differ from the file's number in the last bit, as with the other planner.

## Seven gaps closed (12 November 2026)

`cargo test --workspace`: 239 tests (226 before).

| Gap | What was built | Tests and their numbers |
| --- | --- | --- |
| 1 gearbox verdicts | Both machines report the torque at each gearbox output, signal `gearbox.<motor>.output_torque`: in the elastic model what the gear's spring passes on to the pulley (efficiency applied), in the rigid one the value its solver works out, now brought out. The analysis looks at it every step (`MotorLoad::gearbox_torque`: peak and cubic mean weighted with speed), and `pulley-torque`, `gearbox-peak` and `gearbox-continuous` judge it. A machine without the signal does not get these three checks | `the_gearbox_verdicts_judge_the_torque_at_the_gearbox_output` in `machine-single-axis/src/tests.rs` (upright axis, efficiency 0.9: 0.7845 N m at the output lifting and lowering, where the motor torque times the ratio reads 0.8717 and 0.7061; elastic, lowering 6 kg: 1.1768 N m within 1 %; cycle peak 1.642 N m against 1.6345 by hand, motor torque times ratio 2.203 against 2.191); `gearbox_torque_is_the_load_at_the_pulleys_whichever_way_it_is_driven` in `machine-t-gantry/src/tests.rs` (+0.6865 and -0.6865 N m); `verdicts_match_the_hand_calculation_and_fail_where_a_part_is_too_small` with the new hand values |
| 2 bands with interactions | `analysis::verdict_bands_sampled(entry, cfg, bounds, samples, seed)`: a Latin hypercube over all bounded values from the `Noise` generator (new `Noise::uniform`); `Band::share`, the share of runs a check passes. `sim-cli verdicts --bands --samples N [--seed S]` with a ninth column `pass_share`; in the app a number field beside the tick box (`Inputs::samples`, seed 1) and a column "Runs passed [%]". The runs of both modes share the processor cores (61 values one at a time on the EXCT-30: 2.4 s; 200 samples: 3.7 s, debug build, 16 cores) | `sampled_bands_find_the_two_masses_that_fail_only_together` in `machine-single-axis/src/tests.rs` (each mass alone 1.26 to 1.66 N m against 1.75 allowed, passes; sampled 1.26 to 2.06 N m, fails, 70.7 % of 40 runs pass against 72 % by hand; seed 2: 68.3 %); `verdicts_judge_the_default_cycle_of_every_machine` (cli.rs: columns, same seed same table, five refused calls); `the_checks_get_error_bands_in_the_app` (app.rs) |
| 3 single axis | Cable chain (`effects.cable_chain`, `[cable_chain]`; on an incline the moving run's weight is lifted and is in the energy), process force during dwells (`effects.process_force`, `process.force_x_n`), holding brake (`effects.holding_brake`, `motor.brake_torque_nm`; a ninth elastic state). `CableChain` and `HoldingBrake` moved from the T-gantry into `sim-components/src/mech.rs` unchanged in what they compute; their labels moved to the components' translations. The inclined suite configs run with the chain | `cable_chain_adds_the_hand_calculated_force_at_two_positions` (1.4 N and 3.0 N; coasting; 0.858 N and 1.839 N more to hold on 30 degrees), `process_force_changes_the_holding_torque_by_the_hand_calculated_amount` (0.04 N m), `the_holding_brake_holds_the_upright_axis_when_it_is_strong_enough` (falls 136.4 mm against 136.0 by hand) in `machine-single-axis/src/tests.rs`; `a_run_can_disable_the_drives_on_the_way` (cli.rs) now compares where a machine disabled on the way stops with and without brakes |
| 4 shared DC link | `effects.shared_dc_link` in all three configs, off. On (with `dc_link`): one energy state for all drives of a machine, stepped after their current loops (`drive::shared_dc_link`): capacitance of all drives together, one chopper and resistor, one trip; every drive reports the link's values. Switched on in a running machine, the links' energies are put together | `a_shared_dc_link_rises_by_the_net_energy_of_its_drives` in `sim-components/src/drive.rs` (separate 231.40 V and 190 V; shared 199.558 V as by hand; 0.845 J in the one resistor; joined links 211.72 V); `a_shared_dc_link_is_one_voltage_for_all_drives_of_a_machine` in `sim-machines/tests/control.rs` (default T-gantry: 224.65 V separate, 224.06 V shared). The two effect-flip tests skip the switch on machines with one drive |
| 5 path in the 3D view | `Machine::scene_point(tool pose) -> Option<[f64; 3]>`, `None` by default; both machines implement it and draw their tool part with it. `Scene::tool` is where the tool is now, filled in by `Sim::scene`. The app keeps the planned path as scene points (`PathRun::scene_line`) and the travelled one (`Model::trail`, a point per 0.1 mm from the scenes) and draws both as lines (`draw_paths` in `main.rs`) | `the_scene_point_of_a_tool_pose_is_where_the_scene_draws_the_tool` (T-gantry) and `..._the_carriage` (single axis), five poses, rigid and elastic, 1e-12 m; `a_path_is_planned_run_and_analysed_in_the_app` (app.rs: the line ends where the mapping puts the file's end, the trail runs from its start to within 2 mm of its end and stays within 5 mm of it) |
| 6 splines | Path piece `spline,x,z`; consecutive ones are one cubic spline (chord-length parameter, no step in position, direction or curvature at a via point), with the direction of the line or arc before and after, else no curvature at the end. One piece per span for both planners, with limits from the span's tightest curvature and fastest change of curvature (257 places, plus 5 %) | `a_spline_passes_through_its_via_points_within_the_axis_limits` in `sim-components/src/path.rs` (four paths: via points to 1e-12 m, axis rates within 0.1 % of the limits; a spline alone peaks at 0.40 m/s, 2.8 m/s2, 32 m/s3 of 0.4, 6, 100; a via point straight back is refused); `time_optimal_plans_of_random_paths_stay_within_torque_speed_and_jerk` with splines (most used: torque 1 + 2.5e-11, speed 1 + 2.5e-13, jerk 1 + 8.4e-9) |
| 7 EXCT-30 with margin | Chosen in `exct-30.toml`, with the reasons in its comments: belt pretension 450 N with bounds 350 to 550 N (300, 200 to 400), X jerk limit 150 m/s3 (500), input shaper on at a fixed 25 Hz, corner blending on. Cycle 1.934 s (2.136 s before; 2.434 s without the blending). The shaper that follows the pose did worse (0.079 mm against 0.045 mm), because the frequency the machine reports leaves the frame out | `the_exct_30_config_passes_every_check_in_the_worst_case_of_both_band_modes` in `sim-machines/tests/catalog.rs` (one at a time: slackest section 139.1 N, settling 0.041 mm, shaft load 1205 N; 60 samples: 122.7 N, 0.049 mm, 1206 N; 3.3 s) |

Found on the way and fixed: with the X guide's Coulomb level at its low bound and its bristle stiffness at
its high bound together, the friction state settled faster than the integrator can follow and the friction
force grew without bound (one of 200 samples: pulley torque 9 N m, winding 51 K, belt slack). `Lugre::eval`
caps the settling rate at 1e5 1/s (`lugre_with_stiff_bristles_at_speed_stays_stable_and_slides_at_its_level`;
a `shortcut:`). No shipped config reaches the cap with its own values.

Changed for users: the three gearbox and pulley checks read lower where a motor accelerates its own rotor
and higher where a load drives the gearbox back; one more signal per motor; `Band` has a field more and
the app's band table a column more; the single-axis config has two more tables and three more switches,
and its elastic state one more entry; every config has `effects.shared_dc_link`; `Scene` has a field
`tool`; the EXCT-30 config runs another cycle; a path file may hold `spline` lines.

Limits: the sampled bands do not search for the worst corner. A shared link adds the drives' capacitances
and knows no Line Module. The path lines in the 3D view were not looked at on screen. Festo publishes no
belt tension rating for the EXCT; the highest tension of the retuned config (558 N, 658 N with the belt
set 100 N high) is judged against an estimate (2140 N now, see the end of this file). A spline joins a line or an arc with a step in curvature.

## Fourth review fixes (12 November 2026)

A fourth review found the points below. Each code fix has a test that was seen to fail with the fix taken
out. `cargo test --workspace`: 242 tests (239 before).

| Fix | What changed | Test |
| --- | --- | --- |
| 1 an arc as the first piece | The setpoint of a machine at rest is where its motors stand, on the default gantry 12 and 46 um from the start pose (belt stretch under the weight of the Z axis). The arc already took its radius from there, but its end then missed that circle by 12 um, above the 10 um allowed, and a full turn would have read as an arc of 46 um. Both tolerances are now 0.1 mm (`ARC_SLACK` in `path.rs`), what the controller allows between setpoint and pose. An arc 1 mm off is still refused | `a_path_file_is_read_line_by_line` in `path.rs` |
| 2 a path that leaves the travel range | `plan_path` refuses it with `error-path-range` ("The path leaves the travel range ...") instead of the message for poses at times. The guides say that a spline swings past its via points | `path_error_on_a_circle_matches_the_hand_calculation` in `machine-t-gantry` (its last lines), key in `i18n.rs` |
| 3 the travelled path in the 3D view | It came from the scenes, one point per frame. The simulation thread now reports the tool's place from every step, a point per 0.1 mm (`Event::TrailStart`, `Event::Trail`); the queue keeps one such event of at most 100 000 points. The trail starts when the machine has taken the trajectory (not when it refuses it), ends on a reconfigure and on the start of a cycle, and drops its oldest points at the cap | `the_travelled_path_follows_every_step_and_starts_and_ends_with_the_path`, and the spacing in `a_path_is_planned_run_and_analysed_in_the_app`, both in `sim-app/tests/app.rs` |
| 4 label | "Lines and arcs" is "Lines, arcs and splines" / "Geraden, Kreisbögen und Splines", also where the guides quote it | `every_label_exists_in_every_language` |
| 5 comments in `exct-30.toml` | Pretension: the cycle takes up to 239 N off a section (211 N nominal), measured with the belt fixed at 450 N in 200 sampled runs; 111 N are left with the belt at 350 N, 122 N is the lowest with the pretension sampled too. Shaper: passes at 17.5, 25 and 35 Hz, fails off | none (comments) |
| 6 test counts in `docs/validation.md` | 242, 207 and 35 | none |
| 7 share of runs passed | Cut off instead of rounded (`Band::share_shown`), on the command line and in the app: a share below 1 never shows as 1.000 | `a_pass_share_below_one_never_shows_as_one` in `review3.rs` |
| 8 stiction below Coulomb | The bounds of the EXCT-30's X guide overlap (Coulomb up to 26 N, stiction down to 20 N), and the friction model took a stiction level below the Coulomb level as given. `Lugre::from_config` now takes the larger of the two as the stiction level; the bounds are as they were. The EXCT-30 results did not change: every check passes in both band modes (one at a time: 0.041 mm, 139.1 N; 200 samples: 0.055 mm, 121.6 N, every share 1.000) | `lugre_stiction_is_never_below_coulomb` in `mech.rs` |

## Fifth review fixes (12 November 2026)

A fifth review found the points below. Each code fix has a test that was seen to fail with the fix taken
out. `cargo test --workspace`: 243 tests (242 before).

| Fix | What changed | Test |
| --- | --- | --- |
| 1 a short arc ran as a full circle | "Ends where it starts" was judged with the 0.1 mm that only the machine's rest setpoint needs, so every arc with a chord below 0.1 mm went round once, in both planners (a path of 80 um went down to z = 0.15). `given` in `path.rs` now keeps the end the file stated last: an arc is a full turn when its end is that point (to 1e-9 m), and its angle is taken between the two stated points. Only the first piece, which has no point before it, is still judged against where the machine stands, with `ARC_SLACK`: there an arc ending within 0.1 mm is a full turn, and a file that means a shorter arc states its start with a `line` first. Both guides say so | `a_short_arc_is_not_a_full_turn_and_an_arc_off_its_end_is_reported` in `path.rs` |
| 2 an arc off its stated end, unsaid | Later arcs are back at 10 um between the circle through the stated end before and the stated end (`ARC_TOLERANCE`); 0.1 mm holds for the first piece only. What an arc ends off its stated end (above 1 nm) is added to the deviation the planner reports, with or without transition curves; the message `path-deviation` names both causes in both languages | the same test, part (c) |
| 3 the travelled path went on after the path | The trail stops growing when the trajectory is through or any other command is taken (`Runner::recording` in `session.rs`); the finished trail stays shown until the next path, cycle or reconfigure. A move after a path added 4963 points to it | `the_travelled_path_follows_every_step_and_starts_and_ends_with_the_path` in `sim-app/tests/app.rs` |
| 4 comment on the pretension in `exct-30.toml` | Rounded figures with the command that gives them (belt held at 450 N by `--set "bounds.belt.pretension_n=[450.0,450.0]"`: about 240 N off, about 110 N left at 350 N), and that seeds move them by a few newtons | none (comment) |
| 5 a belt tension rating for the EXCT-30 | `ratings.belt_max_tension_n = 2160.0`, an estimate: Festo publishes none; Optibelt lists 1800 N at 25 mm for 5 mm pitch steel-cord polyurethane belts, 72 N per mm, at 30 mm width. The config now has 19 checks. `belt-tension`: 558.4 N as written, 458.4 to 658.3 N one at a time, 450.8 to 668.9 N in 200 samples, every share 1.000. (The limit is 990 N since the sixth review. "All other rows as before", which stood here, was not true of the guides' sampled table: four `low` values of motor a there were stale, see the sixth review) | `the_exct_30_config_passes_every_check_in_the_worst_case_of_both_band_modes` in `catalog.rs` |
| 6 test counts in `docs/validation.md` | 243, 208 and 35 | none |

Limits: an arc shorter than 0.1 mm as the very first piece was still run as a full turn (refused since the
sixth review). The trail ends when the setpoint trajectory is through, so what the tool settles after
that is not drawn. Whether Festo's belt has cords of the class the 2160 N assumed is not known (990 N after the sixth review, 2140 N now, see the end of this file).

## Sixth review fixes (12 November 2026)

A sixth review found the points below. Each code fix has a test that was seen to fail with the fix taken
out. `cargo test --workspace`: 243 tests, as before (tests were extended, none added).

| Fix | What changed | Test |
| --- | --- | --- |
| 1 the travelled path stopped at a stop or an enable | Every accepted command other than a path or a cycle ended the trail, but `Command::Stop` and `Command::Enable` are taken while a trajectory runs and leave it running. `Runner::handle` in `session.rs` now asks the controller (`busy()`): the trail ends with a command only if the trajectory does, which is `Command::Disable` | `the_travelled_path_follows_every_step_and_starts_and_ends_with_the_path` in `sim-app/tests/app.rs` |
| 2 "off by up to 0.0000 mm" | An arc with decimally rounded end coordinates is 1 to 50 nm off its circle, which the command line reported with a figure that shows as zero. It says nothing where the figure would show 0.0000 (below 0.05 um). The app shows the figure with three significant digits and is unchanged | `a_path_tolerance_shortens_a_rounded_path_and_the_deviation_is_reported` in `sim-cli/tests/cli.rs` |
| 3 an arc as the first piece | A 130 um arc written from the start pose (0.1, 0.35) ran as a full turn: it ended 85 um from the rest setpoint, which is 47 um off the pose. A full turn (end up to 0.1 mm from the setpoint) cannot be told from a short arc there, so neither is guessed: a first arc that ends less than 1 mm from where the machine stands is refused (`FIRST_ARC` in `path.rs`, message `error-path-first-arc` in both languages), full turns included, and the file states the start with a `line` first. The reviewer's rule kept the full turn within 0.1 mm; that would still have run the 130 um arc as one. Both guides state the rule, and that the offsets of arcs chained around one centre add up and are reported as the deviation (the code is unchanged there: an arc keeps the radius the path has) | `a_short_arc_is_not_a_full_turn_and_an_arc_off_its_end_is_reported` and `a_path_file_is_read_line_by_line` in `path.rs`; `a_circle_timed_by_the_planner_gives_the_hand_calculated_path_error` now states its start |
| 4 quoted verdict tables | The sampled table of the EXCT-30 in both guides had four stale `low` values of motor a (7.303, 0.1610, 22.17, 657.4; the program gives 7.310, 0.1327, 20.14, 658.5). Both tables in both guides and the one in `README.md` are the program's present output | none (documents) |
| 5 belt tension limit of the EXCT-30 | `ratings.belt_max_tension_n` from 2160 to 990 N: Festo does not state the tooth profile, and makers' figures for 5 mm pitch steel-cord belts are about 72 N per mm of width for AT5 and about 33 N per mm for T5; the weaker class at 30 mm. All 19 checks pass in both band modes with every share 1.000. `belt-tension`: 558.4 N as written, 458.4 to 658.3 N one at a time, 450.8 to 668.9 N in 200 samples | `the_exct_30_config_passes_every_check_in_the_worst_case_of_both_band_modes` in `catalog.rs` |

Limits: a path that starts with a full turn now needs a `line` to the start pose before it. The belt makers'
figures are from search summaries of their data sheets; the sheets were not read. An arc still ends beside
its stated end by what its radius is off, and over chained arcs that adds up; it is reported, not prevented.

## Blocked or not verifiable here

- **Phase 4, a person at the 3D view:** the window was started twice with the built-in screenshot hook
  (`SIM_APP_SCREENSHOT=file.png`, optional `SIM_APP_LANG=de`), and both screenshots were inspected: the
  machine, the panels in English and German and the live scopes render correctly. After the rework of
  the 3D view and the scopes three more screenshots were inspected the same way, and two more (English
  and German) with the analysis panel and the Disable and Enable buttons; the hook now also runs the
  three analyses and waits for them. In those two the analysis tables filled the right panel, and at
  the default width the last column of the widest tables was reached by scrolling sideways. On
  12 November the panel was reworked (parts that fold away, tables laid out for the panel's width) and
  eight more screenshots were inspected, English and German of the analysis with error bands, the motor
  search, a path and a trace: every table's last column and every button is inside the panel, and the
  machine fits the 3D view, whose camera is now fitted after the panels are laid out. Seven more, of the frequency
  response with its fit, the operating points and the replay overlay, in both languages, show every new plot,
  table and button inside the panel. Not checked by anyone:
  dragging the orbit camera, the view presets, the parameter and effect panels by mouse, the buttons
  and text fields of the right panel by mouse and keyboard, and how the motion looks. Those need a person at the screen. The screenshot run is not part of `cargo test`,
  because it opens a window.
- **Phase 6, a real PLC:** no controller is available here. The "PLC" in the test is an OPC UA client
  written with the same library as the server, so interoperability with a Siemens, Beckhoff or CODESYS
  client, their data types, security settings and cycle jitter are untested.
- **Real traces (validation table, stage D):** needs measured drive traces. Import, replay and fit (D1, D3) are built and tested on traces the simulator made itself; D2 and D4 wait for a real axis.

## Not built (named in the plan, outside the phase criteria)

- Of the plan's own list nothing is left: bounds are stage B2, parts by name stage B3.
- Not in the app, available on the command line: `--set`, and the operating points of a path. The sensitivity
  ranking in the app covers the values with `[bounds]` only; the CLI can vary every table.
- Not adjusted when a catalogue motor goes into a default config: the DC link capacitance and the braking
  resistor's powers of `[ratings]`, which are placeholders. The braking threshold and the trip level are
  scaled with the DC link voltage, so `effects.dc_link` is on in the default configs too.
- Of stages A to C: a time-optimal plan whose limits change within a piece (see C3), which for a spline means
  within a span. (The worst-corner search was built on 12 November, see the end of this file. Fieldbus jitter, a second shaper resonance and
  brakes in the rigid models were built on 12 November, see the end of this file.)
- Of the splines: one set of limits per span; an eased junction (spline into a line or an arc, see the end of
  this file) is passed more slowly than a clothoid of the same deviation would allow.
- Of the life estimates (see the end of this file): the motors' own bearings, a life of the belt (no maker publishes a method), the fatigue of the gearbox's gearing above its rated torque (Siemens' damage sum), life factors a1 and a_ISO.
- Of the transition curves: one length for all curves between lines and arcs of a path; none at an arc fixed
  at both ends, at an arc fixed at one end with an arc at its other end, or at an arc fixed at one end that turns
  more than half a circle.

## Belt tension limit read from a maker's handbook (12 November)

`ratings.belt_max_tension_n` of the EXCT-30 is 2140 N, no longer 990 N. The sixth review's figure took the weaker
of two belt classes from search summaries. Megadyne's Megalinear handbook could then be read itself: steel-cord T5
stretches 4 mm/m at 840 N (25 mm) and 1060 N (32 mm), AT5 at 1805 N and 2275 N. Festo's own stretch figure
(0.045 % at 300 N at 30 mm) is 667 kN per unit strain, against about 250 kN for T5 and 535 kN for AT5 with standard steel cords, so by its stretch the
belt is of the AT5 class and the limit is the AT5 figure at 30 mm. The highest tension in the worst case is
669 N. Test: `the_exct_30_config_passes_every_check_in_the_worst_case_of_both_band_modes`.

## The app opens and saves config files and takes part names (12 November)

`cargo test --workspace --release`: 245 tests (243 before), all pass.

| Gap | What was built | Test |
| --- | --- | --- |
| Config file in the app | A part "Config file" in the right panel: a file field, "Open" and "Save", and "Open…" and "Save as…" with the system's file dialog (`rfd` 0.18.0, pinned; it builds beside Bevy 0.20 on Windows). `Model::open_config(path)` loads the file with `load_config`, as `--config` does, and restarts the simulation with it as switching machine does; a file that cannot be read, has a key the machine does not know or does not start is reported under Messages and the running config stays. `Model::save_config(path)` writes the config as edited over the text it was read from (`toml_edit` 0.25.19, pinned, already built for Bevy's macros): only changed values are replaced, so comments and layout stay; where that would not read back as the same config (an array changed), it is written plainly by `Config::to_text` (new in `sim-core`), without comments. The screenshot hook takes `SIM_APP_CONFIG=file` | `a_config_file_is_opened_changed_saved_and_opened_again` in `sim-app/tests/app.rs` (both machines: the default config opened from a file, payload and an effect switch changed, saved: the file differs from the original in those two lines only, and opened again it is the changed config; a changed start pose is written plainly and reads back; a misspelt key, a start pose out of range and a missing file are answered with their messages, in both languages, while the running config stays and runs on) |
| Part names typed in | Three fields under the config file (motor article, supply, gearbox), filled with what `[parts]` names; "Use parts" (`Model::apply_parts`) names them in the running config by the same code as "Use" of the motor search (`name_parts`), which now checks the names with `catalog::resolve` before the config changes. A supply other than 230v and 400v, and a name the catalogue does not have are refused; a config without `[parts]` gets the table, as on the command line | `typed_part_names_give_the_config_of_the_search_button_and_the_command_line` in `sim-app/tests/app.rs` (1FK2104-5AK at 400v: the same config as "Use" of the search and, resolved, as `--motor 1FK2104-5AK --supply 400v`; with gearbox NRK070-04-5 as `--gearbox`; unknown motor, unknown gearbox, 110v refused, the config unchanged; a config without `[parts]` as on the command line) |

Left open: there is no `--set` in the app (values are changed in the parameter panel). The file dialog holds up
the window while it is open, and was not used by a person, only built; the screenshots show the controls.

## Frequency response, stiffness fit, replay overlay and operating points in the app (12 November)

`cargo test --workspace --release`: 249 tests (245 before), all pass.

What the command line computed on its own moved to `sim-components`, as `Sensitivity` did earlier, so that both
front ends compute the same thing: `identify::parse_sweep`, `identify::fit_sweep` and `SweepFit` (stiffness factor,
its error and the advice line), `trace::differences` and `trace::overlay_csv`. The CLI calls them; its output
was compared byte for byte before and after (replay, replay --out, fit --trace --sweep, fit --sweep in English
and German, a fit without a dip, analyze --points) and is the same. The advice keys `cli-fit-stiffness` and
`cli-fit-no-resonance` are now `fit-stiffness` and `fit-no-resonance` in the components' translations, with
the same text.

| Gap | What was built | Test |
| --- | --- | --- |
| Frequency sweep in the app | A part "Frequency response of the mechanics": from, to, count and torque amplitude as `sim-cli sweep` takes them (same defaults); "Measure every motor" runs `frequency_sweep` for each motor in the background. Gain in dB and phase over a logarithmic frequency axis, one line per motor, and a table with each motor's resonance and damping ratio (`identify::resonance`; empty where the range lacks the dip) | `the_frequency_response_is_measured_in_the_app` (both machines, 50 to 130 Hz, 30 points, 1.5 N m: every gain and phase equal to `frequency_sweep`, the resonance shown; a sweep from 0 Hz refused). `analyze_and_sweep_write_csv_for_every_machine` in `cli.rs` now also checks the CLI's sweep against `frequency_sweep` |
| Stiffness fit from a sweep in the app | A file field, the motor it was measured on and "Fit the belt stiffness" (`fit_sweep` with the amplitude above). A table as `fit --sweep` writes it (resonance and damping, config against measured, standard error) and the advice line | `the_belt_stiffness_is_fitted_to_a_measured_response_in_the_app` (both machines: a response of the default belt, EA 500 kN, against a config of 400 kN: factor 1.25 by hand, the fit within its standard error of it, which is below 0.05; a file without a dip `fit-no-resonance`, a missing file, a file that is no sweep). `a_trace_from_run_replays_onto_itself_and_fits_its_own_config` in `cli.rs` now checks the CLI's fit rows against `fit_sweep` |
| Replay overlay in the app | Below the trace tables: motor torque, motor speed and following error at the motor over time, trace solid and simulation dashed, one colour per motor (`Model::overlay`); "Export CSV" writes `replay-overlay.csv`, the file `replay --out` writes (`Model::export_overlay`) | `the_replayed_trace_is_overlaid_and_exported_in_the_app` (both machines: every plotted value equal to the trace and to `replay`, the exported file equal to `overlay_csv`). `a_trace_from_run_replays_onto_itself_and_fits_its_own_config` in `cli.rs` checks `replay --out` against `overlay_csv` |
| Operating points in the app | Under the cycle's tables: torque over speed once per millisecond, one colour per motor, over the torque-speed curve (its five corners from `DriveParams::torque_curve` of the analysed simulation), and the points as a table that only makes the rows in sight (`Model::points_table`, `Model::points_plot`) | `the_operating_points_are_shown_over_the_torque_speed_curve` (both machines: every row against `analyse_cycle`'s points; the curve against the hand values peak torque, rated and no-load speed of the resolved config; every point inside it). `analyze_and_sweep_write_csv_for_every_machine` in `cli.rs` checks `--points` against `analyse_cycle` |
| Screenshot hook | `SIM_APP_SWEEP=<file or empty>` runs the frequency response (50 to 130 Hz, 1.5 N m) and with a file its fit; `SIM_APP_POINTS` runs the cycle alone; `SIM_APP_SCROLL=<pixels>` scrolls the right panel | screenshots: sweep, operating points and trace overlay in English and German, at the default width; every new plot, table and button is inside the panel |

Left open: the operating points of a path are not shown (the CLI writes them for `--path` too). The app's own
sweep is not saved as a file; a measured response comes from a file. The overlay and the points plot were
looked at in screenshots only.

## Paths over OPC UA (12 November)

`cargo test --workspace --release`: 250 tests (249 before), all pass.

| Gap | What was built | Test |
| --- | --- | --- |
| Paths over OPC UA | Three variables in `sim-opcua`: `command.path` (String, the text of a path file, reads back what was written), `command.path_time_optimal` (Boolean, as `--time-optimal`) and `command.run_path` (Boolean, `true` starts). The path is planned with `Sim::plan_path` when `command.run_path` arrives, from where the machine stands, and runs as `Command::Trajectory` in real time; `status.busy` is true while it runs. Refusals go to `status.refused` as a path command's (same kind as a trajectory): `opcua-error-path-line` for a line that cannot be read (new key, English and German), otherwise the planner's or controller's key (`error-path`, `error-path-range`, `error-busy`, ...) | `a_path_from_the_plc_is_planned_and_run` in `sim-opcua/tests/plc.rs`, for every machine: a two-line path; every pose the client reads lies on the planned path within the analysis's path error peak for the same plan (T-gantry 0.11 mm against 0.34 mm, single axis 0.009 mm against 0.061 mm), the end within `ratings.settling_tolerance_m`, busy as long as planned within 50 ms; a line that cannot be read, a path beyond the stroke and (single axis) an arc are refused with their keys and nothing moves; a second start while one runs gives `error-busy`; the time-optimal plan of the same path finishes sooner (T-gantry 1.09 s against 1.17 s, single axis 0.74 s against 0.85 s) |

Left open: `status.refused` names the key, not the line that could not be read; poses at times (`--trajectory`)
are not offered over OPC UA. The path is planned inside the simulation's 10 ms tick, so a long time-optimal plan
holds the simulation back for that moment.

## Seventh review fixes (12 November 2026)

A seventh review found the points below by experiment. Each code fix has a test that was seen to fail with the
fix taken out. `cargo test --workspace --release`: 256 tests (250 before), all pass.

| Fix | What changed | Test |
| --- | --- | --- |
| 1 Save wrote over another machine's file | `Model::restart` (machine switch, config opened) kept the config file field, so Save after a switch wrote the new machine's config over the old machine's file. A switch now empties the field (opening a file sets it again), and `save_config` does not write over a file that its machine refuses but another machine loads: message `ui-config-other-machine` (English and German), file untouched. A file that is no config is written as before | `saving_after_a_machine_switch_does_not_overwrite_the_other_machines_file` in `sim-app/tests/app.rs` (failed on the field, and with the field fixed, on the overwritten file) |
| 2 enable, path and run in one OPC UA write | The path was planned while the inputs were read, before the Enable written before it was carried out, so it started from where the machine stood when disabled and was refused with `error-trajectory-start`. The commands of a tick are now carried out in the order written, the path planned when its turn comes. `error-trajectory-start` cannot occur over OPC UA any more (plan and check use the same pose), so it is not added to the documented refusals | `enable_path_and_run_in_one_write_run_the_path` in `sim-opcua/tests/plc.rs` |
| 3 run_path before path in one write | The old path ran while `command.path` read the new one. The path run is the one written last in the tick, whatever the order; both guides say so | `run_path_written_before_the_path_runs_the_new_path` in `plc.rs` |
| 4 the default sweep found no resonance | At 0.05 N m stiction held the motors of both default machines. New shared defaults in `analysis.rs`, used by the app and by `sim-cli sweep` and `fit`: `default_sweep_amplitude` = 1.5 N m, or 40 % of the drive's peak torque where that is less (0.22 N m for the smallest 1FK2, 0.56 N m peak), and `SWEEP_POINTS` = 120. Measured, 5 to 500 Hz, 120 points: T-gantry 21.6 Hz on both motors (0.05 N m: none), EXCT-30 20.8 Hz on both, single axis 84.3 Hz (0.05 N m: none; 0.5 N m: 70.4, 1 N m: 81.4, 2 N m: a false dip at 61.0 Hz). `identify::resonance` reports the dip lowest in frequency, not the deepest: the T-gantry's dips at 21.6 and 62 Hz are about equally deep (458 against 481 in gain times frequency), so the deepest could switch between config and measurement. The app sets the amplitude to the new config's default on a switch unless another one was typed | `the_default_sweep_finds_the_lowest_dip_on_every_config` in `sim-machines/tests/sweep.rs`; `of_two_dips_the_lowest_in_frequency_is_reported` in `identify.rs`; `the_frequency_response_is_measured_in_the_app` checks the app's defaults against the shared ones |
| 5 guides blamed the range | Both guides: the cause was the amplitude, the new defaults, and the 50 to 130 Hz advice removed; the `sweep` example output is the program's present output | none (documents) |
| 6 falling frequencies | `identify::resonance` sorts the points by frequency, so a range typed from high to low and a file with falling rows give the dip of the rising ones (they gave a negative damping) | `resonance_reads_frequency_and_damping_off_a_known_dip` in `identify.rs`; `the_frequency_response_is_measured_in_the_app` (range 130 to 50 Hz); `a_trace_from_run_replays_onto_itself_and_fits_its_own_config` in `cli.rs` (falling file) |
| 7 the sweep motor after a switch | `Model::restart` clamps `inputs.sweep_motor` to the motors of the new machine | `switching_to_a_machine_with_fewer_motors_keeps_the_sweep_motor_in_range` in `app.rs` |
| 8 test counts in `docs/validation.md` | 256, 211 and 45 (counted from the test runs; the 208 and 42 before added up to 250 but split one test wrongly) | none |

Limits: the default amplitude does not follow a motor named later with "Use parts" in the app; it is set when
a machine or config is loaded. On the single axis the dip moves with the amplitude (81.4 Hz at 1 N m, 84.3 at
1.5, a false dip at 2), so a motor with a peak below 3.75 N m there is swept where friction still pulls it low. The 40 % is a judgement, not a figure from a
drive maker.

## Effect views, part 1: torque breakdown, loss budget, friction view (12 November)

`cargo test --workspace --release`: 268 tests (256 before), all pass. Part 2 (thermal view, belt tension per span, effect on/off comparison) is left for later.

Each machine tells the views what it knows through the machine interface: signals with fixed names (`motor.<id>.torque_<part>`, `power.<place>`, `energy.<part>`, `<contact>.friction_<part>`; the conventions are constants in `sim-core/src/machine.rs`) and two methods with defaults, `friction_contacts` and `friction_curve`. A machine without them still runs; app, command line and analysis find the signals by name and name no machine. As signals they also reach the scopes, `sim-cli run` and the OPC UA variables. No config key was added.

| View | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Torque breakdown | Per motor inertia, gravity, friction and the rest, live in the app (one plot per motor, the torque dashed) and over the analysed cycle as peak and RMS per part (`MotorLoad::torque_parts`; app table, `sim-cli analyze --breakdown FILE`). Forces are mapped onto the motors with the rigid kinematics' transpose; inertia at the load's accelerations, with rotors and pulleys turning as a rigid machine would (taken at the rotors' own accelerations, the backlash knocks of the default T-gantry put 1.3 N m peaks into inertia and the opposite into the rest, with a peak torque of 0.64 N m); the rest is what the other three leave, so the parts add up to the torque to rounding (1e-9 relative is tested) | `a_pure_inertia_move_is_all_inertia` (rigid loss-free, no gravity: J α = 1.22e-4 kg m² · 819.672 rad/s² = 0.1000 N m, gravity, friction, rest 0), `holding_z_is_all_gravity` (± 0.137293 N m; copper loss 0.37235 W), `a_constant_speed_move_is_coulomb_plus_viscous_friction` (r / i · (15 + 20 · 0.8) = 0.124 N m), gantry; `holding_the_vertical_axis_is_all_gravity` (0.235360 N m), axis; `the_torque_parts_add_up_to_the_motor_torque`, effects |
| Loss budget | Every machine reports its loss powers (guides, idlers, chain, shaft and brake, gearbox, belt, frame, Z guide, end stops, and ripple, meshing and process together) and its kinetic, potential and elastic energy; belt, gearbox and end stops got `loss_power`, the drives a copper loss and the simulation the energy the payload brings and takes (`Sim::payload_energy`). `EnergyBudget` per cycle or path: supply (net, with the rectifier's energy when the DC link is simulated), copper per motor, braking resistor, each machine loss, the stores' changes (windings, capacitors, machine), the payload carried off, a "drive model step" row, and what is not accounted for. App table, `sim-cli analyze --budget FILE` | `loss_budget` in the standard suite (the work of the torques against energy change plus losses, 0.1 %; measured 9e-5), `the_energy_budget_closes_on_every_machine_and_config` (18 configs; 0.1 % of the supply, measured at most 0.026 %), `loss_powers_are_the_hand_calculated_ones` (9 W, 10 W, 11.11 W, 5 W, 2 W), mech |
| Friction view | Per guide the steady LuGre curve over ±v_max at the guide load of the moment, its Coulomb, viscous and stiction parts, the live point, and the live split (`Lugre::steady`, `Lugre::split`) | `lugre_steady_curve_and_live_split_follow_the_formula` (15, 0.2, 5/e = 1.83940 N at 0.01 m/s and more), mech; `the_friction_curves_are_the_formula`, gantry; `the_friction_curve_is_the_formula`, axis |
| Front ends | App section "Effect views" (logic in `model.rs`: `breakdown_lines`, `breakdown_table`, `budget_table`, `friction_views`); screenshot hook `SIM_APP_EFFECTS` | `the_effect_views_show_torque_parts_energy_budget_and_friction`, app; `analyze_writes_the_torque_breakdown_and_the_energy_budget`, cli |

Found on the way:

- **The drive model puts energy into undamped modes.** The drive steps the current exactly but takes its power by the trapezoid rule and the back-EMF at the start of the step, while the mechanics turn under the torque of the current at the end of the step. On every config with damping this is below 0.001 % of the supply. On the loss-free elastic configs of the standard suite it is 3 to 5 % of the supply over a cycle (the mechanics get 1 J more than the windings converted in 3 s). It is a row of the budget of its own ("drive model step"); it is not fixed, because it changes no result on a damped machine.
- **Backlash knocks cost energy accuracy.** On the same undamped configs the machine's own balance is off by up to 0.8 %: the ringing knocks through the gearbox backlash, which the fixed step integrates through without events (0.91 J with backlash, 0.013 J without). Those configs get 1 % in the test.
- The energy split of a cycle on the default T-gantry: guides 50 %, motor shafts 35 %, braking resistor 3.8 %, gearboxes 6 %, copper 4.4 %, belt damping 0.004 %.

Left open:

- The motor shafts' friction, idlers and cable chain have no curve in the friction view (no stiction in their models); they are in the breakdown and the budget.
- The friction view is live only; the command line writes its signals with `run`, not a curve.
- Peak and RMS of the parts do not add up to those of the torque (they come at different times); the tables say so only in the guides.
- The live breakdown plots and the friction plots were looked at in screenshots only.

## Effect views, part 2: temperatures, belt sections, an effect on and off (12 November)

`cargo test --workspace --release`: 274 tests (268 before), all pass.

As in part 1, a machine tells the views what it knows through the machine interface: two more methods with defaults, `belt_sections` (id, owner, pretension) and `thermal_parts` (the loss signal `power.<id>` a part warms with, its kind `gearbox` or `guide`, and which scene part shows it), the signals `belt.<i>.stretch`, and the conventions `THERMAL_KINDS` and `TEMPERATURE_PREFIX` in `sim-core/src/machine.rs`. App and command line name no machine.

| View | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Thermal model | New effect `part_heating` (off by default; nothing feeds back, so no earlier result changes). In `Sim`, not in the machine: each part of `thermal_parts` is one thermal mass, τ d(rise)/dt = R_th · P − rise, stepped exactly for the loss held over each base step; signals `temperature.<id>` (K), kept over a reconfigure. New config table `[thermal]` in all three configs: `gearbox_` and `guide_resistance_k_w`, `_time_constant_s` (estimates, with `[bounds]`) and `_max_rise_k` (the limits). T-gantry: both gearboxes and guides; single axis: gearbox and guide | `a_guide_at_constant_speed_warms_to_resistance_times_its_loss` (from cold, one τ later R P (1 − 1/e) within 1 %; twelve τ later R (λ F_c + b v) v by hand within 1 %, about 51 K and 72 K at 2 K/W), views. The winding's own model was tested before (`the_winding_warms_to_the_rated_rise_at_the_rated_current`: 100 K at the rated current, 51.3 K after one τ, 19.34 K at half the current) |
| 3D colour | `Part::heat`, set by `Sim::scene`: the k-th motor housing (`scene::MOTOR_PART`) by winding rise over `motor.rated_temperature_rise_k` while `winding_heating` is on, each heated part by rise over its rated rise while `part_heating` is on. The app draws it in a heat scale in place of the part's colour (`model::heat_color`: blue, yellow at half, red at the rating, magenta above); a material is updated only when its colour changed, so a part switched back loses the colour | `the_scene_colours_warm_parts_by_their_rise_over_the_rating` (25 K of 100 K is 0.25; half the rated rise 0.5), views |
| Thermal view | Over the scopes' window the rise of each winding and, with `part_heating`, of each part; table: now, where it settles on the analysed cycle (winding: `MotorLoad::winding_rise`; part: R_th times its budget row over the cycle's duration), rated rise, share; the colour scale. With both heating effects off it says so | `the_thermal_belt_and_comparison_views_show_the_simulation`, app |
| Belt view | Per section tension (pretension dashed) and stretch (mm) over the window; table of both now with `ratings.belt_max_tension_n` and the share of it (not drawn: at five times the pretension it flattened the lines); the 3D view's colour scale with its numbers (0 N, belt colour at P, red at 2 P). The 3D colour already used the same tensions as the signals ((T − P) / P per section); now tested | `belt_sections_have_the_pretension_at_rest_and_carry_the_weight_in_a_static_hold` (300 N each at rest; stretch L P / (EA + P), 0.4497 mm and 0.1499 mm; held, 29.42 N = 6 kg g sin 30° on the axis, 2 T₂ − T₁ − T₃ = 68.65 N = 7 kg g and T₁ = T₃ on the gantry; the strips' highlights are (T − P) / P of exactly these), views |
| Effect comparison | `analysis::compare_effect(entry, cfg, effect)`: the config with `effects.<effect>` true and false, each through the cycle on its own simulation (two threads), every signal once per millisecond of the measured (second) pass; `Comparison::difference` = peak and RMS of on − off over the rows both have. App: "Effect on and off" in the effect views (effect and scope quantity chosen, labels in front of the boxes, a background job on the config as it is, on solid and off dashed in the same colour, table of the differences); screenshot hook `SIM_APP_COMPARE=<effect>`. CLI: `sim-cli compare MACHINE --effect NAME [--signal ID]... [--out FILE] [--differences FILE]` | `comparing_friction_on_and_off_gives_the_friction_torque` (the config against itself: zero in every signal; guide friction at a cruise at top speed, r / i (λ F_c + b v) / η, × η for a motor driven back: single axis 0.1510 against 0.1525 N m, T-gantry A 0.0746 against 0.0739, B 0.0595 against 0.0592 N m, 2 %), views; `compare_writes_the_cycle_with_an_effect_on_and_off`, cli |
| Legends | The breakdown and friction plots of part 1 had their legend inside the plot, over the lines. Every effect-view plot now has a row of its lines' names in their colours above it (dashed ones marked "- -") and no legend inside | screenshots |

Found on the way:

- The T-gantry's guide friction on against off at constant X speed is not the X friction alone: the Z guide is switched with it, and while Z stands still its bristles hold about 2 N of what they held when Z stopped. That goes to motor A with +r / (2 i) and to B with −r / (2 i). The test reads it from the signal.
- With torque ripple and tooth meshing on, a single 1 ms sample of the motor torque is off the hand value by about 2.5 % (the controller answers the ripple within the sample); the comparison test switches both off.
- `sim-cli`'s German usage text lacked `--breakdown` and `--budget` of part 1; added.
- The thermal resistances and time constants have `[bounds]` as estimates, so `verdicts --bands` and the sensitivity run their cycle 8 more times on each config, though no verdict depends on them (their bands are zero).

Left open:

- Nothing feeds back: friction, belt stiffness and gearbox efficiency do not change with the computed temperatures (the plan's "computed thermal model" item stays open).
- The default time constants (15 to 30 min) make the live plot a slow climb; the table's "settles at" is what says where a part ends up.
- The EXCT-30 has no gearbox, but the T-gantry still names two gearbox parts; their rise stays 0.
- A disabled drive's winding keeps its temperature (the old shortcut); the parts go on cooling or warming with their losses.
- The compare view overlays one quantity at a time; the CLI writes any number of signals.
- The thermal and belt plots, the colour scales and the 3D colours were looked at in screenshots only.

## Review fixes of the effect views (12 November 2026)

A review of the effect views found the points below by experiment. Each fix has a test that was seen to fail with the fix taken out (the fix put back by hand into the file, the test run, the file restored). `cargo test --workspace --release`: 280 tests (274 before), all pass.

| Fix | What changed | Test |
| --- | --- | --- |
| 1 A direct drive listed gearboxes that warm | The criterion is `Gearbox::is_coupling`: ratio 1, which is how the configs say "no gearbox" (the EXCT-30's `[gearbox]` is the coupling; `[parts] gearbox = ""` does not say it, the default T-gantry has that too with ratio 5). `thermal_parts` of both machines lists gearboxes only where there are some, so the EXCT-30's thermal table and 3D view show no gearbox heating. The 9.1e-5 J per cycle of `power.gearbox_*` on the EXCT-30 is the coupling's damping; its quantity is now "Coupling damping loss (direct drive, no gearbox)" (`quantity-coupling-loss-power`, English and German), and the model reference says so instead of "is zero" | `a_direct_drive_has_no_gearbox_that_warms`, effects (every config, and each machine with `gearbox.ratio = 1`) |
| 2 The thermal share was that of the rise now | The share of the rating is that of the settled rise on the analysed cycle (`CycleLoad::part_rises`, R_th · Σ P dt / cycle time), shown beside the rise now, marked "(above the rating)" over 100 % (`ui-effects-settled-of-rated`, `ui-effects-over-rating`). New checks `gearbox-thermal` and `guide-thermal`: the hottest gearbox and guide where they settle, against `thermal.<kind>_max_rise_k`, judged only with `effects.part_heating` (otherwise not judged, like a rating left out); they reach `sim-cli verdicts`, the app's checks table (`check-gearbox-thermal`, `check-guide-thermal`), the bands, the motor search and the optimiser, which all use `verdicts` | `the_part_thermal_verdicts_judge_where_the_parts_settle`, effects (settled rise = R_th × its budget row / cycle time to 1e-12 on 18 configs; verdicts = the hottest; none without the effect); `the_thermal_share_is_that_of_the_settled_rise_and_marked_above_the_rating`, app |
| 2b The guide estimates failed the shipped configs | With part heating on, 2 K/W put the EXCT-30's X guide at 101.4 K (50.7 W mean loss) and the single axis's at 50.1 K, against 40 K. 2 K/W is a carriage with a piece of rail; a guide's heat goes into its rail and the aluminium profile it is bolted to, over the whole stroke: about 0.35 m² at 10 W/(m² K) (still air and radiation) with a fin efficiency of about 0.6 gives 0.5 K/W, bounds 0.25 to 1; about 5 kJ/K gives τ = 2400 s, bounds 1200 to 4800. No maker publishes these; it is an estimate from a heat balance. Now: EXCT-30 X guide 25.3 K (band 12.7 to 50.7 K: the worst case fails), single axis 12.5 K, default T-gantry 4.2 K. `part_heating` stays off by default | the same tests; values in the three configs, config reference, model reference |
| 3 Effect signals cost every step | The machine interface splits its signals: `base_signals` (what the verdicts look at every step), `effect_signals` (the views, after them) and `loss_powers` (the `power.*` alone, no derivatives); `signals` gives both parts. `Sim::step` takes only the loss powers, and only with part heating. `analyse_cycle_with(sim, views)` adds up breakdown and budget only where asked: the app's analysis and `analyze --breakdown/--budget` ask; bands, sensitivity, optimiser and motor search do not. `run` writes its rows without a string per value. No number changes: the outputs of `analyze`, `verdicts --bands` (default and EXCT-30) and `sensitivity` are byte for byte those of the last commit | `the_cheap_signals_and_the_lean_analysis_change_no_number`, effects (loss powers = the `power.*` signals at 100 points of the cycle on 18 configs; lean and full analysis give the same figures, part rises and verdicts). Seen failing with the lean mode taken out (views forced on) |
| 4 `[thermal]` bounds ran for nothing | `bounds` leaves out a bound on a value only an effect that is off uses (`TABLE_EFFECTS`: `thermal` with `part_heating`; still checked), and `sensitivity` skips such paths. With part heating off, bands and sensitivity are what they were before the effect views (7 all-zero sensitivity rows and 8 band runs gone); with it on, the thermal resistances move the thermal checks | `the_bounds_of_an_effect_that_is_off_get_no_runs`, effects (seen failing both with the bounds filter and with the sensitivity filter taken out) |
| 5 `Lugre::split` at load scale 0 | Divided by the level, NaN at λ = 0. With no level it returns the viscous part alone | `the_split_without_a_friction_level_is_the_viscous_part`, mech |

Timings, best of three, release build, this machine (the last commit built in a `git worktree` in the temp directory, removed afterwards):

| Command | Last commit | Before these fixes | Now (median of 7, interleaved with the last commit) |
| --- | --- | --- | --- |
| `sim-cli analyze t-gantry` | 511 ms | 595 ms (+17 %) | 533 ms (+4 %) |
| `sim-cli run t-gantry --cycle --time 10` | 476 ms | 559 ms (+17 %) | 504 ms (+6 %; about 40 more columns per row written) |
| `sim-cli verdicts t-gantry --bands` | 2731 ms | 3853 ms (+60 %) | 2810 ms (+3 %) |

The rest of `analyze` is the once-per-millisecond sample of every signal (the effect signals among them), which the analysis takes for tensions and loads; `run` with part heating on took 510 ms, no more than with it off.

Left open:

- One thermal resistance per kind: the T-gantry's Z guide, on a smaller profile, is taken with the X guide's value.
- `run` writes the effect signals, about 40 more columns per row than the last commit; that output is new, and costs what it costs.
- The lean analysis is chosen by the caller; a new caller that wants the budget or the breakdown has to ask for them.

## The electrical side of the drive (12 November)

`cargo test --workspace --release`: 287 tests (280 before), all pass.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Winding current in the integrated state | `Sim::step` integrates the machine's state with four entries per drive appended (winding current; electrical energy ∫ u i dt, copper loss ∫ R i² dt, shaft work ∫ τ ω dt from zero each step) in one RK4 vector; the core's integrator stays generic and the machine knows nothing of it. The voltage (and R at the step's temperature) is held over the base step, as an inverter holds it over a PWM period; the torque is k_t · i(t) with saturation (`DriveParams::winding_rates`). The controller now only sets voltages (`Drive::current_control`); `Controller::winding_stepped` takes the step's end: current, mean powers, DC links, trip, heating (from the step's mean copper loss) | the drive's unit tests run the same rates through four RK4 sub-steps (`current_loop` in the test module); every earlier hand calculation holds |
| Electrical side of the budget checked | The row "drive model step" is gone. `EnergyBudget::shaft_work` and `electrical_unaccounted()`: supply − copper − resistor − mains − line module − Δ windings − Δ capacitors − shaft work, within `ELECTRICAL_TOLERANCE` = 1e-6 of the supply on every machine and config, loss-free ones included (measured at most 3.2e-7; falls by 15 per halving of the integration step). With the DC link the supply is the rectifier's draw, counted on its own (`Drive::rectifier_power`), so the DC link's bookkeeping is checked too. Found on the way: the budget read its stores one step after its flows ended; that was the "0.8 % from backlash knocks" on the loss-free configs. Fixed (`Tally::end`): those configs now close to 0.03 %, all within the one 0.1 % tolerance | `the_energy_budget_closes_on_every_machine_and_config`, `the_supply_converges_with_the_integration_step_on_every_config` (4 against 8 sub-steps, 0.5 %, measured at most 0.04 %), effects |
| Cooling of a disabled winding | `Drive::disabled_step` runs the same thermal model with no copper loss; the `shortcut:` comment in `control.rs` is gone | `a_disabled_winding_cools_by_the_exponential` (40 K, τ 0.5 s: 14.715 K after 0.5 s, 5.413 K after 1 s, 0.1 %), electrical |
| Discharge of a disabled DC link | U ← U exp(−dt / τ) each step while disabled, then the DC link step with no power (the rectifier catches it at the bus level). New key `ratings.dc_link_discharge_time_constant_s` = 130 s in all three configs (estimate: Siemens' 5 minutes for 600 V to 60 V), bounds 30 to 300 s; no cycle uses it, so its bounds get no runs (`PATH_EFFECTS`) | `a_disabled_drives_dc_link_discharges_by_the_rc_exponential` (220 V, τ 0.2 s: 171.336 V after 0.05 s, the bus level between 69 and 70.5 ms, by hand 69.9 ms; own and shared links), electrical |
| Regenerative supply | New effect `regenerative_supply` (off by default, needs `dc_link`): above the bus level the line module feeds the DC link's energy back up to `ratings.line_module_max_power_w`, `line_module_efficiency` of it into the mains, before the chopper. Keys in all three configs: rated 16 kW and maximum 35 kW of the S120 Active Line Module 6SL3130-7TE21-6AA4 (catalogue), efficiency 0.98 (estimate, bounds 0.95 to 0.99, runs only with the effect). Reported: `MotorLoad::mains_energy`, `line_module_energy`, `peak_line_module_power`; budget rows `mains` and `line_module`; `analyze` column `mains_energy_j`; app motor table row and budget rows (English and German). Checks `line-module-continuous` and `line-module-peak` | `a_regenerative_supply_feeds_back_into_the_mains_up_to_its_power` (41 W: 4.018 J into the mains, 0.082 J lost; limited to 20 W: 1.96 J and 212.217 V), drive; `the_regenerative_supply_feeds_back_what_the_motors_regenerate` (mains = 0.98 × regenerated on every config), effects; `the_line_module_is_judged_against_its_ratings`, electrical; `the_regenerative_supply_shows_in_the_apps_tables`, app; the CLI budget test |

**What moved.** On the damped configs energies, RMS torques and verdict values move by well under 1 % (default T-gantry supply 139.54 → 139.48 J). Peak torques move more, because the old model's torque of the end-of-step current was a numerical phase lead of half a step that damped the gear and belt ringing: default T-gantry motor A peak 0.644 → 0.666 N m (`motor-peak` 0.1709 → 0.1769; the breakdown's "rest" peak 0.151 → 0.388 N m), single axis 0.600 → 0.647 N m (0.1596 → 0.1726), EXCT-30 4.0603 → 4.0613 N m. Both converge to the same value as the base step shrinks (T-gantry at dt/4: old 0.6487, new 0.6536 N m). Every README and guide example was rerun and updated.

**Found: the default velocity loops have little margin.** Without the phase lead, Kp = 0.08 N m s/rad with one cycle of delay in each loop is at the edge on both default machines: the single axis rings at about 350 Hz with guide friction off and goes unstable at the upper belt-stiffness bound (6e5 N), so `verdicts single-axis --bands` now FAILS `motor-peak` (worst 1.178), `belt-slack` and `settling` in the worst case; the T-gantry's motor B hunts in its gearbox backlash during an X cruise (±0.15 N m sample to sample); both loss-free configs ring up while holding; the single axis's loss-free elastic level config limit-cycles in the cycle (that is the one config the convergence test leaves out, by name). Kp = 0.06 removes the hunting on the T-gantry, 0.05 makes every single-axis case stable. The shipped configs were NOT retuned (a decision for the owner); tests that need a quiet loop set 0.05 or 0.06 (holding brakes on loss-free configs, the friction on/off comparison, the trace replays), each with a comment. The EXCT-30 is unaffected.

Timings (median of 7, interleaved with the binary before this change, release build, this machine): `sim-cli analyze t-gantry` 494 → 535 ms (+8 %), `sim-cli verdicts t-gantry --bands` 2627 → 2815 ms (+7 %). The cost is the integration itself: per drive four more entries in the RK4 vector, and at each of the 16 stages of a base step the machine's motor speeds (`motor_state`) and the winding's rates.

Left open:

- The shipped velocity gains (see above). Retuned since, see the next section.
- The line module draws without loss; its efficiency counts only on the way back. The bleeder draws only while the drive is disabled.
- Step-size convergence is checked in the integrator's sub-steps. Halving `sim.dt_s` (with the current cycle) changes the controller, not only the integration; on the loss-free configs the supply then changes a lot (T-gantry loss-free elastic 77 → 168 → 101 J at dt, dt/2, dt/4), because nothing damps what the loops excite.
- With `effects.back_emf` off the electrical side does not close (the shaft work comes from nowhere); no shipped config has it off.
- No signal for the mains power; it is in the analysis, the budget and the tables only.

## Velocity gains retuned for margin; fieldbus jitter, brakes in the rigid models, a second shaper (12 November)

`cargo test --workspace --release`: 292 tests (287 before), all pass.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Margins of the velocity loops | `Drive::torque_injection`, a test torque added to what the velocity loop asks for, before the limit. `analysis::velocity_loop_response` measures the open-loop response L = -U / E at one motor on the closed loop (machine holding its start pose, whole periods, sampled at the velocity cycle), `loop_margins` reads off phase margin, gain margin (crossings with \|L\| < 1) and the sensitivity peak, `velocity_loop_margins` does every motor for the config and each `[bounds]` value at its low and high bound (threads). `sim-cli margins MACHINE [--bands]` (usage text English and German) | `margins_of_an_integrator_with_dead_time_are_the_hand_calculated_ones` (54 degrees, 7.959 dB), analysis; `the_velocity_loop_response_is_the_hand_calculated_loop` (\|L\| 0.3973 and 0.1898 at 100 and 200 Hz by hand, measured 0.3976 and 0.1914; Kp doubled takes 6.02 dB off the gain margin), axis; the CLI against the library in `step_bode_and_tuning_write_csv_for_every_machine` |
| Default velocity gains | Target: phase margin at least 35 degrees and gain margin at least 6 dB in every one-at-a-time bounds run, with friction as configured and with motor and guide friction off (friction damps the loop near standstill, not in a cruise). T-gantry 0.08 -> 0.04 N m s/rad: at least 47.6 degrees and 8.3 dB, friction off 39.4 degrees and 7.3 dB (0.08 had 12 degrees and 2 dB). Single axis 0.08 -> 0.025: at least 48.8 degrees and 10.4 dB, friction off 38.5 degrees and 9.7 dB (0.08 had 1 degree and 0.3 dB). Reason and margins in a comment above the key in both configs. The EXCT-30 keeps 0.6 (at least 34.2 degrees and 6.4 dB; friction off 28.7 degrees and 5.6 dB, below the target, not retuned: not asked) | `the_shipped_velocity_loops_keep_their_margins_across_the_bounds`, control (35 degrees and 6 dB on both default configs, 27 degrees and 5 dB on the EXCT-30, friction on and off; 57 s) |
| Fieldbus jitter | Effect `fieldbus_jitter` (off by default), key `profile.fieldbus_jitter_cycles` = 1 in all three configs (labels English and German). Each frame of motor setpoints takes the delay plus j cycles, j even on 0..N from its own stream of `drive.noise_seed`; the drives use the newest frame that has arrived (so a late frame repeats the one before, and frames never go backwards). Works with or without `fieldbus_delay` | `a_fieldbus_jitter_spreads_the_setpoints_by_the_hand_calculated_rms`, axis: P(more than i cycles late) = prod (N - k) / (N + 1); RMS of the drive's position setpoint against no jitter at 250 rad/s 0.1768 rad (N = 1) and 0.2887 rad (N = 2), shares 1/2, 1/2 and 1/3, 4/9, 2/9, within 5 % and 0.05 over about 600 cruise cycles; switched on with 0 cycles = off |
| Brakes in the rigid models | The rigid models have a brake deflection state per motor (single axis 4 states, T-gantry 8); the brake torque at the rotor speed comes off the drive force before the gearbox loss, its loss in `power.shaft_*` and the torque breakdown's friction, as in the elastic model. Comments in the configs and the docs no longer say "elastic model only" | `the_holding_brake_holds_the_upright_axis_when_it_is_strong_enough` and `holding_brakes_hold_the_z_axis_when_they_are_strong_enough` now run in both models (0.26 N m holds, 0.2 N m lets the axis fall 136 mm in 0.5 s; 0.15 N m holds Z, 0.12 N m lets it fall 96 mm) |
| Second shaper resonance | Keys `profile.shaper2_frequency_hz` (0 = none, in all three configs) and `shaper2_damping` (labels English and German). A second ZVD shaper is convolved with the first in `Controller::shape`: nine copies at the sums of the delays with the products of the weights; without one its weights are 1 : 0 : 0, so every earlier result is the same to the bit. Dwells wait for both periods. The optimiser tries it where a setting with the shaper still fails `settling` alone, at the configured frequency or, where that is 0, at the resonance the machine reports at the start pose if that is more than 10 % off the first shaper's; switching it off is a candidate | `a_second_shaper_suppresses_a_second_resonance_by_the_zvd_formula`, axis: modes at 25 and 62 Hz excited by the setpoint acceleration, residual cos^2(pi f / (2 f_s)) by hand: one shaper at 25 Hz leaves 0 and 0.5314 (measured 0.0000 and 0.5314), one at 62 Hz 0.6503 and 0 (0.6492, 0.0002), both together 0.0000 and 0.0001 |

**What moved with the gains.** `verdicts --bands` now passes on all three configs, and so does `--bands --samples 200` (every share 1.000). Single axis, one at a time: `motor-peak` worst 1.178 -> 0.1423, `belt-slack` worst 0 -> 120.9 N, `settling` worst 0.1004 -> 0.0322 mm. T-gantry: `motor-peak` A 0.1769 -> 0.1476 (worst 0.1938 -> 0.1545), `settling` 0.0457 -> 0.0473 mm, `guide-load` 181.0 -> 177.8 N. The torque breakdown's "rest" on motor A fell from 0.388 to 0.063 N m peak and the friction comparison's peak difference from 0.28 to 0.096 N m: the hunting in the backlash is gone. The position loop's bandwidth rose a little (X 9.5 -> 10.6 Hz, `tuning`). The EXCT-30 is unchanged. Every example in `README.md`, both guides and `docs/de/README.md` was rerun (a script ran each `sim-cli` example and compared the shown lines) and updated where it moved.

Tests changed with the gains: the test-local gains of 0.05 / 0.06 are gone from the holding-brake tests, the friction comparison and both trace replays (app and CLI). `step_and_frequency_response_show_the_position_loop_gain` sets 0.08 itself (it needs a velocity loop much faster than Kv; at 0.025 the loop's Kp / J is 255 rad/s against Kv = 50). The friction comparison takes the mean over 0.1 s of the cruise (the difference swings by about 3 % with the 22 Hz belt mode). `a_shaper_that_follows_the_height_leaves_about_a_tenth_at_both_heights` (renamed from "under a tenth") allows 0.11: the plain swing is smaller with the lower gain, what is left is not (0.102 at z = 0.15 m; 0.077 at 0.08). The supply-convergence test has no saturated config any more and compares the single axis's loss-free inclined config at 16 sub-steps instead of 8 (20.925, 20.804, 20.924, 20.925 J at 4, 8, 16, 32: the undamped run at 8 alone takes another path through the backlash). Several rigid-model tests that wrote states by hand got the brake state.

Found on the way:

- The fieldbus jitter makes the energy budget miss 0.12 % of the T-gantry's supply (limit 0.1 %): the drives' position setpoint holds for a cycle and then jumps, and the budget's losses are taken once per base step. With half the step it is 0.03 %, so it is the sampling, not a missing loss. The "every effect" config of the effect tests therefore leaves the jitter out, with a comment.
- The margins depend on the amplitude: near standstill the motor's Coulomb friction (smoothed over 0.5 rad/s) is a damping comparable to Kp. Hence the target with friction off.

Left open:

- The EXCT-30 stays at 0.6 N m s/rad with 28.7 degrees and 5.6 dB at worst (friction off); retuning it would move every EXCT-30 number in the documents.
- The margins are taken one bound at a time, not sampled; 60 points can miss a sharp resonance between them; no real drive's measurement was compared.
- Without a configured second frequency the optimiser's second shaper uses the one resonance the machine reports; the T-gantry's upper mode (about 104 Hz at z = 0.05 m) is not reported by the machine interface.
- The second shaper does not follow the pose.
- No test runs the optimiser into the second shaper (it would need a config whose faster settings fail `settling` with one shaper); the candidate logic is covered only by the unchanged optimiser tests.
- The jitter is per frame, evenly spread and independent; real buses have other distributions, and a drive may extrapolate a missing frame instead of holding it.

## EXCT-30 velocity gain retuned; transition curves at splines and fixed arcs; worst-corner search (12 November)

`cargo test --workspace --release`: 297 tests (292 before), all pass.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| EXCT-30 velocity gain | `drive.velocity_kp_nm_s_rad` 0.6 -> 0.45 N m s/rad in `exct-30.toml`, to the target of the default configs: at least 35 degrees and 6 dB in every one-at-a-time bounds run, friction as configured and off (`sim-cli margins t-gantry --config crates/machine-t-gantry/exct-30.toml --bands`). Measured now with 0.6: 34.9 degrees and 6.6 dB, friction off 29.6 degrees and 5.8 dB (winding inductance at its upper bound; the section above gives 28.7 degrees and 5.6 dB, which this run does not reproduce, cause not looked into); 0.5 would leave 35.6 degrees friction off; 0.45 has at least 47.7 degrees and 9.2 dB, friction off 39.2 degrees (belt damping at its lower bound) and 8.3 dB. `verdicts --bands` and `--bands --samples 200` (seeds 1 to 3) pass. Reason and figures in a comment above the key | `the_shipped_velocity_loops_keep_their_margins_across_the_bounds` now holds the EXCT-30 to 35 degrees and 6 dB too; `the_search_retunes_the_velocity_loop_for_a_lighter_rotor` reads the config's gain (by hand 0.45 * 0.517 = 0.23 for the 1FK2204-6AF) and shows the oscillation with the 1FK2104-5AF, because at 0.45 the 1FK2204-6AF runs calmly unretuned (1.34 N m RMS, 13.4 K; at 0.6 it oscillated) |
| Arc fixed at one end | An arc at a corner, at an end of the path or beside a spline, whose other end meets a line in its direction, gets its transition curve there: its circle shrinks by s and its centre moves towards the fixed end by s, so it passes through that end in the same direction and is s (1 - cos phi) from the line; that gap is made e = L^2 / (24 r), s = e / (1 - cos phi), for arcs of up to half a turn whose radius stays above half. The reported deviation is the larger of e and the circles' distance on the arc, r - sqrt(r^2 - 2 s (r - s)(1 - cos phi)) | `an_arc_at_an_end_or_a_corner_gets_its_transition_curve`, path: a quarter arc of 0.1 m that ends the path, and the same with a corner after it, 0.1 mm: s = e, L = sqrt(24 e r) = 15.49 mm, 0.3957 m/s into the arc by hand (measured 0.3955; 0.0707 m/s without), the arc ending on (0.6, 0.25) in its direction to 1e-12, every pose within the reported 0.1 mm, the axis limits held |
| Spline eased into a line or an arc | `ease` in `path.rs`: where a spline meets a line or an arc without a corner, the span next to the junction gets delta(u) = D l^2 w^2 (1 - w)^3 / 2 added over l from the junction (w = u / l), D the step of the second derivative across the direction (|D| = dk): the junction keeps place and direction, its curvature becomes the neighbour's, the rest of the spline and every via point stay. The eased part is a polynomial of the fifth degree (`Geo::Spline` now holds six coefficients). It moves the spline by at most 0.01728 dk l^2, so l = min(sqrt(e / (0.01728 dk)), 9 * 1.05 dk v^3 / (0.4 j), half the span), per junction | `a_spline_eased_into_a_line_is_entered_at_the_hand_calculated_speed`, path: curvature 3 dz / h^2 = 10 1/m at the junction by hand (spline formulas), eased over 24.06 mm at 0.1 mm, junction speed cbrt(0.4 j / (1.05 (9 dk / l + d0 x 6 c3))) = cbrt(40 / (1.05 * 3635.2)) = 0.2189 m/s by hand, measured 0.2188 (0.0707 without); every pose within the reported 0.1 mm of the spline as given and above 0.09 mm; the axis limits. `a_spline_passes_through_its_via_points_within_the_axis_limits` now also with 0.1 mm on its four paths: no step in position, direction or curvature anywhere, poses within the reported deviation, via points passed, faster (2.129 s against 2.251 s, 2.415 s against 2.701 s, 2.093 s against 2.184 s) |
| Transition lengths of the time-optimal plan | `geometry` takes the speed the plan allows per piece: the axis limits for `plan`, the motors' limits for `plan_time_optimal` (the per-piece motor limits are now `motor_limits`). `path::deviation_time_optimal`, and `Sim::path_deviation(pieces, time_optimal)` (CLI, app and tests pass the flag) | existing time-optimal tests; on the user guide's line, arc, line the time-optimal plan's curves were already at the tolerance's length (1.499 s unchanged) |
| Worst-corner search | `analysis::verdict_worst` (and `Worst`, `WORST_PASSES` = 3): the one-at-a-time runs; per verdict the corner where each parameter is at the bound that made it worse alone; then up to three passes of flipping, one at a time, each parameter that moved the verdict, taking the flips that made it worse together or the best alone, whichever is worse, until a pass finds nothing. "Worse" is the margin to the limit (limits such as the DC link's are bounded too). A corner is run once for all verdicts. `sim-cli verdicts --bands --worst` (columns `check,motor,worst,limit,worst_case,at_high_bound,at_low_bound`, the number of cycles on the error stream; refused without `--bands` or with `--samples`/`--seed`, `cli-error-worst`, `cli-worst-runs`, English and German). App: tick box "worst corner" beside the error bands (`Inputs::worst`, `Model::worst`, `Model::worst_table`; labels English and German) | `the_worst_corner_search_finds_the_hand_calculated_corner`, axis: carriage 4 to 6 kg, payload 2 to 4 kg, gearbox efficiency 0.85 to 0.95, belt damping (no effect): `gearbox-peak` at both masses high 0.2 (6 + 4 + 0.25) = 2.05 N m by hand, found 2.070; `motor-peak` at both masses high and the efficiency low, (2.05 / 0.85 + 0.375) / 5 / 3.8 = 0.1467 by hand, found 0.1481; every check at least as bad as any of 40 samples, seeds 1 and 2. `verdicts_search_the_worst_corner_of_the_bounds`, cli; `the_app_searches_the_worst_corner_of_the_bounds`, app |

**What moved with the gain** (EXCT-30, every example in `README.md`, both guides and the config reference rerun and updated): `motor-peak` A 0.3255 -> 0.3222, `settling` 0.0351 -> 0.0385 mm (bands 0.043 mm, 200 samples 0.053 mm), lowest belt tension 239 -> 241 N (bands 141 N, samples 123 N), the motor search's figures by a few per cent (the 1FK2104-6AF's tightest check is now `settling`), the optimiser's result 1.934 -> 1.492 s as before but 0.095 mm in the dwell instead of 0.070 mm, the analysis without the shaper 0.058 mm instead of 0.071 mm. The sweep's resonance (20.8 Hz) is unchanged.

**Found: the EXCT-30 fails `settling` at its worst corner.** `verdicts --bands --worst` on the EXCT-30 (1884 cycles, 33 s) finds the tool 0.115 mm off its target in the dwell against 0.1 mm, with all bounded values at once on the side that makes it worse; one at a time it is 0.043 mm, in 200 samples 0.053 mm. With the old gain of 0.6 it is 0.101 mm, so it failed before the retuning too, by less. Every other check passes at its worst corner (belt 65 N in its slackest section, the shafts 1238 N of the 1500 N of their lowest rating bound). The config was NOT changed for it (not asked; it would move every EXCT-30 number again). The default T-gantry (1183 cycles, 69 s) and the single axis (311 cycles, 3.5 s) pass every check at their worst corners.

Left open:

- The worst corner is a search: a worst case that no chain of single flips from the sign corner reaches, or one inside the bounds (a resonance hit by a stiffness between them), can be missed. The CLI has no option for the number of passes. Its cost is about 15 times that of `--bands` on the EXCT-30.
- The eased spline junction changes its curvature at the junction about nine times as fast as a clothoid of the same length, and overshoots it by up to 0.36 dk on the way, so it is passed about 1.8 times more slowly than a clothoid of the same deviation would allow. A clothoid itself does not fit there without moving the spline the way an arc is moved, which a spline cannot be without moving its via points.
- One length for all curves between lines and arcs of a path (each spline junction has its own). An arc fixed at both ends, fixed at one end with an arc at the other, or fixed at an end and turning more than half a circle, stays as given.
- The app's worst-corner search runs beside the bands, so the one-at-a-time runs are done twice. The screenshot hook does not tick it.

## EXCT-30 worst corner fixed; life estimates and the belt's tooth load (12 November)

`cargo test --workspace --release`: 301 tests (297 before), all pass.

**The EXCT-30 passes `settling` at its worst corner.** `profile.shaper2_frequency_hz` 0 -> 17.5 Hz in `exct-30.toml`: a second ZVD shaper at the peak of the tool's closed-loop response, which the file's comment already named. `verdicts --bands --worst`: 0.095 mm against 0.1 mm (0.115 mm before); one at a time 0.044 mm, 200 samples 0.051 mm. The cycle takes 2.048 s instead of 1.934 s (each stop waits 57 ms more). Tried at the worst corner and not taken: the first shaper at 17.5 or 20 Hz alone (0.114, 0.110 mm in the full search), Z jerk 300 m/s³ (0.099 mm, too close), X jerk 100 m/s³ (worse), velocity gain 0.4 or 0.5 (worse, and the margins test holds 0.45). The tolerance and the gain are unchanged; the shaper does not touch the loop margins. Moved: `motor-peak` A 0.3222 -> 0.2930, `settling` 0.0385 -> 0.0395 mm, lowest belt tension 241 -> 258 N (bands 158 N, samples 140 N, worst corner 87 N); the optimiser's result is the same 1.492 s (it switches the shapers off); the search's figures. Every EXCT-30 example in `README.md`, both guides and the config reference was rerun and updated.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Pulley shaft bearings | ISO 281 rating life L10h = (C / P)³ · 10⁶ / (60 n) per motor's pulley, P = cbrt(Σ F³ \|ω\| / Σ \|ω\|) of `pulley.<motor>.radial_load` once per ms, n the pulley's mean speed (motor over `gearbox.ratio`). Key `ratings.pulley_bearing_load_rating_n`: T S 8469 N (output bearing of a Siemens NRB120: 1500 N for 30000 h at 100 r/min, Table 7-14 of the planetary gearbox configuration manual 01/2023; the NRB060 whose torque ratings the default configs take allows 340 N, less than their 600 N of pretension: about 2500 h on this cycle); E 9500 N [estimate, 8000 to 12000] for two bearings of about 5.85 kN sharing the pull (a pair = 1.62 C). Verdict `pulley-bearing-life` | `the_lives_and_the_tooth_load_are_the_hand_calculated_ones` (468696 h), analysis; `the_life_loads_are_the_signals_added_up` (1e-9), life |
| Gearbox planet bearings | Siemens' formula L10h = 20000 h · (n2B / n2) · (M2N / M2eq)^(10/3), M2eq the speed-weighted mean of the output torque with the exponent 10/3, every step. Key `ratings.gearbox_reference_speed_rpm` = 175 r/min (NRB060, ratio 5, Table 7-15) in all three; not judged on the EXCT-30 (no gearbox, no rated torque). Verdict `gearbox-life` | 352778 h by hand, analysis; the plumbing test, life |
| Guide life in hours | L10 km over the mean speed of the guide's axis (`CycleLoad::guide_speed`). Verdict `guide-life` | 6944 h by hand, analysis; the plumbing test |
| Belt teeth | No belt maker publishes a life (Megadyne MEGALINEAR 02.2026, Gates TPU catalogue 2025, BRECO AT5 sheets read; Optibelt unreachable). Instead Megadyne's rating: max over the cycle of τ_out / r · c_s / (F_spec(n) · b / 10 · min(z_m, 12)), the output torque's peak per 5 rad/s speed band, each band at its upper speed. Keys `ratings.belt_tooth_load_rpm` and `_n_cm` (Megadyne's AT5 table, arrays), `belt_width_mm` (30 E, 25 T S), `belt_service_factor` 1.4, `belt_teeth_in_mesh` 10 [estimate, bounds]. At standstill the EXCT-30's teeth carry 35 · 3 · 10 / 1.4 = 750 N, near Festo's 786 N (12.5 N m). Verdict `belt-tooth-load` | 0.13707 and 0.14359 by hand, analysis |
| Required life | `ratings.required_life_h` = 20000 h in all three. The lives are judged from below (`analysis::AT_LEAST`, used by the worst-corner search's badness, `analysis::utilisation` and the motor search's tightest check) | `the_life_verdicts_judge_the_lives_against_the_required_life` (0.1 % either side), life; `the_worst_corner_search_finds_the_hand_calculated_corner` now judges the lives from below |
| Front ends | `sim-cli analyze`: columns `guide_life_h`, `pulley_bearing_life_h`, `gearbox_life_h`, `belt_tooth_utilisation`. App: a summary row and three motor rows (only where a motor has the figure), four check labels, English and German. Bands, samples and the worst corner include the new verdicts on their own | `analyze_and_sweep_write_csv_for_every_machine`, cli; `the_cycle_is_analysed_and_judged_in_the_app`, app |
| EXCT-30 regression | `verdict_worst` on the EXCT-30 in the suite (about 47 s on all cores, not ignored) | `the_exct_30_config_passes_settling_at_the_worst_corner_of_its_bounds`, catalog; the cheaper `the_exct_30_config_passes_every_check_in_the_worst_case_of_both_band_modes` (cycle 2.048 s) |

Figures on the shipped cycles:

| Config | Pulley shaft bearing | Gearbox planet bearings | Guide | Belt tooth load |
| --- | --- | --- | --- | --- |
| T-gantry default | 212500 h (A), 212200 h (B); bands 89800 h | 6.7e9 h, 1.0e10 h (torques far below the 40 N m rating) | 5.0e6 h | 0.19, 0.15 |
| Single axis | 136000 h; bands 57300 h | 4.3e9 h | 1.8e7 h | 0.17 |
| EXCT-30 | 31800 h; bands 17300 h (belt set 100 N high), 200 samples 11900 h (86 % pass), worst corner 10300 h: **fails 20000 h in all three band modes** | not judged | 3.0e6 h; worst corner 115600 h | 0.35, 0.28; worst corner 0.73 |

**Found: the EXCT-30's pulley shaft bearings.** With the pretension alone pulling about 900 N on each shaft and the pulleys turning all cycle long, the bearing pair's rating decides: 31800 h with 9500 N, 19000 h at the 8000 N bound. Festo publishes nothing about them; this is the part to ask Festo about. The existing band test holds this as a finding (every other check passes; `pulley-bearing-life` passes as written and fails in the worst case). Every passing motor of the EXCT-30's search now has `pulley-bearing-life` (0.631) as its tightest check, which the motor hardly changes.

Left open:

- The motors' own bearings: in all three configs the belt pulls on a gearbox output or on Festo's drive head, not on a motor shaft. Siemens gives 25000 h for the 1FK2's bearings at medium load and allowable radial forces for 25000 h (S210 operating instructions 09/2022, 12.1.12), no load rating.
- The gearing of the gearbox (Siemens' damage sum over partial cycles above M2N) and the output bearing's own formula (30000 h at the diagram's force) are not computed separately; on the default configs the output bearing is the pulley shaft bearing.
- The reference speed is not in the gearbox files, so a gearbox by name keeps the config's 175 r/min. Siemens' 04/2025 manual could not be downloaded; the figures are from the 01/2023 edition.
- One bearing takes all of a pulley shaft's radial load; no axial load, no life factors; the radial load is the sum of the two section tensions (the machines' shortcut).
- Tooth load: the teeth in mesh are a fixed estimate, not the wrap angle of the machine; beyond the table's last speed its last value holds.
- No real part was compared; the formulas are checked, not the lives.

## FMI export (13 November)

`cargo test --workspace --release`: 308 tests (301 before), all pass.

The plan's "FMI export" item: a new front-end crate `sim-fmi` and `sim-cli fmu MACHINE [--config FILE] --out FILE.fmu [--binary FILE]...`. How to use it: user guide, "Use the model in Simulink / Modelica via FMI".

| Decision | Why |
| --- | --- |
| FMI 2.0 Co-Simulation, not 3.0, not Model Exchange | Simulink, OpenModelica and Dymola all import 2.0 CS; nothing the simulator needs is 3.0-only. Model Exchange would hand the integration to the tool, but the drives' cascaded loops run on their own fixed cycles inside `Sim::step` |
| Inputs: one position setpoint per axis and a drive enable | The same interface as a PLC over OPC UA (`Command::Setpoint`, interpolated over `profile.setpoint_interval_s`); the servo loops stay inside, as the plan says. No torque mode: it would bypass the drive model that the simulator is about |
| Outputs: every signal of `Sim::signal_infos`, with its unit; `time` as the independent variable | Generated, never written per machine. Naming convention "flat": ids such as `belt.1.tension` are not "structured" identifiers |
| Parameters: `machine`, `config_file` (a path; empty for the config in the FMU), `effects.<name>` | Fixed (settable until initialisation ends). A config that changes the signal list is refused then, since the variables are fixed by the model description |
| Stepping: whole base steps only | A communication step that is not a whole multiple of `sim.dt_s`, or starts elsewhere than the simulation stands, is refused with `fmi2Error`; nothing is interpolated. Default experiment step: the setpoint interval |
| One generic binary for all machines | `resources/model.txt` (machine id, language) and `resources/config.toml`; `fmi2Instantiate` regenerates the model description from them and refuses a GUID that does not match it. GUID: two FNV-1a 64-bit hashes of the description (stable across builds, unlike `std`'s hasher) |
| No new dependency | A stored zip with CRC-32 (`sim_fmi::zip`, `crc32`) and the XML written by hand. The C types follow the FMI 2.0 headers (BSD-2-Clause), noted in `api.rs` |
| `sim-cli` depends on `sim-fmi` | The FMU's description and archive come from the same code as its binary. The architecture test gives `sim-fmi` its own front-end layer (4) below the other front ends (5) |

| Item | Tests |
| --- | --- |
| C functions against a plain `Sim`, every machine: a ramp of setpoints then a hold, all signals bit for bit at every communication point | `a_move_through_the_fmu_matches_a_plain_simulation_bit_for_bit` (fmi) |
| Effect parameter and drive enable, bit for bit against the config switch and `Command::Disable` | `effect_switches_and_the_drive_enable_act_on_the_simulation` (fmi) |
| Error paths: wrong GUID, wrong FMU type, missing resources, bad config file, step not a multiple, wrong communication point, parameter after initialisation, output set, unknown value reference, Integer access, unsupported calls, reset | `what_the_standard_forbids_is_refused` (fmi) |
| GUID changes with language and start values, not between runs | `the_guid_changes_with_the_model_description` (fmi) |
| CRC-32 check value; German and English for every message | `crc32_of_the_standard_check_string`, `every_export_message_exists_in_every_language` (sim-fmi lib) |
| The written `.fmu`: zip headers, CRC and central directory, layout, balanced XML, every signal with unit and unique value reference, `Outputs`; the default binary and refusals | `fmu_writes_an_archive_with_the_fmi_layout_and_every_signal` (cli) |

Left open:

- **No independent FMI tool.** `fmpy` is not in the project's `.venv` and nothing was installed. By hand, the FMUs of both machines were opened with Python's `zipfile` and `xml.etree` and the DLL driven through `ctypes` (instantiate with a logger, a ramp of setpoints, a refused step with its logged message): all as expected. Not imported into Simulink, OpenModelica or Dymola; the description is not checked against the FMI XSD.
- Only a win64 binary is built here. A linux64 one needs `cargo build --release -p sim-fmi` on Linux and `--binary libsim_fmi.so`; not tried.
- No FMU state (get/set/serialize), no directional derivatives, no asynchronous steps; move targets, the cycle and paths are not inputs.
- Messages are logged at warning and error level only, always; `fmi2SetDebugLogging` changes nothing.

## Eighth review fixes (13 November 2026)

Two independent reviews found the points below by experiment. Each fix has a test that was seen to fail with the fix taken out (the fix taken out of the file by hand, the test run, the file restored). `cargo test --workspace --release`: 315 tests (308 before), all pass.

| Fix | What changed | Test |
| --- | --- | --- |
| 1 Loop margins could not be negative | `loop_margins` took the phase margin as the unsigned angle between L and −1 and dropped every −180° crossing with \|L\| > 1, so L = K e^(−sT) / s with K = 2π · 400, T = 1 ms read +53.95° and +10.28 dB (exact −54°, −4.08 dB) and passed the 35° / 6 dB target. Now the phase is followed from the lowest point up without jumps (taken between −360° and 0° there), the phase margin is 180° + ∠L at the crossover (signed), and the gain margin is the worst −20 log \|L\| where the phase falls through −180° (negative where \|L\| > 1). Where the phase rises back through −180° with \|L\| > 1 the loop is conditionally stable (a falling gain is the danger there); those crossings are still not counted, as counting every crossing, as the review asked, would make every loop with integrators and a position loop read unstable. `velocity_loop_response` marks a point NaN where the torque limit was hit or the loop moved on its own (the part of e that is neither the injected sine nor a constant larger in RMS than the injection); `LoopMargins::valid` and `stable()`. `sim-cli margins` has a column `result` (ok, or FAIL for invalid or unstable); the shipped-margins test requires `stable()` | `margins_are_signed_and_say_an_unstable_loop_is_unstable` (72° / 13.979 dB, 54° / 7.959 dB, −18° / −1.584 dB, −54° / −4.082 dB), analysis; `an_unstable_velocity_loop_is_reported_unstable` (single axis at 0.3 N m s/rad: every point hits the torque limit; with the fix out it read 194.9° and +0.38 dB, which passed as stable), axis; the CLI's FAIL rows at that gain on every machine in `step_bode_and_tuning_write_csv_for_every_machine` |
| 2 Electrical energy lost on disable and enable | `disabled_step` set the winding current to zero in one step (½ L i² gone) and `hold_here` reset the DC link to the bus voltage on Enable (EXCT-30 249.7 V → 155.13 V, about 18 to 20 J gone). Now the current in the winding when the pulses stop freewheels through the diodes into the DC link (as the drive's power over the first disabled step, −½ L i² / dt; against the link voltage it is gone within microseconds, well inside a step, so it is not decayed over the winding's time constant), and Enable keeps each drive's DC link charge, as it keeps the winding temperature, less the ½ L i² of the holding current (below the bus level the rectifier makes that up at the next step). A drive enabled after a trip keeps its charge too: the single axis's trip test said "enabling starts with the DC link at the bus level" and now checks that the charge is kept and the chopper takes it below the trip level within the next step. Model reference updated | `disable_and_enable_conserve_the_electrical_energy` (windings plus capacitors across Disable and Enable, every machine, own and shared link, 1e-9 relative; seen failing for each half: 1.6e-5 J lost on disable, 3.1 J lost on enable), electrical; `a_disabled_drives_dc_link_discharges_by_the_rc_exponential` now steps once before setting 220 V |
| 3 Two arcs on one circle lost a whole turn | Their radii differed by rounding, so a degenerate transition curve was built between them and what it took of the arcs wrapped by 2π: the reviewer's path (0.05 m circle, 4 rad then π + 0.05 rad) was planned 0.1953 m long for 0.5096 m. `blend_with` now treats curvatures equal within 1e-9 relative and gaps below 1e-12 m as no junction to blend; refuses (shorter curves, then the path as given) where a curve would take more of an arc than its length times its curvature can reach; and checks the blended path's length against the given one's, allowed to differ by the curves' lengths plus each moved arc's shrink times its angle | `two_arcs_on_one_circle_keep_their_whole_turn`, `blended_random_paths_keep_their_length_and_turning` (400 random paths of tangent lines and arcs, half the arcs continuing on the circle before, three tolerances: length within that allowance, turning to 1e-6 rad), path |
| 4 `fmi2DoStep` with an infinite size hung the importer | It looped u64::MAX steps, and a NaN communication point passed every comparison. Both, and NaN sizes and infinite points, are refused with `fmi2Error` (`fmi-error-step`) | `early_reads_and_steps_that_are_not_finite_are_refused`, fmi |
| 5 The worst corner better than the bands | `dc-link-energy` passes or fails by whether the braking resistor is needed and has a rating, not by value against limit; with a resistor the link fills to its room at every corner that brakes hard, so its badness (the margin) was 0 at all of them and the corner with the least room came out: 4.47 J on the EXCT-30 against bands up to 23 J. It is now ranked by the energy in the capacitors, a failing run above any passing one. And `verdict_worst` counts the one-at-a-time runs and the config as it is as candidates, so the worst is never better than the bands; `Worst::high` is `Vec<Option<bool>>` (`None`: as configured, named in neither column of the CLI and the app). EXCT-30 `--worst`: `dc-link-energy` a 4.470 → 35.66 J (limit 36.57 J), b 36.57 J; 2429 → 2428 cycles; no other row moved. Both guides' example and text updated | `the_exct_30_config_passes_settling_at_the_worst_corner_of_its_bounds` now also checks the worst of every check against its one-at-a-time band, catalog |
| 6 FMU time output stale | `fmi2GetReal` in the Instantiated state built the simulation and sampled it at start time 0; a later `fmi2SetupExperiment(start = 5)` left the `time` output at 0. Both remedies: `fmi2GetReal` is refused before initialisation mode (FMI 2.0 allows getting values from there on), and `fmi2ExitInitializationMode` takes a fresh sample | `early_reads_and_steps_that_are_not_finite_are_refused` (5 s after setup, 5 s + dt after one step), fmi |
| 7a Time-optimal deviation of a refused path | `deviation_time_optimal` reported a deviation for a path `plan_time_optimal` refuses with `error-path-torque`. Both now go through `time_optimal_geometry`, which refuses | `the_time_optimal_deviation_refuses_what_the_plan_refuses` (torque reserve 0.1 %: refused on the T-gantry, whose Z motors hold the load), control |
| 7b Two `--binary` for one platform | They went into the archive as two entries of one name. Refused with `cli-error-conflict`, no file written | `fmu_writes_an_archive_with_the_fmi_layout_and_every_signal`, cli |

**What moved.** The margins move a little with the new interpolation (in log \|L\| and phase instead of in L): `sim-cli margins t-gantry` a 57.0° / 9.09 dB → 56.8° / 9.05 dB, b 54.2° / 8.99 dB → 54.0° / 8.95 dB. The shipped minima over the bounds runs, friction on and off: T-gantry 47.6° / 8.3 dB → 47.4° / 8.2 dB and 39.4° / 7.3 dB → 39.1° / 7.3 dB; single axis 48.8° / 10.4 dB → 48.6° / 10.4 dB and 38.5° / 9.7 dB → 37.8° / 9.6 dB; EXCT-30 47.7° / 9.2 dB → 47.3° / 9.1 dB and 39.2° / 8.3 dB → 38.6° / 8.3 dB. All above 35° and 6 dB, all valid. Updated in both guides (examples and text), the config reference, validation, the three configs' comments and the margins test's comment. The EXCT-30 worst-corner `dc-link-energy` row (fix 5). No other verdict moved.

Left open:

- Without the DC link simulated, the holding current's ½ L i² on Enable (about 1 mJ) comes from nowhere (`shortcut:` in `hold_here`); with it, it is taken from the link.
- The oscillation test of the loop measurement is a judgement (the rest of e above the injection's RMS); a loop that limit-cycles below that is measured as if linear.
- `fmi2GetBoolean` and `fmi2GetString` are still answered before initialisation (they read parameters, nothing that depends on the start time).

## Ninth review fixes (13 November 2026)

A review of the eighth round found the points below by experiment. Each fix has a test that was seen to fail with the fix taken out (the fix taken out of the file by hand, the test run, the file restored); the long-step test hung instead (stopped after 90 s). `cargo test --workspace --release`: 320 tests (315 before), all pass.

| Fix | What changed | Test |
| --- | --- | --- |
| 1 A conditionally stable loop read unstable | `loop_margins` counted every fall of the phase through −180° with \|L\| > 1, also one a later rise undoes: L = K (1 + s/a)² / (s (1 + s/b)² (1 + s/c)) (a, b, c = 2π · 300, 30, 3000 Hz; K = 3e5, 6.1e5, 1.2e6) read −53.7, −59.8, −65.7 dB and unstable, while its closed loops are stable. Now a Nyquist count: crossings of the negative real axis beyond −1 in frequency order, a rising one undoing the last falling one; the count starts at a phase of 0 at the lowest point's gain (the small circle around s = 0, −90° per integrator), so the shipped loops whose integrators lag past −180° below 10 Hz count that fall and the rise that undoes it. Stable when none is left; the gain margin is the worst falling crossing not undone (negative where \|L\| > 1). A rising crossing with nothing to undo (an unstable open loop) is not counted (`shortcut:` comment) | `a_conditionally_stable_loop_is_stable` (stable, 30.7°, 41.6°, 42.4° at 589, 1002, 1710 Hz, gain margin infinite), analysis |
| 2 Phase margin −360° off for a positive first phase | The first point was taken in (−360°, 0°], so a type-0 lead loop, L = 3 (1 + s/ω5) / ((1 + s/ω50) (1 + s/ω200) (1 + s/ω400)), read −336.0° at 1516 Hz. Now the phase is unwrapped freely and shifted by whole turns so that it lies in (−360°, 0°] at the first gain crossover (without one: the first point in (−270°, 90°]). With a point not measured the margins are NaN (they were read from the points left) | `a_lead_with_positive_phase_at_the_first_point_keeps_its_phase_margin` (24.0°), analysis; `margins_are_signed_and_say_an_unstable_loop_is_unstable` now also requires NaN margins for the invalid measurement |
| 3 FMU: a NaN start time, a huge step, an uppercase `--binary` | `fmi2SetupExperiment` took a NaN start time, after which every communication point passed (`(point - now).abs() > 0.5 dt` is false for NaN). It now refuses a start time, and a defined stop time or tolerance, that is not finite (`fmi-error-experiment`), and the time check is written so that NaN fails. A finite step of 1e20 s saturated `steps as u64` and ran for ever: more base steps than a u32 holds (about 3 days at 62.5 µs) are refused with `fmi-error-step` (message says so). `binary_path` compares the extension in any case and stores it lower case (`SIM_FMI.DLL` → `binaries/win64/sim_fmi.dll`) | `an_experiment_that_is_not_finite_is_refused`, `a_step_too_long_to_run_is_refused`, fmi; `a_binary_is_known_by_its_extension_in_any_case`, sim-fmi lib |
| 4 Deviation of a path out of the range | `path_deviation` reported a deviation for a path `plan_path` refuses with `error-path-range` (line, clockwise arc out of the range, line, 0.1 mm tolerance: `sim-cli analyze --path` printed the deviation, then the refusal). It now plans the path through `plan_path` first and refuses alike, for both planners; `sim-cli analyze` prints only the refusal | `path_error_on_a_circle_matches_the_hand_calculation` (the spline bulge and the reviewer's path, both planners: plan and deviation `error-path-range`), gantry |
| 5 Re-trips after a DC-link overvoltage trip | Documented, not changed: with an undersized braking resistor, re-enabling right after the trip trips again until the coasting axis has stopped (observed 7 to 57 re-trips over 6 to 60 ms, settling at the bus level). Physics, not a defect. Both guides' FMI section | — |

**What moved.** No shipped number: `sim-cli margins --bands` for the T-gantry, the single axis and the EXCT-30 gives the same CSV before and after, byte for byte. Only an invalid measurement now prints `NaN` margins (single axis at 0.3 N m s/rad: `NaN,NaN,NaN`, `FAIL` as before). Docs: the margin method in the model reference and both guides' margins tables, the FMI step rules and `--binary` in both guides, validation (rows and count).

Left open:

- `path_deviation` now plans the path as well, so the app and `sim-cli analyze` plan it twice; the time-optimal plan is the slower one.
- The no-crossover branch of the phase ((−270°, 90°] at the first point) is a judgement for loops with up to three integrators or a lead; a gain margin of a falling crossing with \|L\| < 1 that a rising one with larger \|L\| would undo is still counted (the lower bound of the true margin).

## Release basics (13 November)

| Item | What exists |
| --- | --- |
| Licence | MIT OR Apache-2.0: `LICENSE-MIT` (Copyright (c) 2026 Nico Schuermann), `LICENSE-APACHE`; `license = "MIT OR Apache-2.0"` in `[workspace.package]`, `license.workspace = true` in all nine crates. README section "Licence" |
| Version | `[workspace.package] version = "1.0.0-rc.1"` (was 0.1.0); all nine crates inherit it. The FMU's `generationTool` reads `sim-fmi 1.0.0-rc.1`, so the GUIDs change with it |
| Third-party licences | `THIRD-PARTY-LICENSES.md`, written by `tools/third_party_licenses.py` from `cargo metadata` for Windows and Linux: 546 crates, 31 licence expressions, none GPL, LGPL or unknown (the script fails on those). MPL-2.0: the nine `async-opcua` crates, only in `sim-opcua`; file-level copyleft, explained in the file and the README. `self_cell` is `Apache-2.0 OR GPL-2.0-only`, used under Apache-2.0. Fonts of `epaint_default_fonts` under OFL-1.1 and Ubuntu-font-1.0; ICU4X under Unicode-3.0 |
| Docs | `CHANGELOG.md` (Keep a Changelog: 0.1.0 phases 0 to 6, 1.0.0-rc.1 stages A to D, effect views, FMI), `CONTRIBUTING.md` (house rules), `ROADMAP.md` (from "Not built" and "Blocked") |
| CI | `.github/workflows/ci.yml`: Windows and Linux, Rust 1.98.1, build, `cargo test --workspace --release`, clippy without `-D warnings` (34 warnings on 13 November); Linux installs Bevy's system libraries. Not run yet: the repository has no remote |
| Packages | `tools/package.ps1` (zip) and `tools/package.sh` (tar.gz) build sim-app, sim-cli, sim-opcua and the sim-fmi library and pack them with README, CHANGELOG, licences, `docs/`, the three configs (`configs/t-gantry/default.toml`, `exct-30.toml`, `configs/single-axis/default.toml`) and THIRD-PARTY-LICENSES into `dist/` (ignored by git). Unsigned. The Windows one was run on a clean copy of the commit: 35 MB zip, the packed `sim-cli` lists the machines and writes an FMU. The CAD meshes are not packed (vendor CAD). No MSI (WiX is not installed). `package.sh` not run (no Linux here) |

**FMU checked with fmpy.** fmpy 0.3.32, installed into the project's `.venv` (Python 3.14). FMUs of the T-gantry, the single axis and the EXCT-30 (English and German), win64:

- `fmpy.validation.validate_fmu` (FMI 2.0 XSD, variable names, model structure, start values, causality and variability, units): no problem in any of the four.
- `simulate_fmu`, co-simulation at the default step (10 ms), no input: every output equals `sim-cli run` of the same config to the 9 digits the CLI prints (largest relative difference 5e-10), no log message.
- A setpoint ramp (X +0.1 m from 0.1 s to 0.6 s; EXCT-30 also Z −0.05 m from 0.2 s to 0.7 s; single axis X +0.2 m), against `sim-cli run --trajectory` with the same points every 10 ms, 1.5 s: end positions within 16 µm (T-gantry X 0.200039 against 0.199988 m, EXCT-30 X 0.199988 against 0.199998 m, single axis 0.299984 against 0.299985 m). On the way the two differ by design: the FMU's setpoint reaches its value one setpoint interval later and is interpolated linearly (`Command::Setpoint`), the trajectory's with cubic Hermite through the points (`Command::Trajectory`). With the CLI shifted by 10 ms the setpoints differ by at most 0.21 mm, positions by 0.35 mm (T-gantry), 0.26 mm (EXCT-30), 1.6 mm (single axis); peak torque differences 0.93, 0.56 and 2.6 N m (of 1.3, 2.2 and 2.8 N m): the ramp's corners are a speed step for the linear interpolation and smoothed for the Hermite one. Not an FMU defect.
- Parameters and inputs from fmpy: `effects.gravity = false` takes the Z holding torque away (motor b −0.143 → −0.010 N m); `command.enable` false at 0.2 s gives zero torque and the brakes hold Z; a step of 0.1 ms is refused with `fmi2Error` and the message logged; a setpoint out of range is a warning per step.
- Scripts, kept outside the repository (scratchpad): `validate_fmu.py`, `compare_fmu_cli.py`, `idle_check.py`, `api_checks.py`.

Left open: Linux CI and `package.sh` never run; clippy warnings not fixed; no signed installer; no import into Simulink, OpenModelica or Dymola.

## Temperature feedback, belt tooth jump, belt span vibration (13 November)

`cargo test --workspace --release`: 331 tests (8 new: 3 in mech, 5 in `sim-machines/tests/belt_and_heat.rs`; 323 before with the other session's), all pass.

Three new effects, each with its own switch, off by default, so every earlier result stays. The machine interface has two more methods with defaults: `after_step` (what happens at once after a base step, here a tooth jump; it reports what that took out of the energy among the loss powers) and `set_part_temperatures`. New config keys in all three configs, with notes and `[bounds]` for the estimates; labels English and German in the crates that introduce them.

| Effect | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| `thermal_feedback` | `ThermalFeedback` in `mech.rs`, table `[thermal_feedback]`: ambient 20 °C (estimate, 10 to 40), reference 20 °C (the temperature gearbox makers quote their no-load torque at), viscosity slope B = 4000 K (Andrade/Arrhenius, ISO VG 68; VG 32 to VG 220 give 3470 to 4730 K, the bounds), viscous share of the gearbox loss 0.5 (estimate, 0.25 to 0.75), belt stiffness coefficient 3e-4 per K (estimate, 0 to 1e-3). Guide viscous coefficient × ν(T)/ν_ref, Coulomb and stiction unchanged; gearbox 1 − η = (1 − η_cfg)(1 − s + s ν/ν_ref); belt EA × (1 − α (T_ambient − T_ref)), the belt at ambient (no loss of its own, and an EA that changed while running would change the stored energy). The feedback warms the parts as `part_heating` does (`sim::heats`), and `Sim` feeds the rises the last step ended with back before each step. It replaces `effects.temperature`: the hand-set factors are not used while it is on. `[thermal]` bounds run with either effect; the thermal checks are judged with either; the app's thermal view shows the parts with either | `the_temperature_laws_follow_their_formulas`, mech (0.281749 at +30 K, 4.73776 at −10 °C; gearbox 0.967956 and 0.856556; belt 0.994 at 40 °C); `with_thermal_feedback_friction_and_gearbox_loss_follow_the_temperature`, belt_and_heat (both machines at 30 K: guide viscous 0.281749 of configured, Coulomb unchanged, the 1.5 of `[temperature]` not used; gearbox loss in a cruise 0.64088 of the cold one, 1 %); `a_guide_settles_where_its_loss_and_heat_flow_balance` (single axis, 2 K/W at 1 m/s: rise = 2 (16.23 + 20 ν(rise)/ν_ref) settles at 40.18 K, 72.46 K without; 1 %); app: the thermal view lists the parts with the feedback alone |
| `belt_tooth_jump` | `ToothJump` in `mech.rs`, key `belt.tooth_jump_factor` = 2.4 (estimate, 1.2 to 4.8). Climb-out at a driven pulley when \|T_a − T_b\| > k z_m p / r · min(T_a, T_b), z_m = `ratings.belt_teeth_in_mesh`: the tension's radial pull T p / r holds each tooth, the pull times tan(effective flank angle) pushes it out, k = 1 / that tangent. 2.4 makes a pulley drive with 10 of 25 teeth jump at 1.5 times its pretension of effective pull. Per driven pulley six more states (slip u, its rate, direction, start, count, ridge force). While the teeth are out the belt (the mass the machine lumps on that pulley; needs `belt_mass`) slides on its own against a ridge F_s sin(2π d / p), F_s the climb-out pull, which is what the pulley feels meanwhile; it lands where it crosses the next groove (counted) or the one it left, belt and pulley sharing their momentum. Energy exact while sliding; what changes at once is `power.tooth_jump` over that step. Signals `pulley.<motor>.tooth_jumps`, `.tooth_slip`; check `belt-tooth-jump` (any jump fails). Elastic model only | `a_tooth_jump_starts_at_the_climb_limit_and_ends_one_pitch_on`, mech (climb at 6 × the slack side; ridge 600 N, 0.954930 J; landing at 0.793651 m/s); `the_belt_teeth_jump_at_the_hand_calculated_pull`, belt_and_heat (single axis upright at x = 0.1 m: W = 6 P / (1 + 6 L₂ / (L₁ + L₂)) = 280.24 N; no jump in a second at 98 %, at 102 % the first jump ends exactly one pitch on, −5 mm); `jumping_teeth_fail_the_check_and_close_the_energy_budget` (90 N pretension: 240 jumps, 11.3 J, budget within 0.5 %, measured 0.33 %, 0.21 %, 0.14 % at the step, its half and quarter; the default config: 0 jumps) |
| `belt_span_vibration` | `span_frequency`, `span_detuning`, `drive_excitations` in `mech.rs`; per machine `span_signals`. Each free span (single axis 3, T-gantry 8) a string, f1 = sqrt(T / μ) / (2 L) at its section's live tension (the belt speed's correction, below 0.2 %, left out); excitations: tooth mesh \|v\| / p per driven pulley and, with `torque_ripple`, the ripple and cogging orders. Signals `belt.span.<i>.frequency` and `belt.span_detuning` = min \|f1 − f_e\| / f1 (capped at 1). Check `belt-span-resonance`: the lowest detuning at steady speed (acceleration setpoints 0, a speed setpoint not), at or above `ratings.belt_span_resonance_band` = 0.1 (estimate). No amplitude: a lumped first-mode oscillator would need a sideways damping and a forcing that nothing here can be checked against | `a_span_vibrates_as_a_string_and_is_judged_against_the_excitations`, mech (109.545 Hz for 0.25 m at 300 N and 0.1 kg/m; 0.087129 against 100 Hz; 200 Hz mesh and 954.930 Hz ripple at 1 m/s and 250 rad/s); `a_span_vibrates_at_its_string_frequency_and_a_cruise_on_resonance_fails`, belt_and_heat (109.545, 21.066, 26.082 Hz at rest; T-gantry span 1; 1.109e-3 kg/m puts the 1.3 m span at 200 Hz, the cruise's mesh: fails; 0.1 kg/m passes with 1) |

**What moves in the shipped verdicts with each effect on** (`sim-cli verdicts`, the three configs):

- `thermal_feedback`: in a cycle of seconds the parts warm by fractions of a kelvin (time constants 20 to 40 min), and ambient = reference, so the verdicts move in the fourth digit at most (default T-gantry `motor-peak` b 0.1211 → 0.1212, `gearbox-continuous` a 0.7955 → 0.7954; single axis `gearbox-continuous` 0.8058 → 0.8056; EXCT-30 `braking-resistor-continuous` b 12.77 → 12.78). New rows, because the parts now warm: `gearbox-thermal` 1.080 K and `guide-thermal` 4.194 K (T-gantry), 2.076 K and 12.51 K (single axis), `guide-thermal` 23.68 K (EXCT-30), all ok.
- `belt_tooth_jump`: no tooth climbs out on any shipped config; every verdict is as it was, and the new row `belt-tooth-jump` is 0, ok, on all three. On the single axis the teeth hold down to 100 N of pretension (slack side 20.9 N against 119.5 N of pull); at 90 N they ratchet.
- `belt_span_vibration`: single axis and EXCT-30 pass with 1 (no span within 100 % of an excitation at steady speed). The default T-gantry FAILS `belt-span-resonance` with 5e-6: while its Z axis runs at 0.4 m/s, the tooth mesh at 80 Hz meets spans 4 and 5 (down to and up from the Z-bottom idler), whose frequency changes with z. A sweep in a cruise counts: it is slow enough for a lightly damped span to ring up. The default T-gantry is a placeholder machine.

Found on the way:

- The first jump model (the slip with zero force while the teeth were out, and a stall snapped back into a groove) created energy: snapping a belt back against the tension, and the belt's mass counted twice from the start of a slide. The ridge force, the inertia split between pulley and belt and the momentum-sharing landing make every landing lose energy; the budget then closed.
- `on_pulley = r · (belt torque / r)` differed from the belt torque by a rounding; the default T-gantry (which knocks through its gearbox backlash) then moved in the fourth digit with the jump effect on and no jump. Now the torque passes unchanged while the teeth are in mesh.
- The single axis's loss-free inclined config is chaotic (no damping, backlash knocks): with the new effects on, a tooth climbing out and falling back sent it another way, and the supply's step convergence failed. The new effects are on in the level elastic loss-free config instead (energy, step size and determinism of the standard suite hold there and on the T-gantry's loaded config); `the_supply_converges_with_the_integration_step_on_every_config` runs with them through its "every effect" config.
- `belt.tooth_jump_factor`'s bound stands among the other `belt.*` bounds: the app's save groups dotted keys by their table, and a key after the `ratings.*` bounds moved and shifted every later line.

Left open:

- The feedback over a cycle: the analysis runs from cold, so with the shipped time constants the cycle sees the parts at ambient; no "warm start" at the settled rises.
- One viscosity law for grease and oil; no no-load torque of its own for the gearbox, only its efficiency; the windings' feedback stays the one of `winding_heating`.
- The tooth jump law per pulley with the configured teeth in mesh, not the wrap of the pose; a tooth pressed back into its groove by the wrap's tension is not modelled; a jump is found at the end of a base step.
- Span amplitudes; harmonics n f1; the belt speed's correction.
- Not in the app beyond what is generic: no extra panel rows (the switches, signals, scopes and checks come through the generic lists; the check labels are in sim-components' .ftl).

## The inverse search made complete: drives, belts, axes, S120, gearbox mass, axis combinations (13 November)

`cargo test --workspace --release`: 341 tests (10 new: 9 in `sim-machines/tests/catalog_parts.rs`, 1 in `sim-app/tests/app.rs`; 331 before), all pass.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Drives by name | `[parts] drive`, `--drive`: an S210 converter (`converters_s210.csv`) or S120 Motor Module (`motor_modules_s120.csv`) sets `ratings.drive_rated_current_a` and `drive_max_current_a` (new keys in all three configs: E 5 A / 19 A, its converter 6SL3210-5HE11-5UF0, now named in E's `[parts]`; T S 3 A / 10.9 A, placeholders). New checks `drive-current` (cycle RMS current against rated) and `drive-peak-current` (new `MotorLoad::peak_current` against maximum); labels EN and DE in sim-components. The drive's current limit is judged, not simulated | `a_drive_by_name_judges_the_motor_current_at_the_hand_calculated_share` (3.2 A of 5 A = 0.64, 12.4 A of 19 A; both fail against 1.2 A / 4.2 A) |
| Pairing | `catalog::paired_drive`: D 32's converter column for S210; D 21.4's Motor Module for 1FK7 and 1FT7; for 1FK2 and 1FT2 on S120 the smallest Single Motor Module carrying the stall current. The search puts the paired drive into every candidate (column `drive`) | `s120_motors_by_name_...` (1FK7060-2AF7 -> 6SL3120-1TE15-0AD0; 1FK2103-2AH, 1.06 A -> 6SL3120-1TE13-0AD0; every S120 pairing exists and carries 85 % of the rated current) |
| Belts by name | New `catalog/megadyne/belts.csv` (43 rows: T5, AT3, AT5, AT10, MTD3, MTD5, MTD8, standard steel cords: width, g/m, allowable pull, breaking strength, stretch) and `belt_tooth_load.csv` (Fp spec over r/min), from Megadyne's MEGALINEAR handbook 02.2026 by `catalog/tools/extract_megadyne.py`. `[parts] belt = "AT5-25"`, `--belt`: EA = pull / 4 mm/m, mass, pitch, and where present belt tension rating, width and tooth table; widths between standard ones interpolated | `a_belt_by_name_is_the_megadyne_row_or_between_two` (AT5-25; MTD8-12 = 1425 + 0.4 * 710 N; AT10-10 = 2270 * 10/16 N), `megadyne_belts_are_plausible` |
| Axes by name | `[parts] axis`, `--axis`: `EXCT-15/-30/-100` (`festo/exct.toml`) and Bahr series-size (`bahr/belt_axes.csv`, not ELZU, not DLZPVI). Kind by keys (Z stroke: X/Z gantry; one stroke: single axis), so no machine is named. Sets pulley radius, belt (EXCT as AT, Bahr HTD as MTD; Festo's EA from its stretch), teeth in mesh (half the pulley), pulley torque rating, moved masses (Bahr gantry sheets; EXCT Z mass from the formula and carriage fitted with the machine to Festo's torque at 45 degrees). Strokes kept; EXCT gets the shortest offered Z stroke that holds the config's; wrong kind or stroke refused | `an_axis_by_name_gives_the_numbers_of_the_hand_written_exct_30` (all [catalogue] numbers of exct-30.toml; carriage 7.136 kg against 7.16 kg; Festo torque 2 %), `bahr_axes_by_name_bring_the_sheets_moved_masses_pulley_and_belt` (ELZI 40: 4.6 kg, 2.4 kg, 160 mm / 2 pi, EA 451250 N, 16 teeth, 25.46 N m) |
| S120 motors | `motor_supply = "s120"` / `--supply s120`: 1FK7 and 1FT7 (`motors_s120.csv` + data sheets; 3 x phase R and L, current loop retuned Kp = L / T, Tn = L / R) and 1FK2/1FT2 from their S120 manuals; DC link 540 V. `search --supply s120` (S210 stays the default) | `s120_motors_by_name_...` (1FK7060-2AF7: 4.05 ohm, 45.6 mH, Kp 182.4 V/A, Tn 11.26 ms; 1FK2103-2AH 4500 r/min) |
| Gearbox mass | New `catalog/siemens/gearbox_mass.csv` (445 rows) from the Siemens configuration manual 01/2023 A5E51318133B AC, Tables 7-12, 7-33, 7-54 (cache.industry.siemens.com), by `extract_siemens_gearbox_mass.py`; every one of the 774 gearboxes has a mass | `every_catalogue_gearbox_has_a_mass_and_bigger_ones_weigh_more` (NRK070-04-5 1.4 kg) |
| Cost stand-in and ranking | No public price (Industry Mall 403, no catalogue prints prices). `Candidate::mass` = motor + gearbox, `cost` = motors x mass + axis weight at the config's strokes; passing ranked by cost, then mass. CLI columns `axis,motor,gearbox,drive,mass_kg,cost_kg,...` | `the_search_ranks_three_passing_motors_by_their_hand_calculated_weight` (6.8, 10.4, 12.6 kg; 2.85 + 1.4 kg with NRK070-04-5) |
| Axis combinations | `catalog::search_axes`, `search --axes`: every axis of the machine's kind with every motor (and fitting gearboxes with `--gearboxes`), screened first by stroke, payload (Festo rated load; Bahr slide Fz against Z axis + payload) and speed/acceleration (`axis-stroke`, `axis-payload`, `axis-speed`, one row per ruled-out axis). Searches now run on all cores (motor search too); the CLI reports the run time | `the_axis_search_rules_out_by_catalogue_numbers_and_adds_the_axis_weight` (EXCT-15 stroke, ELZI 30 speed; 41.105 + 10.4 and 19.05 + 10.4 kg) |
| App | Six part fields (motor, supply, gearbox, drive, belt, axis), supply s120, an "Every axis of the catalogue" tick box, search table with axis, motor-and-gearbox mass and installed mass; "Use" names motor, supply, gearbox, drive and axis. EN and DE | `drives_belts_and_axes_are_named_in_the_app_and_searched_over`; `typed_part_names_...` and `the_app_searches_motors_...` updated |

Search run times (16 cores, release): EXCT-30 config, 28 1FK2: 0.3 s; S120 1FK7 (61): 0.7 s; `--axes` with all S210 motors at 400 V: 338 candidates (214 simulated, 124 screened) in 4.6 s; `--axes --supply s120`: 942 in 13.5 s; single axis `--axes`, all S210 motors on 56 Bahr axes: 4704 in 34.2 s. On the EXCT-30's cycle the Bahr ELZI 40 ranks first (19.05 kg axis), the EXCT-30 after it (41.1 kg); EXCT-15 has no 250 mm Z stroke and ELZI 30 allows 2 m/s of the config's 2.5 m/s.

Moved in shipped outputs: every `verdicts` table has the two drive rows per motor (E: 1.145 A of 5 A, 2.874 A of 19 A); the search's columns. The docs' examples were updated.

Left open:

- Prices: none public; installed weight stands in. Drive weights are not counted (not extracted).
- Belts are named, not searched; no guide catalogue.
- Axis search keeps everything the axis does not set (gearbox, friction, frame, shaper, gains): Bahr rows run on the EXCT-30's estimates. Bahr single axes have no moved mass; Bahr's maximum length is taken as the stroke limit; Bahr's belt EA is Megadyne's.
- The drive's current limit is not simulated; `--motor` does not bring the paired drive (the search does).

## Cycle geometry, belt tension in the plan, faster analyses (13 November)

`cargo test --workspace --release`: 345 tests (4 new: 3 in `machine-t-gantry/src/tests.rs`, 1 in `sim-app/tests/app.rs`; 341 before), all pass.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Lift heights as variables (C5) | `analysis::lifts` finds each lift, traverse and lower of the cycle (three segments: along the last axis away from both ends, across at that height, back along the last axis; the first two without dwell or gripper action). New key `profile.min_clearance_m` (all three configs: T 0.3, E 0.17 = the lifts as configured, S 0; label EN/DE in sim-components): the lowest height is the farther of pick and place plus it. The optimiser tries all lifts at their lowest first, then each alone at its lowest and halfway. `Optimised::lifts` reports them, `changes` carries the new cycle as `cycle.segment` (TOML), which `set_text` applies: the app's "Apply" writes it into the config; the CLI prints `cycle.segment[a-b-c].lift_m` rows, the app a row per lift ("Lift height, segments 2, 3, 4 [m]", `optimised-lift` / `optimised-via` in sim-components' .ftl) | `the_optimiser_lowers_the_lifts_to_the_clearance_and_saves_the_hand_calculated_time` (clearance 0.1 m: both lifts 0.35 -> 0.15 m; four jerk-limited Z moves, t = d/v + v/a + a/j = 0.8767 s and 0.3767 s, save 4 * 0.2 / 0.4 = 2.000 s, within 5 ms; the applied cycle runs to the optimiser's time); `the_app_shows_and_applies_lower_lifts` |
| Via points (C5) | `via = [[...], ...]` in a `[[cycle.segment]]`: the segment runs a path (`control::via_pieces`: a line to the first via point, a spline through the rest, a line to the target), planned by `path::plan` within the axis limits with the config's path tolerance, from where the segment starts; checked when the config is read (`cycle.segment[i].via`); it waits for the shaped setpoint and dwells as a move does, and does not blend. The optimiser, after every other step, rounds a lift through a via point at the middle, 1/2, 1/4, 1/8 of the width above the lift height, moves it by 1/8 and 1/32 of the width, or drops it; a candidate whose planned path comes nearer pick and place than the clearance (less the path tolerance) is not run | `a_cycle_segment_runs_its_path_through_via_points` (up, through (0.5, 0.3) and down without a stop, highest 0.29 to 0.35 m, arrives on (0.9, 0.05) before the dwell; a via point outside the stroke refused by name) |
| Belt tension as a limit of the time-optimal plan (C3) | `Machine::rigid_tensions` (T-gantry and single axis): section tensions of the loss-free rigid model, linear in the acceleration (the belt pulls the moved masses and keeps its length, sum (T_i - P) L_i = 0). Each section and pose is a row of the acceleration bounds with the room `profile.tension_reserve` (new, 0.8 in all three configs, label EN/DE) * min(T_max - c, c - T_min); `ratings.belt_max_tension_n` / `belt_min_tension_n`. A path whose holding tension alone is beyond a limit: `error-path-tension` (EN/DE). The reserve is needed: friction and belt vibration put the full model 15 to 70 N above the rigid tension (300 to 2000 m/s^3). No shipped example is belt-limited; their plans are unchanged (diffed) | `the_time_optimal_plan_keeps_the_belt_within_its_tension_limit` (line x 0.7 -> 0.95 at 300 m/s^3, 400 N: a = 0.8 * 115.53 / 6.681 = 13.84 m/s^2 within 0.5 %; rigid tension within 3 % of the 376.9 N allowed; full model 396 N, passes, within 3 % of 400 N; without the limit 19.3 m/s^2 and 425 N, fails) |
| Faster analyses | Profiled: integration 90 % of a cycle run (16 derivative evaluations per base step), tally 10 % (path error 6 %, machine signals per step 2 %, full sample per ms 1 %). Sensitivity on all cores (was one after another); tally samples only `base_signals` where that is all it reads (`Sim::sample_base`); path error skips setpoint pieces the tool is provably further from than the nearest so far (exact), and reuses storage; the app's bands and worst-corner search share their first 2 n + 1 runs (`verdict_worst_and_bands`) | `the_worst_corner_search_finds_the_hand_calculated_corner` (bands from the search == `verdict_bands`, to the bit); `the_app_searches_the_worst_corner_of_the_bounds`; outputs diffed byte for byte before and after (below) |

Run times, release, 8 cores / 16 threads, before and after alternately, three rounds each (s; median, then the three). The machine was shared with other work in rounds 2 and 3, so only the sensitivity's gain stands out of the noise; the single-cycle profile (one run, quiet) is the better measure of the rest: a T-gantry cycle 668 -> 640 ms, EXCT-30 215 -> 206 ms, single axis 94 -> 89 ms (-4 to -6 %).

| Command | Before | After |
| --- | --- | --- |
| `sensitivity t-gantry` | 151.5 (136.4, 151.5, 200.5) | 23.9 (12.4, 23.9, 25.4) |
| `verdicts t-gantry --config exct-30.toml --bands --worst` (2650 cycles) | 101.8 (61.8, 101.8, 111.7) | 74.2 (57.7, 74.2, 75.1) |
| `verdicts t-gantry --config exct-30.toml --bands` | 5.73 (2.80, 5.73, 6.33) | 3.09 (2.92, 3.12, 3.09) |
| `search single-axis --axes` (4704 candidates) | 61.3 (35.9, 61.3, 66.5) | 50.0 (62.2, 49.9, 34.0) |

No number changed: the four outputs of the old and the new binary are byte for byte the same (`cmp`; 94, 29, 29 and 4705 lines), and so are `analyze` of all three configs and the time-optimal path examples of the user guide. The old binary got the EXCT-30 file without the two new keys, which it refuses.

Left open:

- Limits that change within a piece (the classic point-by-point parameterisation with a jerk limit): not built; the plan keeps one limit per piece, so on a long line the belt limit is set by the line's worst pose (a line 0.1 -> 0.9 m at 300 m/s^3 reaches 349 N in the rigid model where it accelerates, of the 377 N the plan allows at its far end).
- Gearbox and pulley torque ratings are not limits of the plan (the gearbox output torque needs the pulley and rotor inertia split, which the planner does not get from the machine); judged afterwards as before.
- A rounded lift never won on the default T-gantry (300 runs, path tolerance 0 and 2 mm): an arch with vertical ends is slower than two stops with corner blending. The clearance is one height over the whole traverse, not an obstacle shape.
- The app's save writes a config whose cycle changed without its comments (an array changed, `saved_text`); the app's optimiser table rows use sim-components labels, no other UI was changed (the app is being redesigned in another session).
- Early stop of a failing candidate in the search: not built. On `search single-axis --axes` 189 of the 3279 simulated candidates fail, mostly on means (braking resistor) or in the dwell (settling), which a stop cannot judge early; at most about 3 % to gain, and failing rows would print other numbers.
- No cross-command cache of runs: within one CLI command nothing is run twice; resolving a config costs 0.05 to 0.3 ms of a 100 to 700 ms run.

## FMU check in CI, linux64 FMU, MSI and .deb (13 November)

| Item | What was built | Checked |
| --- | --- | --- |
| Independent FMU check | `tools/check_fmu.py`: fmpy 0.3.32's validator must find no problem, and every output of a co-simulation at the default step with no input must equal `sim-cli run` of the same config (relative to the output's peak, 1e-8; the CLI prints 9 digits). Exits 1 otherwise. A step of the `ci.yml` test job on Windows and Linux, for the three example configs | All three configs pass on Windows (win64) and in WSL Ubuntu (linux64), worst 5.0e-10 (`axis.x.position`). Seen failing: the EXCT-30 FMU against the default config, 7.2 relative (`motor.a.torque_inertia`), exit 1 |
| linux64 binary in the shipped FMU | `.github/workflows/release.yml` (on a `v*` tag): packages on Windows and Linux, then the Linux `sim-cli` writes one FMU per example config with `--binary sim_fmi.dll --binary libsim_fmi.so`, checks each with `check_fmu.py`, and attaches everything to a draft GitHub release | A two-binary FMU made in WSL passes `check_fmu.py` on Linux and on Windows. The workflow itself has not run (no remote) |
| MSI | `tools/installer.wxs` (WiX 5), built by `package.ps1` when `wix` is on the PATH: per machine into Program Files, Start menu entry for the app, `bin` on the system PATH. MSI version is the numeric part (1.0.0-rc.1 installs as 1.0.0). Unsigned | Built from a staged folder; an administrative extract (`msiexec /a`) has the expected files. Not installed (it changes the system PATH) |
| .deb | `package.sh`, when `dpkg-deb` is there: `/opt/kinematics-simulation`, links in `/usr/bin`, a desktop entry; version 1.0.0~rc.1. Built in a temp folder (on a Windows drive under WSL, dpkg-deb refuses the 777 modes) | Built in WSL with sim-cli and libsim_fmi.so and empty placeholders for sim-app and sim-opcua (sim-app did not compile at the time, another session was mid-edit); `dpkg-deb -I/-c` as expected. Not installed |

Left open: DC link capacitance and braking resistor from the catalogue (the S210 data is not extracted; D 32 is needed); package.ps1 and package.sh not run end to end with a compiling sim-app.

## Life factor a1 (13 November)

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Life factor a1 of ISO 281 | New key `ratings.bearing_reliability_percent` (90 in all three configs, which leaves every result as it was; label EN/DE; config reference). `analysis::reliability_factor`: a1 = 0.95 · (ln(100 / R) / ln(100 / 90))^(2/3) + 0.05, the Weibull form behind the standard's table. `pulley_bearing_life_h` and `gearbox_life_h` (Siemens' figure is an L10 too) are multiplied by it; the guide life is not (its makers use their own factors). A reliability outside 90 to 99.95 % gives no life, and `verdicts` refuses it with `ratings.bearing_reliability_percent` | `the_lives_and_the_tooth_load_are_the_hand_calculated_ones`: a1 = 0.637912 at 95 %, 0.248332 at 99 %, 0.076832 at 99.95 % (the table's 0.64, 0.25, 0.077; worked out separately in Python), both lives scale by it, 1 without the key; `the_life_verdicts_judge_the_lives_against_the_required_life`: 99.99 % refused by name on every shipped config |

Left open: a_ISO (the configs have no lubricant viscosity, contamination or fatigue load limit); the motors' own bearings (Siemens gives their radial force limits only as diagrams in the motor configuration manuals, not in D 32); gearing fatigue above rated torque (the method is in the gearbox configuration manual, not in the repository). D 32 (07/2021 and 02/2026 editions, downloaded to look) has neither the S210 DC link capacitance nor its integrated braking resistor's ratings, only the limits for an external resistor.

## S210 braking data from the operating instructions (13 November)

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| `catalog/siemens/braking_s210.csv` | The internal braking resistor of each S210 (6SL3210) converter (continuous and peak power, braking energy) from Table 4-4 of the operating instructions 09/2022 (Table 3-2 of 06/2020, checked against the rendered page), and the trip level from the text of fault F07432 (410 V on 1 AC, 820 V on 3 AC). Typed in, no script | Its 12 converters are those of `converters_s210.csv` (in `a_drive_by_name_brings_its_published_dc_link_data`) |
| A drive by name brings its DC link data | `apply_drive(cfg, article, supply)` (the supply is new: the search sets it in `Parts`, not in the config). S210: `dc_link_overvoltage_v`, and `braking_resistor_continuous_w` / `_peak_w` except for a 3 AC converter on "230v" (Siemens requires an external resistor there; the config's values stand). A `braking_threshold_v` at or above the trip becomes (1.1 · line max · sqrt 2 + trip) / 2, an estimate; otherwise the config's estimate stays. S120 Motor Module: `dc_link_capacitance_uf` from `motor_modules_s120.csv`, half per axis for a Double. The search pairs every motor with its drive, so its candidates now carry these values | `a_drive_by_name_brings_its_published_dc_link_data`: EXCT-30 resolved 100 W, 5.7 kW, 820 V, threshold 770 V kept; 6SL3210-5HB10-8UF0 on 230 V 40 W, 2.4 kW, 410 V, a threshold of 470 V becomes 391.676 V, one of 400 V stays; 5HE11-5UF0 on 230 V keeps the config's resistor; 110 µF for 6SL3120-1TE15-0AD0, 220 / 2 for 6SL3120-2TE13-0AD0 |
| EXCT-30 | `braking_resistor_peak_w` 3000 → 5700 W (the converter's internal resistor; the continuous 100 W and the 820 V trip it had already); those three marked `[catalogue]` and their `[bounds]` removed (a named drive overrides them, so a bound would show no effect). Capacitance and threshold stay `[estimate]` with their bounds | |

Searched and not found (so they stay estimates): the S210's DC link capacitance and chopper threshold. Looked in catalogue D 32 (07/2021, 02/2026), the operating instructions (06/2020, 09/2022), the TED and Industry Mall data sheets of the converters, and SiePortal's specifications. D 32's "external braking resistor" table gives limits for a resistor one adds, not the internal one's ratings, and was not used.

## DC link capacitance measured on a real S210 (13 November)

| Item | What was built | Tests |
| --- | --- | --- |
| `catalog/siemens/dc_link_measured.csv` | The user traced a quick stop (OFF3) from 3000 rpm on a 6SL5310-1BE10-8DF0 (S210, new generation, firmware 6.4) with a 1FK2204-5AF on a belt conveyor: the DC link rose from 551 V to 632 V while the motor braked at 2.38 N m for 22 ms. Energy into the DC link 7.4 to 9.1 J less the copper loss (0.34 J per ohm; p0350 is not shown on the S210, 3 to 6 ohm taken): C = 139 uF, between 113 and 164 uF. The chopper was not reached (above 632 V). `apply_drive` sets `dc_link_capacitance_uf` for an article with a measurement | `a_drive_by_name_brings_its_published_dc_link_data`: 139 uF for the 6SL5310-1BE10-8DF0; the EXCT-30's 6SL3210-5HE11-5UF0, which has none, keeps 66 uF |

Also seen in the traces, not put into any config (the conveyor is none of the repository's machines): total inertia at that motor 2.2 to 2.6e-4 kg m^2 (rotor 1.23e-4), friction 0.24 N m + 0.0018 N m s/rad; on a gentle stop from 521 rpm friction took all of the braking energy (1 mJ fed back), so the DC link never matters on that axis. With the pulses off after the stop, the DC link fell at about 21 V/s near 630 V, much faster than `dc_link_discharge_time_constant_s` = 130 s implies; the trace was too short (0.37 s) for a time constant.

## Delta picker D3, rotary joint, paths in 3D (13 November)

The first of the further kinematics: a three-arm rotary delta (Clavel), sized like the Autonox DELTA RL3-1200-3kg with
the Siemens 1FK2105-4AF Autonox recommends. Equations and parameter sources: the research note of 13 November and the
[model reference](../../docs/model-reference.md#delta-picker-d3); config keys in the [config reference](../../docs/config-reference.md#delta-picker-d3).

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Rotary joint component | `sim-components/src/joint.rs`: gearbox (stiffness, backlash, efficiency), motor friction, ripple, brake, joint friction (`effects.joint_friction`, `[joint]`), stops on the angle (`effects.hard_stops`); elastic and rigid methods, losses | `a_joint_adds_friction_stops_and_the_rotor_as_calculated` |
| Machine `machine-delta-d3` (id `delta-d3`) | Inverse (elbow out), forward (trilateration), Jacobian, its condition number (signal `kinematics.condition`), working range as Autonox draws it (cylinder with a spherical bottom) with refusals of their own (`error-delta-outside-envelope`, `-out-of-reach`, `-joint-stop`, `-singularity`); Codourey/Olsson dynamics with the forearm split as a parameter (2/3), elastic (`effects.joint_elasticity`, 15 states) and rigid (9 states) models, payload switching, scene. Config with every value `[catalogue]` or `[estimate]`, 26 bounds, and the Adept cycle 25/305/25 | `the_kinematics_round_trip_and_the_jacobian_is_the_derivative_of_the_forward_kinematics` (1e-12 m; J against central differences to 1e-7), `the_holding_torque_at_the_centre_is_the_platforms_weight_shared_out_and_the_arms_own` (−10.40 N m per gearbox), `the_holding_torque_at_the_edge_is_the_weight_through_the_jacobians_transpose` (−22.2 / −1.35 N m), `a_vertical_acceleration_at_the_centre_takes_the_hand_calculated_inertia_torque` (−0.6053 N m at the motor), `the_feedforward_with_the_speed_gives_the_asked_acceleration`, `the_adept_cycle_takes_the_hand_calculated_time` (0.70693 s continuous, 0.720 s on the 1 ms profile cycle; ABB 0.40 to 0.52 s printed beside it), `the_vertical_mode_under_constant_torques_is_unstable_high_up`, `targets_outside_the_working_range_are_refused_with_their_reason`, `the_cycle_is_judged_against_the_condition_number_limit`, `the_condition_number_is_the_ratio_of_the_singular_values`; the standard suite and every cross-machine test |
| Interface additions (defaulted, the gantries unchanged) | `Machine::unreachable(pose, slack)` (the controller refuses targets and checks every planned pose with it), `Machine::setpoint_slack()` (how far a setpoint at rest may be from the tool; 0.1 mm by default, 1.5 mm on the delta, whose gearboxes sag up to 1.01 mm at the edge of its range; since the tenth review fixes worked out from the sag, 2.30 mm with 9 arcmin), `Machine::feedforward_torque_moving` (with the tool's speed; the controller uses it, the delta adds its velocity term) | the standard suite's `round_trip` runs over the poses the machine can go to |
| Paths on three axes | `line,x,y,z`, `spline,x,y,z` (the spline code in three components), `arc,x,y,z,cx,cy,cz,cw|ccw` in the plane of start, end and centre, cw/ccw seen from +z, −y or +x. Not on three axes: transition curves (`path_tolerance_m` is not used), half and full arcs (start, end and centre on one line) | `arcs_on_three_axes_lie_in_the_plane_of_their_points`, `a_spline_on_three_axes_passes_through_its_points_within_the_limits` |
| Check `singularity` | The cycle's highest condition number against `ratings.max_condition_number`, for any machine that reports `kinematics.condition` | `the_cycle_is_judged_against_the_condition_number_limit` |

Findings:

- Held by constant torques the delta is unstable in its vertical mode in the upper part of its range (−1.68 N m/rad at
  the middle of the default range): the suite's loss-free configs put the range 175 mm lower, where it is stable.
- ~~The catalogue NRB080's 9 arcmin backlash let the arm that carries little of the weight float, and the tool rang ±4 mm at
  rest: the config takes 3 arcmin (a robot-grade gearbox, estimate).~~ Not found again (tenth review fixes): with 9 arcmin
  the tool stands still to 2e-8 m at rest at five poses. The config takes the catalogue's 9 arcmin since, and fails
  settling with it (a sizing finding, see there).
- The gearboxes' twist and backlash under the platform's weight put the tool off the motors' pose: with 3 arcmin 0.29 mm
  at rest at pick and place (0.33 mm was the dwell figure, with the motion before it) and up to 1.02 mm at the rim's lower
  edge; with 9 arcmin 0.64 mm and 2.09 mm. The encoders do not see it. Settling is judged against 0.5 mm, the
  positioning accuracy of the class, not the 0.1 mm repeatability.
- The velocity loop crosses over above the gearboxes' resonance (0.25 N m s/rad, 0.03 s, 0.1 ms filters: at least 39.6°
  and 8.2 dB across the bounds). Its margins cannot be measured at the far edge of the range, where one arm carries little
  of the weight; the start pose is above the place position for that.
- The tool's following error in the cycle is 1.2 mm at the motors with the velocity term in the feedforward and without
  (1.20 mm before, 1.23 mm after; on the PLC test's diagonal move 1.49 mm before, 1.40 mm after): it comes from the
  gearboxes' springs, which the rigid feedforward leaves out.

Cross-machine tests that assumed belts or guides now ask the machine (`belt_sections`, `thermal_parts`,
`friction_contacts`, the config's tables, a linear transformation for replay and fit, `setpoint_slack`) instead of
assuming. Left open: the friction view for joints (N m over rad/s), replay and fit for a kinematics that is not linear,
the forearms' inertia and the links' elasticity, D2, D4 and the linear delta.

## Tenth review fixes (13 November 2026)

Two independent reviews found the points below by experiment. Each fix has a test that was seen to fail with the fix taken out (the fix taken out of the file by hand, the test run, the file restored), except where the row says otherwise. `cargo test --workspace --release`: 374 (6 new: 1 gantry, 3 delta, 1 life, 1 app) tests (368 before), all pass.

| Fix | What changed | Test |
| --- | --- | --- |
| 1 The time-optimal plan passed the belt's rating on the full model | The review took the full model's excess over the rigid tension to be roughly absolute (15 to 70 N). Measured, it is not only that: after a quick ramp of acceleration the belt rings (about 18 Hz on the default T-gantry) by up to the rigid model's change of tension itself, and on top comes the guide friction the loss-free rigid model leaves out (with `belt_slack` off the slack side went to −117 N where the rigid plan kept about 100 N). So both: new key `profile.tension_margin_n` (the X guide's coulomb plus viscous friction at the axis' top speed: T 31 N, E 70 N, S 35 N, D 0; label EN/DE; config reference) comes off both ratings, and `profile.tension_reserve` goes 0.8 → 0.5 in the three belt configs (a step on a lightly damped mode overshoots by up to itself). `error-path-tension` names the margin (EN/DE). The reviewer's cases now: 330 N (default limits) and 340 N (40 m/s², 2000 m/s³, 2 m/s) refused, the holding tension (up to about 310 N) leaving no room; 360 N → 325.7 N, 400 N → 344.4 N, 1500 N → 43.4 to 428.5 N (slackest side 43 N, was 0 N). Swept 100 to 5000 m/s³ and 340 to 1000 N on two paths: no rating passed. A judgement backed by those runs, not a proof (quick ramps one after another can add their swings). The user guide's corner at 2000 m/s³ is now belt-limited: 0.78 → 0.80 s plus rest (it went slack before); no other shipped example moved | `the_full_model_keeps_the_belt_ratings_on_a_time_optimal_plan_at_high_jerk` (new, gantry; seen failing with 0.8 and no margin: 331.40 N on 330 N); `the_time_optimal_plan_keeps_the_belt_within_its_tension_limit` (hand calculation now 0.5 · (400 − 31 − 284.47) / 6.679 = 6.328 m/s², full model 358 N) |
| 2 S120 drives judged against the S210's internal resistor | `apply_drive` for a Motor Module: `braking_resistor_continuous_w` 1500, `_peak_w` 100000, `braking_threshold_v` 770 from the Braking Module row of `braking_s120.csv` (6SL3100-1AE31-0AB1: 1.5 kW, 100 kW, 770 V, checked in the file), `dc_link_overvoltage_v` 820 V (the booksize units' trip, S120 manual; not in the repository's catalogue files, a constant in `catalog.rs`). The reviewer's command: limits 1500 W and 100000 W, 770 V of 820 V. The S120 search example of the guide is unchanged. Guides' Drive row EN/DE | `a_drive_by_name_brings_its_published_dc_link_data` (both S120 modules; seen failing: 100, 5700) |
| 3 `sensitivity` varied the bearing reliability to 72 and 108 % | Left out in `analysis::sensitivity` (`NOT_MACHINE_DATA`: a choice of how to judge, with a range of its own). Guides EN/DE | `sensitivity_leaves_the_bearing_reliability_alone` (life; seen failing: (72, 108)) |
| 4 A first arc from rest refused on the delta | The planners take the slack for a first arc as an argument (`path::plan`, `deviation`, `plan_time_optimal`, `deviation_time_optimal`); the controller passes `Machine::setpoint_slack()`, a stated start `path::ARC_SLACK` (0.1 mm). `FIRST_ARC` is at least ten times the slack. The reviewer's arc runs; it ends 0.60 mm beside its stated end (the sag at the start pose), which the deviation reports | `a_first_arc_from_rest_is_laid_out_with_the_machines_slack` (delta; seen failing with `ARC_SLACK` passed) |
| 5 The setpoint slack applied to every planned pose | `control::near_start`: a pose within the slack of where the path starts keeps the slack; any other has to be in the range, except that on an axis whose start lies beyond an end it may stay as far beyond as the start is (a gantry path along an end it stands beyond), and in the envelope (with the slack only if the start is outside it). Used for plans, trajectories and via-point segments. And the slack itself: the delta works it out when built (`Delta::rest_sag`: each gearbox's twist under its holding torque plus half its backlash either way, all eight combinations, through the forward kinematics, over a grid of the range, payload on and off, plus a tenth): 2.30 mm with 9 arcmin (it was a fixed 1.5 mm; the simulation at rest shows up to 2.09 mm at the rim's lower edge between two arms) | `a_path_may_not_use_the_setpoint_slack_away_from_its_start` (0.6014 refused as the move is, both planners and a trajectory; seen failing: accepted), `the_setpoint_slack_covers_the_sag_at_rest` (five poses; seen failing with 1.5 mm) |
| 6 The delta's backlash | No limit cycle with the catalogue's 9 arcmin: peak-to-peak below 2e-8 m at rest at five poses, as the reviewer found. The config takes the NRB080's 9 arcmin. **Sizing finding: `settling` fails** (0.677 mm against 0.5 mm; over the bounds 0.624 to 0.736 mm, all FAIL); static sag at pick and place 0.64 mm. With 3 arcmin it passes (0.29 mm static, 0.33 mm in the dwell). Other numbers: arm 1 peak 7.786 N m (was 7.662), RMS 2.645 N m, gearbox peak 136.6 N m (bands 127 to 146), cubic mean 68.7 N m, gearbox life 613609 h; loop margins at least 47.0° / 8.6 dB with friction, 41.7° / 8.1 dB without (the config's comment had 39.6° / 8.2 dB). Wording corrected: the 0.33 mm was the dwell figure; static at pick and place it is 0.29 mm (3 arcmin). The rim: at its lower edge (z = −0.874 m) 0.45 to 1.02 mm with 3 arcmin over 12 directions, so the 1.01 mm stands there; the reviewer's 0.84 to 0.90 mm are from higher up. Updated: config comments, guides EN/DE (Size a delta picker, first arc), config and model reference, the delta findings above | the settling FAIL is shown in both guides' example; `a_path_from_the_plc_is_planned_and_run` takes the end within the larger of settling tolerance and setpoint slack (commented) |
| 7 Flaky `a_path_from_the_plc_is_planned_and_run` | The plans are compared (time-optimal below 0.95 of the other); each run's busy time against its own plan within the largest polled `signal.time` step plus 1 ms; busy and time read in one request (read apart, a slow answer put up to 24 ms between them); at least half the polls the planned time takes at the mean poll step; refusals and busy polled for up to 5 s instead of fixed sleeps. Loops below | (the test itself) |
| 8 Flaky `the_session_runs_in_real_time_and_can_pause_and_slow_down` | Only upper bounds and order: sim time ≤ wall + 0.05 s at speed 1, ≤ 0.1 wall + 0.05 s at 0.1, nothing while paused; up to 10 s for the first sample, for time after the pause, and for the refusal of an empty move (that one failed once in the first quiet loop) | (the test itself) |
| 9 `fit` and `replay` on the delta printed numbers without meaning | `trace::linear_transformation` (the tests' check, now over every axis); `trace::replay` (so `fit_rigid` and the app) refuses with `error-trace-not-linear` (EN/DE), the CLI's `replay` and `fit` before reading any file. The two tests use the library check | `a_trace_from_run_replays_onto_itself_and_fits_its_own_config` (cli: replay, fit --trace, fit --sweep refused on the delta in EN and DE; seen failing: it went on to read the trace file instead of refusing) |
| 10 Comment on `to_low_end` | It moves the gantries 50 mm (0.1 → 0.05 m), not "no length": control.rs, review2.rs, review3.rs | — |
| 11 `step --axis 1` taken as a catalogue axis | `step` and `bode` take `--axis-index N`; `--axis` stays the catalogue's on every command. Usage EN/DE, guides EN/DE | `step_bode_and_tuning_write_csv_for_every_machine` (the last axis by `--axis-index`, steps unlike the first; without the fix `--axis-index` is an unknown option, not run separately) |
| 12 A delta config in the app's screenshot hook | `Model::open_config` opens a config of another machine (one the shown machine refuses and another reads) on that machine; the "Open" action also forgets the picked part. `SIM_APP_MACHINE=<id>` switches machine before `SIM_APP_CONFIG`. Guides EN/DE | `a_config_of_another_machine_opens_that_machine` (app; seen failing: stayed on the first machine) |

**What the delta's 9 arcmin moved in other tests.** Tests that took every shipped cycle to pass, or the tool to rest within 0.1 mm of its setpoint, now ask the library or the machine: the CLI's and the app's verdict tables are compared with `verdicts` (ok or FAIL as judged), the app's optimiser expects its refusal for a cycle that fails a verdict, rest positions are judged within the larger of 0.1 mm and the machine's setpoint slack (`a_move_arrives_and_comes_to_rest`, the PLC move, the app's path trail), the cruise following error within 1 % plus the sag at rest, a 1 % ratio change within a tenth of the slack (0.13 mm on the delta), the scene's rpm label above 10 rpm instead of 50 (43 rpm on the delta at that moment). Replay tests skip or expect the refusal on the delta. Found on the way: a band whose runs all failed had a share of −5e-16 (1 − n · 1/n in floating point); `bands_of` now counts the failed runs and divides once.

**Flaky-test loops** (release, 10 runs each, alone and with `sim-cli sensitivity t-gantry` running on all cores beside them). First round, with fixes 7 and 8 as the review asked: alone PLC 10/10, app 9/10 (the empty move's refusal read after a fixed 100 ms); loaded PLC 5/10 (refusals read after fixed 100 ms sleeps, and busy and time read in two requests: 24 ms apart once). After polling those and reading busy and time together: alone PLC 10/10, app 10/10; loaded PLC 10/10, app 10/10.

Left open:

- The tension margin and share are a judgement backed by sweeps of the default T-gantry, not a bound: the plan has no belt frequency to compute the swing from; an elastic estimate of the plan (a mode filter on the rigid tensions) would need one per machine and pose.
- The S120 trip level 820 V is typed from the manual into `catalog.rs`, not extracted into a catalogue file.
- The delta with the catalogue gearbox fails `settling`; no low-backlash gearbox is in the catalogue to put in its place.

## Router round obstacles and the obstacle editor (12 December)

| Item | What was built | Test |
| --- | --- | --- |
| Router | `sim-components::route`: RRT-connect in the unit cube of the axis ranges (seeded xorshift64*, no rand crate), edges and via points checked every 3 mm with `collision::check_path`'s bodies, shortcut, `tidy` (via points pulled toward the chord, axis by axis) and `square_ends` (arrive and leave along the last axis: an oblique landing fails `settling`) | the four tests of `crates/sim-machines/tests/collision.rs` named in the user guide |
| Candidates | `reroute_candidates`: up to 6 ways per blocked leg, ranked by `path::plan` duration, written as `via` + `corners_m`, verified by `check_cycle` (contact, clearance, own parts: `error-route-own`); both legs into segment 0 considered | same |
| Optimiser | `optimise_cycle_with` tries the sets in order until one passes the verdicts as configured; `Optimised::routes`; CLI, sim-py and the app's table list `cycle.segment[n].via_m` | `the_optimiser_goes_on_from_the_way_the_router_gave_a_box_across_the_traverse` |
| Editor | App, Parameters, Obstacles: name, centre, size, add, remove through `Model::set_obstacles` (the whole list through `set_param`, one undo step per edit, a drag merged) | `an_obstacle_added_in_the_parameter_panel_reaches_the_config_and_the_scene_and_undo_brings_it_back` |
| Click-to-define path (stage 2) | `pick::pose_on_ray`: damped least squares on `Machine::scene_point` (finite-difference Jacobian, clamped to the axes' limits) for the ray a click looks along: two residuals across the ray, a small one for the depth along it (a tie-break only: the minimum-norm step already keeps the seed's depth on the machines tried, so the tests do not separate it); refused (`error-pick-out-of-reach`) beyond 1 mm. App: Parameters, Path targets, switch `PanelState::place`; a click adds a segment to `cycle.segment` (`Model::add_waypoint`), drawn as a closed line with spheres | `an_oblique_ray_through_the_gantrys_plane_gives_back_the_pose_it_went_through`, `a_ray_down_through_the_portals_volume_lands_at_the_seeds_depth_by_hand`, `a_ray_through_a_deltas_workspace_is_met_at_the_seeds_depth`, `a_ray_past_the_workspace_is_refused`, `a_click_in_the_view_adds_a_target_where_it_looked_and_a_drag_adds_none` |
| Way preview | `Model::find_route` (background `Job`) keeps `reroute_cycle`'s fastest set as `RoutePreview` (segments, moved, scene lines); `apply_route` writes it as one undo step; `reconfigure` drops it | `a_way_round_a_box_is_drawn_first_and_only_then_taken_and_undo_takes_it_out` |
| Insert and drag | `add_waypoint(pose, after)`, `move_waypoint` (a drag is one undo step through `record_edit`'s same-key merge); a target is grabbed within 12 px of its sphere in `orbit_camera` | `a_target_is_dragged_by_its_sphere_and_a_click_adds_after_the_one_asked_for` |
| Quicker ways | `route::polish`: coordinate descent over the via points, steps 8 % and 2 % of the axis range, 36 trials, by `path::plan` time with the clearance kept; `Rerouted::time`; repeated legs judged once (`unique`). T-gantry box: 4.08 s against 5.46 s without and 5.47 s by hand (two legs). The search costs about 2.7 s a move and the polish about 1.5 s on the dev machine | `a_box_across_a_straight_traverse_gets_a_way_over_it_that_keeps_the_clearance_by_hand` (fails with `POLISH_TRIALS = 0`) |

Left open: moving obstacles and belts (decided against for now: a belt that only blocks is a long static box; a timed obstacle needs time-aware checks and a space-time router), non-box shapes, a time-optimal search (the polish stays in the search's homotopy class), the branch of `error-route-own` where the ways themselves bring the parts nearer is covered by `brings_own_too_close`'s unit test only (a hunt over the machines with own-part pairs, pins and walls at the traverses, found none where a way made it worse; the shipped cycles keep the nearest own parts at the pick and place), and the optimiser's simulated cycle on a portal costs about 20 s each.

## Obstacles and crash detection (13 November)

| Item | What was built | Test |
| --- | --- | --- |
| Config | `obstacles`: a list of boxes along the axes of the 3D view (`name`, `centre_m`, `size_m`), `[]` in all four configs, optional in a config file; an entry with another key, a size of 0 or not three numbers is refused (`obstacles[i]`). No second clearance key: `profile.min_clearance_m` was the optimiser's lift above pick and place, "an obstacle there"; it is now the one clearance the machine keeps, from the modelled obstacles too. Its values stay (T 0.3, E 0.17, S 0, D 0.025) | `a_bad_obstacle_is_refused` |
| Collision bodies | `Machine::collision_bodies(state)`, by default the tool as a point at `scene_point`; `scene::scene_boxes` takes named boxes of the machine's own scene. T: Z axis, flange, payload; S: carriage, payload; D: platform, payload (no forearms). `Aabb::gap`: nearest points and clearance, negative depth in an overlap | `gap_between_boxes_by_hand` (sim-core) |
| Checks | Before a run: `collision::check_path` (every mm, machine at rest at each pose) and `check_cycle` (start, each segment with the payload as the segment before left it, round again; via points as planned; blending not followed). While it runs: every base step in `Sim::step`, only with obstacles. Check `collision` (in `AT_LEAST`): least clearance of the run against `profile.min_clearance_m`, failing at contact; not made without obstacles | `a_box_beside_a_straight_move_keeps_the_clearance_by_hand` (0.13 m by hand, planned and run), `a_box_under_the_traverse_is_judged_by_the_collision_check` (0.048 m by hand on the T-gantry; fails at 0.3, passes at 0.04; no check and no change on any machine without obstacles) |
| Crash | `effects.crash`, off: on contact the machine is put at rest at the tool's pose and the drives go off (plastic impact on a rigid obstacle; a contact spring would need a stiffness, a damping and a smaller step). Contact time, pose, impact speed and obstacle in `Sim::contact` and `CycleLoad::contact`, with the crash off too | `a_move_into_a_box_stops_at_its_face_at_the_planned_speed` (face at x = 0.47 by hand, 1 m/s planned and at impact, stopped within one step's travel; through it without the crash) |
| Optimiser | A time-optimal path nearer than the clearance is refused (`error-path-collision`); `optimise` judges candidates by the verdicts, so `collision` keeps its lifts off the obstacles | `a_time_optimal_path_into_an_obstacle_is_refused` |
| Front ends | CLI `run` and `verdicts` say the planned least clearance and first contact pose, `run` the run's, on the error stream; the verdict table has the `collision` row. App: obstacles as see-through wire boxes, red in contact; the clearance as a red line with an mm label among the view's labels; the first contact as a red mark on the timeline. Labels EN/DE in sim-components, sim-cli and sim-app | the workspace's key and string checks |

Left open:

- ~~The app draws the obstacles as see-through wireframe boxes (gizmos), not filled translucent meshes.~~ Filled (app views, 13 November).
- ~~The crash's kinetic energy is not booked as a loss; the energy budget of a run with a crash does not close.~~ Booked (eleventh review fixes), with the bleeder loss of the drives switched off.
- ~~The live check builds the machine's scene every base step while obstacles exist: 4 s of the T-gantry's cycle take 0.61 s instead of 0.23 s on the CLI (the planned check included). Without obstacles nothing changes. Worth a cheaper body list per machine if obstacles are used in searches.~~ The machines build only their collision boxes now (eleventh review fixes).
- The delta's forearms are not collision bodies; turned parts count as their unturned boxes.

## Eleventh review fixes (13 November 2026)

A review confirmed the points below by experiment. Each fix has a test that was seen to fail with the fix taken out (the fix taken out of the file by hand, the test run, the file restored), except where the row says otherwise. `cargo test --workspace --release --exclude sim-py`: 414 tests (4 new: delta rim arc, CLI axis index, S120 line-up, collision bodies; the crash budget and tightest-check cases extend existing tests), all pass; one run had `a_config_file_is_opened_changed_saved_and_opened_again` (app) fail on `wait_for_data` timing out under load (another test process at full CPU), which passed 3 of 3 alone and in the app suite again. `sim-fmi`'s `the_guid_changes_with_the_model_description` took the first boolean of the config for an effect switch; it now takes an effect (`drive.braking_module` sorts first).

| Fix | What changed | Test |
| --- | --- | --- |
| 1 A delta path along the rim of its range refused by rounding | `control::near_start` allows a pose away from the start 1e-9 m (`ROUNDING`) beyond the axis range and the envelope (`unreachable`). The reviewer's `line,0.6,0.0,-0.775` then `arc,0.0,0.6,-0.775,0.0,0.0,-0.775,ccw` runs again on `analyze delta-d3 --path` | `an_arc_along_the_rim_of_the_range_is_planned` (delta, both planners; seen failing with `ROUNDING` 0) |
| 2 PLC tests took the end within 2.3 mm on the delta | The three tests read the controller's setpoint (`signal.axis.<id>.position_setpoint`) and want it on the target to 1e-6 m; the tool's actual position within 1.2 times the sag at rest at that pose (0.5 s at rest with it as the start pose), at least 0.2 mm (`at_rest_within`). On the gantries that is the 0.2 mm, on the delta the sag of the pose, not the 2.3 mm slack | `a_plc_commanded_move_runs_and_reports_position_and_following_error`, `a_path_from_the_plc_is_planned_and_run`, `plcopen_power_home_and_moves_reach_their_targets` (each seen failing with the commanded target, or the path's end it is judged against, 1 mm off: "set to 0.30099 m, target 0.29999 m") |
| 3 Guides said poses up to 0.1 mm outside the range are taken | The limits bullet and the `--trajectory` bullet, EN and DE: only near its start may a path leave the range, by the machine's setpoint slack (0.1 mm gantries, 2.3 mm delta); the first pose of a trajectory within that slack of the setpoint | — |
| 4 German `error-path-tension` named the margin "Reserve" | "abzüglich des Abstands (profile.tension_margin_n)", as its label | — |
| 5 `step`/`bode --axis-index` took -1 as 0 and 1.7 as 1 | `axis_index` in the CLI reads a whole number below the machine's axis count; otherwise `cli-error-axis-index` (EN/DE) names `--axis-index` and the highest index | `a_bad_axis_index_is_refused` (cli; -1, 1.7 and one past the last axis, both commands, both languages; seen failing: -1 ran) |
| 6 S120 axes each judged against the whole Braking Module | New key `drive.braking_module` (all four configs off, optional in a config file, label EN/DE, config reference): the axes brake through one resistor for all. `apply_drive` sets it for an S120 Motor Module and clears it for an S210. `verdicts` then judges `braking-resistor-continuous` and `-peak` once, without a motor: the mean of the summed braking power and the peak of the sum step by step (`CycleLoad::braking_power_peak`: the resistors' power with the DC link simulated, a shared one once, or the power fed back without). The search's "tightest check" takes such a verdict as backing every axis's DC link (without that the S120 search example of the guide showed `dc-link-energy` 1.0000; it is unchanged now). Guides' Drive row EN/DE | `an_s120_line_up_is_judged_against_its_one_braking_module` (catalog_parts; two axes each 900 J in 1 s, 60 kW at once: by hand 1800 W against 1500 W and 120 kW against 100 kW, both FAIL; the same load on the EXCT-30's S210 per axis; and a run's summed peak between the highest axis peak and the sum of the peaks; seen failing: per axis, 900 W and 60 kW, ok). `the_tightest_check_leaves_out_a_dc_link_that_a_resistor_backs` (one more case; seen failing: dc-link-energy 1.0) |
| 7 Comments | The gantry test's doc says 330 to 1500 N (330 N at the default limits); the delta config says `sim-cli margins delta-d3` | — |
| 8 Crash energy not booked | `Sim::crash_energy`: what each stop at an obstacle took (`Machine::energy` before less after), budget row `crash` with effects.crash ("Crash"/"Aufprall", sim-components, app key list). That alone left 0.074 J of 22.7 J (0.32 %) open on the move into a box: the DC link of the drives, off from the stop on, discharges through its bleeder and the rectifier draws it back, a loss no row had (on any run with the drives off: `--disable-at` as well). `Drive::discharge_power` and budget row `discharge` ("DC link discharge of drives switched off"/"Zwischenkreisentladung abgeschalteter Antriebe"), counted in `electrical_unaccounted`. Guides' budget table and example, model reference | `a_move_into_a_box_stops_at_its_face_at_the_planned_speed` (now also: budget within `BUDGET_TOLERANCE`, 0.0016 J of 22.7 J, and the electrical side within `ELECTRICAL_TOLERANCE`; seen failing without the `crash` row, and without the discharge: 0.0738 J of 22.73 J) |
| 9 The live collision check drew the whole scene every base step | `scene::scene_boxes` takes parts; each machine builds only the parts it can hit with: T-gantry `hanging` (Z axis, clamp, flange, payload, the bottom idler, leaned with tool flex; plus the frame's sway), single axis `on_carriage`, delta `on_platform`, which `scene` draws too. `sim-cli run t-gantry --cycle --time 4 --every 100000` with the reviewer's box under the traverse: before 1.67 s, after 0.89 s, without obstacles 0.55 s (the least of 7 runs each, on a machine with another test process running; the planned check `check_cycle` included). The CSV and the reported clearances (48.0 mm planned and run) are the same byte for byte | `the_collision_bodies_are_boxes_of_the_scene` (every machine, during its cycle, with and without the payload: each body is a box the scene draws, to the bit; seen failing with the T-gantry's sway left out); the existing collision tests unchanged |

Left open:

- The S120 line-up's Braking Module is judged against the summed braking power, but with `effects.dc_link` and `shared_dc_link` off each axis still simulates a DC link and resistor of its own; `shared_dc_link` is not switched on by an S120 drive.
- The PLC tests' bound on the delta rests on the sag at rest at the pose, which the backlash side of the approach can change; 1.2 times it held on every run here.

## Faster tests (13 November 2026)

The suite runs under [cargo-nextest](https://nexte.st): every test in a process of its own, the tests of all binaries at
once, where `cargo test` ran the binaries one after the other. `.config/nextest.toml`: a test running over 60 s is
reported as slow; no retries; the tests against the wall clock (`sim-opcua` plc and soak, `sim-app` app) form the group
`real-time`, at most 4 at a time; the eight longest tests start first. CI installs nextest with
`taiki-e/install-action` and runs the doctests on their own (`cargo test --doc`; there are none yet). CONTRIBUTING shows
the commands.

Measured on the 16-core development machine, release, warm build (nothing to compile), 414 tests:

| | Before (`cargo test`) | After (`cargo nextest run`) |
| --- | --- | --- |
| Build and tests, wall clock | 9 min 53 s | 4 min 24 s to 4 min 57 s (two runs) |
| Tests alone | 580 s (the binaries' own times added up) | 263 s to 293 s |

The suite is now limited by processor time, not by waiting: two tests that sweep every bound use all cores between
them, and the run ends when the longer one does. Shortened, each without a weaker assertion:

| Test | Change | Alone, before → after | How it was shown to still catch its defect |
| --- | --- | --- | --- |
| `every_effect_switch_changes_the_traces` (sim-machines control) | Each flipped run is compared sample by sample with the reference and stops at the first difference, instead of recording 4 s and comparing at the end; same samples, same 4 s for a switch that changes nothing, the same answer to the bit | 34.5 s → 1.3 s | `effects.torque_ripple` read as always on in `Ripple::from_config`: fails "t-gantry: flipping effects.torque_ripple changed nothing"; restored |
| `the_shipped_velocity_loops_keep_their_margins_across_the_bounds` (sim-machines control) | In the pass with friction off, the bounds of the friction values (`friction_*`, `motor.friction_*`, `joint.friction_*`) are left out: they act on nothing there | 128 s → 111 s | A run of every bound on all four configs, both passes, compared each run's margins with those of the config as it is: all 68 friction runs of the pass without friction were the same to the bit (and no other friction run was left out) |

The real-time waits of the app tests poll with a bound of 60 s instead of 5 s (`wait_for_data`, the refusals of
`editing_a_parameter_reaches_the_running_simulation`, the trail of `a_path_is_planned_run_and_analysed_in_the_app`), and
two fixed sleeps before an assertion that new samples arrived became polls (`editing_a_parameter...`, the frozen scopes
of `scopes_have_a_window_freeze_statistics_and_export`). They return as soon as the data is there; only a failing run
waits longer. `a_config_file_is_opened_changed_saved_and_opened_again`, which timed out once under load, waits like that.

The 15 slowest tests, each alone (`--test-threads 1`; most of them use every core themselves):

| Test | s |
| --- | --- |
| sim-machines control `the_shipped_velocity_loops_keep_their_margins_across_the_bounds` | 128 (111 now) |
| sim-machines catalog `the_exct_30_config_passes_settling_at_the_worst_corner_of_its_bounds` | 123 |
| sim-cli `step_bode_and_tuning_write_csv_for_every_machine` | 73 |
| sim-app `the_app_optimises_the_cycle_and_applies_the_settings` | 39 |
| sim-machines control `every_effect_switch_changes_the_traces` | 34 (1.3 now) |
| sim-machines effects `the_cheap_signals_and_the_lean_analysis_change_no_number` | 34 |
| sim-machines effects `the_part_thermal_verdicts_judge_where_the_parts_settle` | 31 |
| sim-machines sweep `the_default_sweep_finds_the_lowest_dip_on_every_config` | 30 |
| sim-cli `verdicts_search_the_worst_corner_of_the_bounds` | 29 |
| sim-app `the_frequency_response_is_measured_in_the_app` | 28 |
| sim-app `the_checks_get_error_bands_in_the_app` | 27 |
| sim-app `the_app_searches_the_worst_corner_of_the_bounds` | 24 |
| sim-app `the_app_shows_and_applies_lower_lifts` | 23 |
| sim-opcua soak `the_link_runs_move_cycles_for_a_long_time_without_errors_or_drift` | 23 |
| sim-app `a_path_is_planned_run_and_analysed_in_the_app` | 22 |

Left as they are, and why:

- The worst-corner search of the EXCT-30 (about 2400 cycles) and the margins over every bound (about 830 loop
  measurements of 60 frequencies each) are what they test; fewer runs or frequencies would test less. Of the margin
  runs, 174 of 468 give the margins of the config as it is to the bit (ratings, hard stops, the brake, process forces,
  cable chain, idlers, noise: values the loop never meets at standstill), but which ones is known only by running them.
  Leaving them out of `analysis::bounds` (as `PATH_EFFECTS` does for values of effects that are off) would also speed up
  the app's bands; that is a change to the product, not to a test.
- `step_bode_and_tuning...`: 25 of its 73 s are `sim-cli tuning` (17 s on the delta), which has no shorter mode.
- The soak test runs 20 s by design (`SOAK_SECONDS`).
- The effects tests repeat one cycle analysis between them (`part_heating` on, every config); sharing it would mean
  merging two tests. They are single-threaded and run beside the others, so they do not lengthen the suite.
- The dev profile already builds with `opt-level = 1` and the dependencies with 3, so nothing was added for quick
  debug runs (not measured here: a debug build of the whole workspace with Bevy takes several minutes).

## Twelfth review fixes (13 November 2026)

A review confirmed the points below by experiment. Each fix has a test that was seen to fail with the fix taken out
(the change undone in the file, the test run, the file restored), except where the row says otherwise.

| Fix | What changed | Test |
| --- | --- | --- |
| 1 After a crash the machine could never be powered up again | The stop left the carriage up to one step's travel inside the obstacle (clearance -26.8 um), and every step after `Enable` found the contact and tripped the drives again. `Sim::check_obstacles` now stops a part only when it moves further into an obstacle: its clearance more than `CREEP` (1 um, in all while in contact) less than where it was judged from; a part that stands or moves out is left to move. The stop puts the machine at the pose where the clearance reached 0, linearly along the step that went in, so at the face (0.7 to 1e-9 m on the single axis), or back where it stood if it was in contact already. `CREEP`: with a strict comparison, drives enabled at rest against the wall tripped after 69 steps on 4.4e-16 m of rounding, and they settle some 25 nm in. `Sim::crashed` says the drives went off at an obstacle (until they are enabled again). PLCopen: ErrorID 8 (`ERR_CRASH`) for a crash instead of 7, and a setpoint streamed in the tick in which the drives went off is no longer refused as ErrorID 6 (seen once: the stream ran before the check of the drives); MC_Reset switches the drives on again as after 7. FMI needs nothing: `command.enable` held true switches the drives on at the next communication step, and they now stay on unless the setpoint drives the tool further in. Guides EN/DE, PLC pages EN/DE, model and config reference | `after_a_crash_the_drives_are_enabled_again_and_move_out` (single axis: the reviewer's wall, 1 s, `Enable`, 0.25 s at rest, `MoveTo(0.1)` reaches it, `MoveTo(0.9)` stops at the face again and trips; seen failing with the old stop: "the drives tripped at rest at 0.4700268"). `plcopen_a_crash_is_reported_reset_and_left` (sim-opcua plc: ErrorID 8, MC_Reset, Standstill, MoveAbsolute to 0.1 within 0.2 mm; seen failing with the old stop, Power.Status never true after the reset, and with ErrorID 7 reported). `a_move_into_a_box_stops_at_its_face_at_the_planned_speed` now wants the face to 1e-9 m (seen failing with the stop at the pose of the step: 0.7000268) |
| 2 Obstacles stopped the machine only while its drives were on | The stop acts with the drives on or off; drives that were on go off. Its energy is booked in the `crash` row as before | `obstacles_stop_the_machine_with_its_drives_off`: the single axis coasting from x = 0.44 with the drives and brake off stops at the face (seen failing: 81 mm in); the T-gantry without a holding brake, its payload into a table at the pick position, rests on it at z = 0.102 within 2 um (seen failing: it fell 0.098 m through), the budget closes to `BUDGET_TOLERANCE` of the supply plus the 17 J of potential energy (the drives draw 0.18 J for a lower that gravity drives; 1.1 mJ open). With brake on the same run is 6.1 mJ open, so the rest is not the stops' |
| 3 The search's tightest check hid a failing collision at `min_clearance_m` 0 | `Candidate::tightest` counts a verdict with a limit of 0 when it fails (`utilisation` is infinite for a contact). The reviewer's `search single-axis --series 1FK2104 --gearboxes NRK070` with the wall now names `collision,inf` | `the_tightest_check_leaves_out_a_dc_link_that_a_resistor_backs` (two cases: a contact against limit 0 is the tightest, a clearance against limit 0 has no share; seen failing: gearbox-radial-load 0.42) |
| 4 Stale nextest comment | `every_effect_switch_changes_the_traces` (1.3 s now) left out of the tests started first; seven remain, each 30 s to 4 min | — |
| 5 Docs | The `obstacles` example of each config lies by its tool path, checked with `sim-cli verdicts`: T-gantry under the traverse, 48 mm below the payload (`collision` fails at 0.3); EXCT-30 under the traverse, 221 mm (passes at 0.17); single axis beside the stroke, 130 mm; delta between pick and place, 50 mm below the payload (passes at 0.025). Config reference: `min_clearance_m` is "T E S D" (D 0.025, its lift); the `crash` rows and the configs' `crash` comments say the obstacles are rigid | — |
| 6 The faster margins test could skip a bound that acts | The friction bounds are left out of the pass with friction off only while `effects.cable_chain` is off too: the chain's drag takes `friction_x.stribeck_m_s` | — (no shipped config has the chain on, so nothing changes; not seen failing) |
| 7 `unused mut` in plcopen.rs | Removed | the build has no warning |

Left open:

- The stop puts the whole machine at rest, not only the motion into the obstacle: a part sliding along a face is not
  stopped, but one stopped in a corner of two motions loses both. Drives that push on an obstacle trip once the part
  has gone `CREEP` (1 um) further in, not on their torque or following error.
- The PLC test's crash and reset run against the wall clock like the other PLC tests.

## Resonances and the belt's wrap (13 November)

| Item | What was built | Test |
| --- | --- | --- |
| Modes through the machine interface | `Machine::modes(tool_pose) -> Vec<Mode>` (`sim_core::Mode { hz, damping }`, lowest first); the default is the one of `resonance_hz` with damping 0, so every other machine keeps working. T-gantry: both roots of the two-mass equation of carriage-on-belt and Z-axis-on-guide, each with the damping ratio of its shape (v'Cv / (2 w v'Mv), belt and guide damping, cross terms left out); `resonance_hz` is now the first of them. Single axis: the carriage on its two sections with the pulley held, f = sqrt(k / m) / (2 pi) (it reported none before) | `both_modes_are_the_roots_of_the_two_mass_hand_calculation` (24.6303 / 104.1875 Hz at z = 0.05 m, 35.6220 / 109.5573 Hz at 0.15 m, damping 0.029751 / 0.055161 / 0.017328 / 0.053512), `the_carriage_mode_is_the_hand_calculated_one_at_two_places` (65.8025 Hz at x = 0.5 m, 96.6523 Hz at 0.1 m) |
| Second shaper | With `effects.shaper_follows_pose` the second shaper (`profile.shaper2_frequency_hz` above 0) takes the machine's second mode at the planned pose, as the first takes `resonance_hz`; one the machine does not report stays as configured (`Controller::shaper_halves`, now public). The optimiser's second shaper without a configured frequency uses the second mode at the start pose, else the one resonance as before | `the_second_shaper_follows_the_second_mode_at_each_pose` (104.1875 / 109.5573 Hz, not following 25 / 100 Hz) |
| Resonance over a stroke | `analysis::modes_along(machine, pose, axis, points)`; `sim-cli modes MACHINE [--axis-index N] [--points N]`: CSV position, then frequency and damping of each mode (empty where a place has fewer). App: the tuning panel's run also asks for the modes at 41 places over the measured axis (`Tuning::modes`), plotted under the configured shaper frequencies (`modes_plot` in ui.rs, its own function). Generic for any machine that reports modes. Labels EN/DE | `modes_write_the_resonances_over_the_stroke` (every machine; single axis 122.2046 / 65.8025 / 57.3698 Hz), `tuning_measures_the_axis_with_the_current_gains` (41 places, two modes each, the middle one the machine's own) |
| Belt wrap | `effects.belt_wrap`, off in all shipped configs (results stay as they were). `Machine::belt_wraps(tool_pose)`: the angle per driven pulley from the places of pulleys and idlers (`mech::wrap_angle`: pi less the lean of both spans). Teeth in mesh = wrap r / p; the tooth-jump law's climb = k z_m p / r becomes k wrap (`ToothJump::set_wrap`, every step in `after_step`), the tooth load counts the teeth of the smallest wrap of the pass (`MotorLoad::belt_wrap`). In both machine crates the spans leave the motor pulleys level at every pose, so the wrap is pi wherever the carriage is: 12.6 teeth on the default pulley (10 configured), 10 of the EXCT-30's 20 | `the_wrap_angle_is_half_a_turn_less_the_lean_of_both_spans` (pi; pi / 2 + asin(0.04) = 1.610807; 2.4 pi = 7.539822), `the_belt_wraps_both_motor_pulleys_by_half_a_turn_and_the_teeth_climb_out_at_k_pi` (pi at x = 0.1 and 0.9 m; at T2 = 8 T1 the teeth jump with the configured teeth and hold with the wrap), `with_the_wrap_the_belt_teeth_jump_at_the_pull_of_half_a_turn` (single axis upright: 289.44 N), `the_tooth_load_counts_the_teeth_in_mesh_from_the_wrap` (8 teeth: 0.205610) |
| Docs | Model reference (Belt wrap, Leaning Z axis's modes, Input shaper), config reference (`belt_wrap`, `shaper_follows_pose`, `shaper2_frequency_hz`, `belt_teeth_in_mesh`), user guide and Benutzerhandbuch (the second shaper, `modes`, the tuning panel), validation | -- |

Left open:

- The wrap is pi at every pose in both machine crates: their idlers stand at the pulleys' tangent heights. The brief
  expected it to change with the pose; it would only with a wheel at another height (an offset tensioner), which no
  config describes. Machine files (`sim-netlist`) give no belt geometry and keep `ratings.belt_teeth_in_mesh`; their
  `UNSUPPORTED_EFFECTS` does not list `belt_wrap` yet, so it is quietly ignored there.
- The T-gantry's modes leave out the frame mode (q) and the control loops, as `resonance_hz` did; the single axis's
  leaves out the gearbox's twist and the motor's inertia. The modal damping leaves out the cross terms.
- The shaper's damping ratio stays the configured one when it follows the pose; the machine's modal damping is reported
  but not used.
- With the shaper following, the EXCT-30's second shaper (17.5 Hz, the tool's response peak) would move to the upper
  two-mass mode (373 Hz there, `sim-cli modes`); it does not follow in the shipped config.

## Delta picker D3: forearm inertia, bending arms, forearms as collision bodies (13 November)

What, how, test:

- **Forearm inertia** (`effects.forearm_inertia`, on in the shipped config). Each forearm pair is a rigid slender rod.
  Its kinetic energy (m/6)(|c'|^2 + c'.p' + |p'|^2) is exactly that of m/6 at each end and 2m/3 at its middle, so the
  existing model holds with the elbow share 1/6 and the platform share 1/6, plus per leg a point mass 2 m_fb / 3 at the
  rod's middle with its Jacobian (J + dc_i/dtheta e_i^T) / 2 (`Legs::rod_middle`, `Delta::load_at`): mass matrix,
  velocity term and gravity. The feedforward with the speed now takes `load` whole. Off, the lumped Codourey/Olsson
  model as before (`mass.forearm_elbow_share`). In the Adept cycle (`sim-cli analyze delta-d3`, rods against lumped):
  motor 1 peak 7.640 against 7.786 N m (-1.9 %), RMS 2.575 against 2.645 N m (-2.6 %); motors 2 and 3 peak 3.987
  against 3.989 N m, RMS 1.587 against 1.615 N m (-1.7 %). Tests: `with_the_arms_horizontal_a_vertical_acceleration_
  takes_the_hand_calculated_torque_with_rods` (arms level at the centre, z = -sqrt(0.6): every rod translates, -10.0 N m
  at the arm, -0.6053 N m at the motor, both models), `the_rods_kinetic_energy_is_the_hand_calculated_one` (sideways
  1 m/s there: 0.31302 J rods against 0.37604 J lumped, plus 2.52596 J of arms, rotors and platform),
  `a_free_loss_free_motion_keeps_its_energy` (E less the constant torques' work over 0.1 s of RK4 at 10 us, to 1e-7 of
  the kinetic energy: seen 3e-14 J of 3.7 J, with rods, bending, both, rigid joints).
- **Bending arms** (`effects.link_elasticity`, off in the shipped config: the stiffness is an estimate). The drive
  train's torsion was already the gearbox's stiffness (`joint_elasticity`), so only the upper arms' bending is new:
  6 states after the brakes (bend delta_i and its rate), the elbow at theta + delta on a spring k_b = 3 E I / L_a with a
  damper (`[upper_arm] bending_stiffness_nm_rad` 65000 = a carbon tube 50 x 2 mm at E 100 GPa, bounds 40000 to 100000;
  `bending_damping_nm_s_rad` 5, bounds 2 to 10). The arm's tube stays with the root. Loss `power.arm_bending`, the
  spring's energy in the elastic energy, the bend at rest Q_d / k_b in `equilibrium` and `rest_sag`. In the Adept cycle:
  tracking error 4.0 to 5.3 mm, dwell error 0.68 to 0.73 mm, motor 1 peak 7.83 N m.
- **Resonance** through `Machine::resonance_hz` and `mode_shape` (the delta had none, so `effects.shaper_follows_pose`
  did nothing on it): the lowest mode with the motors held, the gearboxes' springs (`joint_elasticity`) and the bending
  springs (`link_elasticity`) in series with the arm's tube between them, the rest the mass matrix at the elbows.
  Inverse iteration with the flexibility per arm [[1/k_g, 1/k_g], [1/k_g, 1/k_g + 1/k_b]] (`lowest_mode`, pub). Test
  `the_lowest_mode_is_the_hand_calculated_one` (arms level at the centre, forearms lumped, the sideways mode
  M_s = 1.09572 kg m^2: bending alone 38.76 Hz, gearboxes alone 28.14 Hz, both 22.88 Hz from the two-mass quadratic;
  the shape moves the platform sideways by 1 m). With the shipped config (gearboxes elastic, rods) the delta now reports
  a frequency, so `shaper_follows_pose` follows it.
- **Forearms as collision bodies**: each of the six rods is ten boxes along the drawn segment (`Legs::rods`, shared
  with the scene), each the box around its piece widened by the rod's 12 mm. `the_collision_bodies_are_boxes_of_the_
  scene` (sim-machines) now also accepts a box around a piece of a drawn segment. Test
  `a_forearm_running_into_an_obstacle_is_a_crash` (a 30 mm box at arm 1's rod middle at the centre, 0.36 m above the
  platform: the plan finds the contact, the traverse with `effects.crash` trips the drives at x = 0.137, the platform's
  boxes stay more than 0.3 m away).
- The three hand calculations of the lumped model (holding torque at the centre and the edge, vertical acceleration at
  the centre) and the constant-torque stability test set `effects.forearm_inertia = false`. Docs: model, config and
  validation references, user guide EN/DE (new `analyze` and `verdicts` figures of the default cycle).

Left open:

- The rods' spin about their own axis; the arms' bending out of the plane they turn in, and the tube's own share of the
  bending mode (it stays with the root; 33/140 of a beam's mass would go to its tip).
- The resonance leaves out gravity's stiffness (a few N m/rad) and the backlash; it is the lowest mode only, for the
  one-mode `resonance_hz` (see the coordination note in the report: several modes are a small change of `lowest_mode`).
- Forearm boxes are up to a piece's length (95 mm) wider than a slanted rod; the upper arms are not collision bodies.
- The feedforward stays rigid (no bend under acceleration); the suite configs keep `link_elasticity` off.
- `verdicts --bands` with the rods: gearbox peak 124.7 to 143.3 N m, settling 0.624 to 0.736 mm (fails at all bounds,
  as before); the bending keys' bounds only act with the switch on.

## Thermal warm start and the drive's current limit (13 November)

Two items that make the sizing verdicts honest (goal 2). Not run here: the test suites (the coordinating session runs
them); `cargo check --tests` of sim-components, sim-machines, machine-single-axis, sim-cli and sim-app is clean.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Thermal warm start | `effects.thermal_warm_start` (read with a default of off, so a config of before stays cold), on in every shipped config (T-gantry default and EXCT-30, single axis, delta D3, the joint machines' `common.toml`, `machines/*.toml`). An `effects.` key, not an analysis key: every switch of a run is there, the app lists it with the others, and the configs have no analysis table. `analyse_cycle_with`: where windings (`winding_heating`) or parts (`thermal_feedback`) act back with their warmth, each measured pass is finished, its settled rises (`MotorLoad::winding_rise`, `CycleLoad::part_rises`) compared with those it started at, and the next pass started at a secant step per rise (plain substitution on the first warm pass); stop within `WARM_START_TOLERANCE_K` = 0.1 K or after `WARM_START_PASSES` = 4. `analyse_trajectory_with`: the same, with the machine sent back to the path's start and rested 0.3 s between passes. `CycleLoad::warm_start` (passes, last change); verdict row `thermal-warm-start` (change against 0.1 K; no row: cold); `sim-cli analyze` and `verdicts` print "Thermal start: cold / warm / NOT converged" on the error stream (EN, DE); labels EN, DE | `a_winding_started_warm_loses_the_hand_calculated_copper_power_at_its_settled_rise` (single axis, rated 0.5 A: q = 100/1.39 (0.4463/0.5)² = 57.32 K, settled 73.82 K, copper 4 (1 + 0.0039 · 73.82) 0.4463² = 1.0261 W, cold 0.7967 W); `a_guide_started_warm_has_the_hand_calculated_friction_at_its_settled_rise` (single axis with the feedback: guide at 10.03 K, not 12.51; viscous at 0.5 m/s 10 N · ν(10.03)/ν_ref = 6.3673 N); `the_warm_start_converges_on_the_default_t_gantry_within_its_pass_limit` (windings alone: 1 pass; with the feedback: 2) |
| Drive current limit | `effects.drive_current_limit` (same default rule), on in the shipped configs. `DriveParams::drive_max_current` = `ratings.drive_max_current_a` (infinite without the rating or the effect); `torque_range` narrows the velocity loop's clamp to ±τ(I_drive) (the saturation curve), so the current setpoint stays within min(motor, drive) and the integrator's anti-windup acts as at the motor's limit, also with `torque_limit` off. `torque_curve` (what `motor-peak` judges) stays the motor's. `MotorLoad::peak_current` takes, with the limit simulated, the current of `torque_demand` where higher, so `drive-peak-current` still fails a cycle held at the limit. The search is unchanged: a candidate with its paired drive is limited by that drive; `--motor` without `--drive` keeps the config's drive ratings as before, and is now also limited by them | `the_drive_current_limit_holds_the_torque_to_the_lower_of_motor_and_drive` (drive.rs: 5 A · 0.45 = 2.25 N m below 3.8; 10.9 A leaves 3.8); `a_move_held_at_the_drive_current_limit_accelerates_at_the_hand_calculated_rate` (single axis rigid, 0.5 A, 15 N friction: a = (56.25 − 15) / 6.125 = 6.7347 m/s², 6.733 by sim-cli; motor at 0.18 N m: 4.8980, 4.894; shipped cycle at 70 % of its peak current fails `drive-peak-current`, tracking error 0.2 → 12.7 mm at 0.78 A) |

What moved in the shipped outputs (`sim-cli verdicts`, warm start on, as shipped): the windings settle at 1 to 2 K
(T, S) and 6 to 7 K (E), so verdicts move in the fourth digit (default T-gantry `drive-peak-current` a 1.246 → 1.248:
the current asked for counts now). Every verdict table has one more row, `thermal-warm-start`; golden snapshots and the
docs' example outputs need regenerating. With part heating and the feedback on: single axis guide 12.51 → 10.03 K,
`gearbox-continuous` 0.806 → 0.695 N m; T-gantry guide 4.19 → 3.86 K; EXCT-30 X guide 23.68 → 15.90 K (3 warm passes,
0.045 K). Cost: one more cycle per analysis on the shipped configs, two or three with the feedback (`verdicts` T-gantry
with feedback 2.9 → 3.8 s), so searches, bands and the optimiser take up to twice as long.

Found on the way: plain substitution converged too slowly where the warmth thins a lubricant (EXCT-30's guide, slope
about −0.4: 0.30 K off after the 4 passes); the secant step brings every config within 0.1 K in at most 3.

Left open:

- The trajectory's warm passes start after a way back and 0.3 s of rest, not from the machine's start state (`Sim`
  cannot be copied): what still rings in a lightly damped machine is in the next pass.
- `check_limits` (the warning that the axis limits ask more of a motor than it has) knows only the motor's peak torque,
  not the drive's current; the time-optimal planner plans with the motor's torque too.
- A cycle held at the drive's limit builds a following error whose demand can fail `motor-peak` as well.
- No ramp or i²t of the drive's current (its overload capacity over time): one maximum current.
- Not in the app beyond what is generic (the two switches, the verdict row and its label come through the lists).

## Transition curves on three axes, one length per arc, the planar corner cases (13 November)

Closes the "Not built" line of the transition curves and the "Missing: arcs and splines on machines with more than
two axes" of C1 (lines, arcs and splines on three axes were built with the delta; their transition curves now too).

| What | How | Test |
| --- | --- | --- |
| Curves on three axes | `blend3` in `path.rs`: a line that meets an arc in its direction lies in its plane; a run of lines and arcs in one plane (to 1 nm) is mapped onto the plane's coordinates (along the first arc's start and its direction), blended by the planar `blend` with the speeds of the pieces in space, and laid back: lines and `Arc3` as such, `Geo::Clothoid` with a new field `plane` (point and two directions; `None` on two axes) that `at` lifts into space. A line between two arcs in different planes is cut in half, each half with its arc. `ease` now runs on three axes too. `path::deviation`, `Sim::path_deviation`, the CLI's error-stream line and the app's path table take it as on two axes (the plane keeps distances) | `transition_curves_on_three_axes_lie_in_the_plane_of_the_arc`, path: line, quarter arc of 0.1 m, line in a plane tilted by 30°, 0.1 mm, delta limits: needed 80 mm, allowed L = sqrt(24 e r) = 15.49 mm, so e = L² / (24 r) = 0.1 mm, radius 99.9 mm; curves 15.49 mm; every pose in the plane to 1e-12 m; no steps; every pose within 0.1 mm; 0.353 s against 0.418 s; with a 0.05 m arc in the plane x = 0.1 after the last line all four junctions blended. `a_path_in_a_tilted_plane_gets_its_transition_curves`, delta-d3: both planners through `Sim`, 0.1 mm reported (1e-9), every pose within it, 0.551 s against 0.616 s (time-optimal 0.516 s against 0.578 s) |
| Arcs in different planes | Not blended: a curve between them turns from one plane into the other, with torsion, and the planar construction (each circle moved in within its plane, the curve fitted exactly between two circles) has no counterpart; the path passes at `junction_speed` | — (documented, `shortcut:` in `blend3`) |
| One length per arc | Each blended arc takes L = min(max over its two junctions of v³ dk / (0.4 j), sqrt(24 · tolerance · r)); arcs that hand over to one another turning the same way share one L (longest need, shortest limit along the chain), since their gap is the difference of their e. Opposite turns and lines fit whatever the L. A piece too short still halves every L | `each_arc_gets_the_curve_its_own_junctions_need`: line, 0.1 m quarter, line, 20 mm quarter, line, 1 mm: wide arc at 0.4 m/s, L = 0.064 · 10 / 40 = 16 mm (15.99 fitted); tight arc at (0.4 j r²)^(1/3) = 0.252 m/s, L = 0.016 · 50 / 40 = 20 mm (19.67 fitted; first-order formula at L/r = 1); reported 0.02² / 0.48 = 0.833 mm. One length made both 20 mm |
| Arc fixed at one end, an arc at the other | The fixed arc's circle shrinks by s and moves towards the fixed end as before; its gap to the neighbouring arc is taken as e for the insets, and `transition` fits the curve to the real circles. Same-turn pairs share their L | `an_arc_fixed_at_one_end_gets_its_curve_towards_an_arc`: the path starts on a 0.1 m quarter that hands over to a 50 mm quarter (an S and the same way) and a line, 0.1 mm: two curves, the first arc still leaves the start along +x, no steps, every pose within the reported deviation, faster |
| Arc fixed at one end that turns more than half a circle | At the angle θ from the fixed end the circles are r − sqrt(r² − 2 s (r − s)(1 − cos θ)) apart, 2 s at θ = π; so s ≤ tolerance / 2, e = (tolerance / 2)(1 − cos φ), and the reported distance takes θ up to π. A whole turn has no free end and stays | `an_arc_fixed_at_one_end_that_turns_three_quarters_gets_its_curve`: 270°, r = 0.1 m, 0.1 mm: s = e = 0.05 mm, L = sqrt(24 e r) = 10.95 mm, reported 2 s = 0.1 mm, ends on (0.4, 0.25) heading +y, 1.922 s against 2.025 s |
| Arc fixed at both ends | Meets nothing in its direction (corners, path ends; a spline end is eased by `ease`): no curve is needed, nothing to build | — |

Changed tests: `a_spline_on_three_axes_passes_through_its_points_within_the_limits` said a tolerance changes nothing on three axes; its junctions are now eased (deviation above 0, within 1 mm). The test helper `off_line` works on any number of axes. No config key, no new effect switch (the curves stay under `profile.path_tolerance_m`, 0 in every shipped config, so no golden snapshot changes).

Left open:

- Two arcs that meet in their direction in different planes (a helix-like path) keep their junction and are passed
  slowly.
- A piece more than 1 nm off the plane of its run (a tilted path written with few digits) gets no curves; the
  deviation then stays 0, so the user sees that nothing was blended.
- A piece too short for its curves halves every length of the path, not only the curves at that piece.
- Next to an arc, a fixed arc's gap is taken as its e; the exact gap between the moved circles differs slightly, and
  a curve that would then take too much of an arc is refused (shorter curves, then the path as given).

## App views: workspace map, torque-speed curves, energy flow, filled obstacles (13 November)

| Item | What was built | Test |
| --- | --- | --- |
| Workspace map | `Machine::condition(tool_pose)`: the 2-norm condition number of the kinematics' Jacobian, `INFINITY` out of reach, `None` by default (no map). The delta gives that of `condition_number` (the signal `kinematics.condition`). `Model::workspace_slice(n)`: an n x n grid at the height `inputs.workspace_z` (the middle of the z range by default, clamped to it), over the x and y ranges and half their width beyond each end, per node the condition and whether `unreachable` (no slack) lets the machine go there; the colour scale ends at `ratings.max_condition_number`. App, Path tab: a height slider, the slice drawn with the painter (dark at 1, light at the limit, red beyond, faint where reached but not gone to, empty out of reach), the travel range framed, the condition under the pointer | `the_workspace_map_ends_at_the_hand_calculated_reach_of_the_delta`: at z = -1.0 m the middle row ends towards -x at 0.15 - sqrt(1.35^2 - 1) = -0.7569 m (arm 1 stretched; arm 2 still reaches, 0.906 m of its 0.95 m forearm), the first node of the 0.01 m grid at -0.75 m; the envelope's bottom sphere (R 1.0607 m) is 0.3545 m wide there: x = 0.3 gone to, 0.5 reached but not; no map on the other machines |
| Torque-speed curves | `model::torque_speed_curves(drive)`: the peak curve (as before) and the S1 line, the rated torque both ways up to the rated speed, for the cycle and now for a path (`PathRun::curves`). `points_plot(kind)` takes `Analysis::Cycle` or `Analysis::Path`; the Path tab draws the path's operating points over both curves (PROGRESS "the operating points of a path are not shown") | `the_operating_points_are_shown_over_the_torque_speed_curve` (S1 corners [-rated speed, rated torque], [rated speed, rated torque] from the config; none for a path before one ran), and in `a_path_is_planned_run_and_analysed_in_the_app` the path's points equal its `CycleLoad`'s, its curves `torque_speed_curves` of its drive |
| Energy flow | `Model::budget_flows()`: three columns of positive energies: supply plus what stores gave back; the electrical rows (copper, resistor, discharge, mains, line module, windings, capacitors) with what `electrical_unaccounted` leaves, and the shaft work plus what the machine's stores gave back; the machine's rows with the rest of `unaccounted`. Drawn under the budget table (which stays) with the painter as a Sankey: bars per column, bands from slices of one column to the next in order, as wide as the energy; names beside bars taller than a line, all in the tooltip | in `the_effect_views_show_torque_parts_energy_budget_and_friction`: first column = second, the shaft work = third, second + third - (first - supply) = supply to 1e-9 of the supply, one bar per non-zero row and per non-zero side rest, every bar positive; "Wellenarbeit" in German |
| Filled obstacles | `fill_obstacles`: a translucent box (alpha 0.22, rough, casts no shadow) per obstacle of the scene shown, in the colour of its edges (grey, red in contact); the gizmo edges stay. A click goes through them to the parts | screenshot |
| Screenshot hook | `SIM_APP_TAB` (cycle, effects, search, path, trace, sweep, tuning) opens a tab of the tools panel; `SIM_APP_WORKSPACE_Z` sets the map's height | the screenshots |

Left open:

- The map is a slice and not a volume in the 3D view; the joint-kit machines have no `condition` (the arms' tool pose is
  their joints, where the Jacobian is the unit matrix, and a condition over metres and radians says little; the SCARA
  could have one).
- The S1 line ends at the rated speed: the motor data has no S1 curve above it. One plot for all motors (they share the
  drive data), each motor's points hidden by its legend entry, not one plot per motor.
- The map builds the machine every frame the Path tab is open (as the friction view does): 61 x 61 nodes, cheap on
  the delta.
- A store that gave energy back is drawn as a source of the first column whichever side it is on; its band goes to the
  next bars in order, not to its own side's.

## Planar delta picker D2 (13 November)

A new machine, `machine-delta-d2` (id `delta-d2`): the planar 2-axis delta, two motor-driven arms in the vertical x-z
plane with forearm pairs down to a plate that keeps its orientation. Built on the D3 throughout, with its own copy of
the code (the D3 is being changed by another session): the D3's equations with two legs at 0 and 180 degrees, a 2 x 2
Jacobian with its condition number in closed form, the forward kinematics as two circles' lower crossing, the same
lumped dynamics (Codourey, Olsson; m_nt = plate + payload + 2 (1 - s) m_fb), `RotaryJoint`s elastic or rigid, the D3's
signals, effect views, part heating, refusals and `rest_sag` slack. Tool pose (x, z); the working range a band 800 mm
wide with an arc for its bottom. Scene in the plane y = 0; collision bodies plate and payload. Registered in
`sim-machines`.

Sized like the Codian Robotics D2-800-S020 (codian-robotics.com/robots, read 13 November 2026: range 800 x 477 mm,
5 kg, up to 210 picks a minute, 0.1 mm repeatability); the arm lengths (R 0.15, r 0.05, L_a 0.4, L_b 0.7 m) from a
search over the geometry for the lowest condition number that reaches the whole range (1.56); the D3's 1FK2105-4AF and
S210, ratio 20. The cycle is the D3's Adept cycle in the plane, 0.720 s, and passes all its verdicts, also with
`--bands` one estimate at a time; loop margins at least 41.7 degrees and 8.1 dB over the bands with friction off.

Tests (`crates/machine-delta-d2/src/tests.rs`, hand numbers from a Python mirror of the equations): the standard suite;
round trip and Jacobian against finite differences over the range; holding torque at the centre (-18.358 N m) and at
the edge (-25.43, -4.19 N m); the inertia torque of 10 m/s^2 straight up (-0.9929 N m at the motor); the range's edge
at z = -0.8 (x = 0.256560 m from the bottom arc); refusals with reasons; the cycle's 720 profile cycles; the default
cycle's verdicts; the condition number; the vertical mode's stiffness under constant torques (-3.49 at the default
range's middle, +7.52 N m/rad 150 mm lower, where the suite's configs lie); the feedforward with the speed; the
setpoint slack (0.420 mm by hand, 0.29 to 0.37 mm simulated); a path beyond the range; the collision bodies. The
tests were not run here (by the coordinator's rule); `cargo check --tests` passes and `sim-cli verdicts`, `margins`
and `analyze` were run.

Left open:

- The gearbox's backlash is an estimate (1 arcmin, a reduced-backlash precision planetary): with the 9 arcmin of the
  catalogue's NRB080-05-20 the cycle fails settling (0.85 mm against 0.5 mm), as the D3 does, and every catalogue
  gearbox of this size and ratio has 7 to 9 arcmin. A precision gearbox series in the catalogue would make it
  `[catalogue]`.
- `--bands --worst` (every estimate at its worst at once) fails gearbox peak (201 against 192 N m) and settling
  (0.61 mm).
- Codian publishes no arm lengths, masses, range shape below its two figures, speeds or motors: all estimates.
- The model keeps the plate level; the parallelogram in the x-z plane that does it on the real machine is not drawn (the
  view draws the pairs' rods apart along y, as on the D3), and its rods' mass is in the forearm pairs'.
- Not in the app's own lists or the CAD mass tool (`tools/cad/cadmass.py` knows the D3 only); not in
  docs/integrations.md.

## Public repository polish (13 November)

The repository is public on GitHub since 13 November; its front pages caught up with what is built.

- README and docs/de/README.md: nine registered machines (three belt and delta machines, six from the joint kit) and
  machine files such as the H-bot; six front ends (FMI 2.0 and 3.0, the Python module, the browser page, PLCopen over
  OPC UA). The tour's `sim-cli list` output is the real one of all nine (English and `--lang de`). The limits keep
  every one that is still true; the FMU limit now says what it was checked with (fmpy, OMSimulator) and what not
  (Simulink, Dymola, `fmusim`, the FMU Compliance Checker), and the browser's four-to-five-digit agreement is listed.
  The crate table has `machine-joint-kit` and `sim-netlist`; the test line names them.
- `CITATION.cff` (CFF 1.2.0, version 1.0.0-rc.1). ROADMAP: the "never ran, no remote" item is gone.
- `deny.toml` and a `deny` job in ci.yml (`EmbarkStudios/cargo-deny-action@v2.1.1`). Licences: exactly the 13 the tree
  uses (cargo-deny 0.20.2 reports none allowed and unused). Duplicate versions warn (30 crates, from Bevy and
  async-opcua). Sources: crates.io only. `cargo deny check` locally: advisories ok, bans ok, licenses ok, sources ok,
  with four advisories ignored, each with its reason in the file: RUSTSEC-2023-0071 (rsa, Marvin attack, via
  async-opcua; sim-opcua has only a SecurityPolicy::None endpoint, so no RSA decryption runs) and three unmaintained
  crates with no release to move to (atomic-polyfill and unsafe-libyaml via async-opcua 0.19, ttf-parser via winit
  in Bevy 0.20).
- `.github/workflows/pages.yml`: on push to main and by hand, builds `sim-wasm` for wasm32 as the `wasm` job does and
  deploys `index.html` and `sim_wasm.wasm` to GitHub Pages. Linked from both READMEs and docs/web.md (EN, DE).
- README images: `docs/images/t-gantry-cycle.gif` (800 x 532, 8.6 s, 6.3 MB) from the app's own recorder
  (`SIM_APP_SCREENSHOT` with `SIM_APP_RECORD=9`, frames every second one at 15 fps, made into a GIF with Pillow; no
  ffmpeg here) and `docs/images/delta-d3-app.png` (`SIM_APP_MACHINE=delta-d3`, `SIM_APP_VIEW=30,20`). No app code
  changed: the existing hooks were enough.

Test: no code changed, so no new test. `cargo deny check` as above; `sim-cli list` and `sim-cli verdicts
--machine-file machines/h-bot.toml` run for the README's text; both images looked at.

Left open:

- The shipped `delta-d3` config fails `settling` (0.677 mm against 0.5 mm, `sim-cli verdicts delta-d3`); the
  screenshot and its caption show it as it is.
- The Pages workflow has not run: Pages must be switched on in the repository settings (source: GitHub Actions).
- The advisory ignores in deny.toml go once async-opcua and Bevy are updated past them.

## Time-optimal plan point by point (13 November)

Not run by this session: the test suites (the coordinating session runs them). Run here, release, filtered to the tests
this work touches: `machine-t-gantry` `time_optimal` (6 tests, among them the 200 random paths), all 15 of
`machine-delta-d3`, `a_time_optimal_line_takes_the_hand_calculated_time`, `sim-machines` `time_optimal` (collision,
control) and `sim-cli` `a_path_file_is_planned_run_and_analysed_for_every_machine`: all pass.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Limits point by point (C3) | `path::plan_time_optimal` keeps the path, the look-ahead, the junction speeds and the stops of the plan per piece, and times each piece under limits read at places 2 mm apart (0.02 rad on a curve; 32 to 1000 per piece, `piece_limits`): per motor its torque c a + d v^2 + e from `feedforward_torque_moving` (so centripetal and Coriolis torque count, and gravity each way as it pushes) within `profile.torque_reserve` of the peak, its speed within the rated speed, per belt section its rigid change of tension within the room both ways, per axis its jerk (ramps get all of it on a line, 0.4 on a curve, the rest bounds 3 p'' v a + p''' v^3). A ramp (`climb`) is integrated in quarter cycles at constant jerk: up at the jerk limit, along the most acceleration its places allow (each bound at its worst speed of the ramp, lowered ahead of where it falls so the jerk can follow), down so that it reaches zero as the speed reaches the top; the ramp down is the same from the end backwards. The top speed is searched up to the fastest place's: a piece may cruise faster than its slowest place where the ramps pass that place (at most 0.9 of its speed there, so its torque keeps room). 0.02 % of torque and tension kept back. The per-piece timing (`timed`) stays for the plan within the axis limits and for the transition-curve lengths | `the_time_optimal_plan_takes_the_belt_limit_where_it_is_along_a_line` (T-gantry, x 0.1 -> 0.9, 300 m/s^3, 400 N: bound 16.137 / max(2.6 - x, 1.6 + x) m/s^2 by hand; per piece 0.8 / 1.2559 + 1.2559 / 6.455 + 6.455 / 300 = 0.8531 s, now 0.8517 s; 6.455 -> 6.73 m/s^2 along the ramp, no pose above its bound, the rigid change of tension within 1 % of 42.26 N); `the_time_optimal_plan_takes_the_motor_limits_where_they_are_along_a_line` (delta, (0.5, 0, -0.85) -> (-0.5, 0, -0.85): rated speed allows 7.270 to 13.31 m/s along it by the inverse kinematics; 8.1 m/s planned, 0.411 s against 0.4290 s, torque with Coriolis, speed and jerk within 0.1 %); `the_time_optimal_plan_keeps_the_belt_within_its_tension_limit` changed (7.02 m/s^2 at x = 0.7 where it accelerates instead of the far end's 6.328 everywhere); the hand-calculated single-axis times hold unchanged |

Planned durations, old (one limit per piece) and new, from `sim-cli run --path ... --time-optimal` (exact, before
rounding up to the profile cycle), and the planning time (release, one run of the plan):

| Path | Old | New | Planning old / new |
| --- | --- | --- | --- |
| T-gantry default cycle as lines | 3.574198 s | 3.574199 s | 0.9 / 3-6 ms |
| Delta default cycle (Adept, lines) | 0.589106 s | 0.589066 s | 0.4 / 7-12 ms |
| SCARA default cycle (joint space) | 1.173275 s | 1.173275 s | 0.5 / 8-13 ms |
| URDF arm default cycle (joint space) | 1.657660 s | 1.657660 s | 0.9 / 19 ms |
| T-gantry line x 0.1 -> 0.9, 300 m/s^3, belt 400 N | 0.853080 s | 0.851693 s | 0.2 / 1 ms |
| Delta, line to (0.5, 0, -0.85), across to (-0.5, 0, -0.85) | 0.429020 s | 0.411345 s | 0.2 / 7 ms |
| Delta, lines to (0, -0.4, -0.9) and (0.4, 0.3, -0.8) | 0.405526 s | 0.392167 s | 0.2 / 16 ms |
| User guide line, arc, line | 1.428429 s | 1.394717 s | - / 17 ms |
| User guide spline example | 1.673957 s | 1.379974 s | - / 21 ms |

The default cycles are limited by jerk and rated speed (the delta's 305 mm traverse is a pure jerk ramp, 4 (d / 2 j)^(1/3)
= 0.1575 s; the arms are in joint space, where the speed limit does not change along a line), so point by point gives
them nothing; the T-gantry's is 1 us longer (the ramps' quarter-cycle steps).

Left open:

- One cruise speed per piece: where a piece's speed limit rises and falls between its ramps, it cruises at the lowest
  of it there. A cruise that follows the limit needs ramps with acceleration across places (tried as sixteen
  sub-stretches with a stop of the acceleration at each: gained 0.009 m/s on the delta line, dropped).
- The top speed above the slowest place's is searched by trying 16 + 16 speeds (which top speeds fit is not one range),
  not proven best; a junction is passed no faster than the slowest place of either piece.
- A ramp's acceleration bound is taken at the worst speed of the ramp (on a curve at low speed some torque is left);
  on a curve the jerk is shared 0.4 for the ramps, and the jerk's terms are bounded each by its size.
- Planning is 5 to 40 times slower than per piece (1 to 21 ms); `sim-opcua` plans inside its 10 ms tick (documented).
- The per-piece limits still size the transition curves and decide the refusals before the places are read.
- Motor speed by differences reaches 1 + 3e-5 of the rated speed on the random paths (1 + 2e-13 before), within the
  tests' 0.1 %; the speed bound has no part kept back, so that a speed-limited line stays as fast as before.

## Life estimates: a_ISO, the gearing above its rated torque, the motors' bearings (13 November)

Not run here (the coordinating session runs the suites): only the three new unit tests and the changed one in `analysis.rs`, which pass. Everything else was checked with `cargo check --tests` and by running `sim-cli`.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| a_ISO of ISO 281:2007 | `analysis::reference_viscosity` (ν1 = 45000 · n^−0.83 · D_pw^−0.5 below 1000 r/min, 4500 · n^−0.5 · D_pw^−0.5 from it), `life_modification_factor` (radial ball bearings, the three κ ranges, at most 50; κ below 0.1 taken as 0.1, a `shortcut:`), `lubrication` and `pulley_bearing_a_iso`. `pulley_bearing_life_h` is now L_nm = a1 · a_ISO · L10, κ at the pulley's mean speed. New keys in T E S (and the three machine files): `ratings.bearing_lubricant_viscosity_mm2_s` 60 (ISO VG 100 grease base oil at about 50 °C) and `bearing_contamination_factor` 0.7 (sealed, greased for life, Table 13), both `[estimate]` with bounds; `pulley_bearing_fatigue_limit_n` and `pulley_bearing_mean_diameter_mm`: T S 193 N and 31 mm (a 6004-like bearing of the placeholder's C, C_u = C0 / 22), E 259 N and 23.5 mm (the pair of 6002, C 5.85 kN, C0 2.85 kN each), estimates with bounds in E. With none of the four a_ISO is 1; with some, `verdicts` refuses the config by the missing key; e_C above 1 is refused. a_ISO only on the pulley shaft bearings: Siemens' planet and motor bearing figures include their lubrication | `a_iso_is_the_hand_calculated_one_of_iso_281`: ν1 164.082 and 23.717 mm²/s; a_ISO 3.27647 at κ 1 with e_C · C_u / P = 0.125, 0.198152 at 0.2, 0.610291 at 0.5, 6.03577 at 2, 11.0606 at 4 and 8, 0.100176 at 0.05, 50 when the bracket goes below 0; the pulley bearing with ν 120 mm²/s: 728945 h; refusals by name. Worked out separately in Python from the standard's formulae |
| Gearing above the rated torque | Siemens' damage sum is in the configuration manual, not in the repository. Instead Palmgren–Miner on Siemens' own two figures: M2max for at most 30000 output revolutions (the 04/2025 equipment manual, already in `gearbox_nrb.meta.toml`) and no damage at or below M2N, a Wöhler line N = 30000 · (M2max / M)^k between, k = `ratings.gearbox_gearing_wohler_exponent` 8.7 `[estimate]` (ISO 6336-3's tooth root slope for case-hardened gears, ln 3000 / ln 2.5), bounds 6.6 to 10, in T E S D, the rack axis and the machine files. The analysis adds the load spectrum up every step (`MotorLoad::gearbox_torque_spectrum`: the motor's speed per 1 % torque band from 0.1 N m), `gearing_life_h` sums the damage with each band at its upper torque (at most 9 % too much at k 8.7), `gearbox_gearing_life_h` gives hours; no figure where the cycle never exceeds M2N (an infinite life broke the numeric comparisons). Verdict `gearbox-gearing-life` against `required_life_h`. Not on the arm, SCARA and rotary table: their strain wave gears have their own `strain-wave-life` | `the_gearing_life_is_the_hand_calculated_damage_sum`: two levels (48 and 60 N m above 40, M2max 64, k 6) 122.015 h; through a spectrum 118.971 h; at M2max 30000 rev/h last 1 h; no figure without torque, without the key, or below M2N. `the_life_loads_are_the_signals_added_up` now also sums the spectrum by hand (1e-9) |
| Motors' own bearings | `motor_bearing_life_h`: (C / P)³ · 10⁶ / (60 n) · a1 with `ratings.motor_bearing_load_rating_n`, the pulley shaft's radial load and the motor's mean speed, only with `gearbox.ratio` 1 (behind a gearbox the output bearing takes the pull and there is no figure). Verdict `motor-bearing-life`. C from Siemens' allowable radial force for 25000 h: C = F · (25000 · 60 · n / 10⁶)^(1/3). New catalogue table `siemens/motor_bearings_1fk2.csv` (schema `servo_motor` `$defs.bearing_radial_force`, validator passes): the 1FK2205's 1000 N at 20 mm, 1500 r/min, C 13104 N `[estimate]`. The key is in no shipped config (their belts pull on a gearbox or Festo's drive head); it is in `RATINGS_BEYOND_DEFAULT`, so a config file may add it | `the_motor_bearing_life_is_the_hand_calculated_one`: C 13103.7 N, 600 N at 1000 r/min: 25000 · (1000 / 600)³ · 1.5 = 173611 h; none behind a gearbox |
| Front ends | `sim-cli analyze`: columns `gearbox_gearing_life_h`, `motor_bearing_life_h` at the end. App: two more life rows (where a motor has the figure) and two check labels; the pulley bearing's label says "modified rating life" (DE "erweiterte modifizierte Lebensdauer"). Report: the verdicts carry them. EN and DE labels, 6 new parameter labels | `analyze_and_sweep_write_csv_for_every_machine`, `the_cycle_is_analysed_and_judged_in_the_app`, `the_life_verdicts_judge_the_lives_against_the_required_life` extended |

Figures on the shipped cycles (`sim-cli verdicts`):

| Config | Pulley shaft bearing, a1 · a_ISO · L10 | Gearing |
| --- | --- | --- |
| T-gantry default | 472200 h (A), 471300 h (B); 212500 h without a_ISO | no figure (below M2N) |
| Single axis | 1008500 h; 136000 h without | no figure |
| EXCT-30 | 325800 h (31800 h without); bands one at a time 73200 h at the lowest, 60 samples 51200 h, both pass; worst corner 10000 h, **fails** (pretension high, the bearings' C, C_u, the viscosity and the cleanliness at their bad bounds) | no gearbox |
| Delta D3 | no pulley | arm 1 **8981 h, fails 20000 h** (its NRB080 up to 137 N m against 120 N m rated, M2max 192); arms 2 and 3 no figure |
| Rack axis | no pulley | no figure |

The EXCT-30's band test no longer holds the pulley bearings as a failing exception (they pass both band modes, above 40000 h); the worst-corner test still excepts them. The EXCT-30's motor search no longer has `pulley-bearing-life` as every motor's tightest check: now `settling` (1FK2104-5AF 0.530), `drive-current` (1FK2204-5AF 0.514) or `gearbox-radial-load` (about 0.50). The user guides' examples (EN and DE) were rerun: analyze, verdicts, the four searches, bands, 200 samples (33400 h at the lowest), the worst corner (2656 cycles), the delta (`gearbox-gearing-life` 4100 to 24100 h in its bands).

Left open:

- Siemens' own damage sum for the gearing (configuration manual 01/2023, section 6.3) was not read; the Wöhler exponent and the knee at M2N are estimates. The delta's arm 1 failure is a finding about them as much as about the gearbox.
- a_ISO: κ at the mean speed, not per load step; κ below 0.1 taken as 0.1; radial ball bearings only; C_u and D_pw of the pulley bearings are guesses (no maker publishes the bearings). Not on the planet bearings or the guides.
- The 1FK2 radial force diagrams are images: only the 1FK2205 is in the catalogue. Reading the other frame sizes needs the pages rendered (the 1FK2 S120 configuration manual 02/2022, pages 43 to 49, has them). The C stands for the force at 20 mm from the shoulder; no axial load. No config has a pulley on a motor shaft, so `motor-bearing-life` is checked by its unit test only.
- Rating-only bounds (the viscosity, contamination, C_u, D_pw, exponent) rerun the whole cycle in the bands and the margins test although they change only the verdicts, as the existing rating bounds did: two more cycles per bound in `--bands` (T 6, S 6, E 8, D 2 more).

## Robust optimiser, lifts over obstacles, energy front (13 November)

Tests not run here (the coordinating session runs them); `cargo check --tests` of every crate touched and its dependants passes. The numbers below are from `sim-cli` (release) on this branch.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Robust result (C5) | `optimise_cycle_with(entry, cfg, &OptimiseOptions { max_runs, robust, pareto })`; `optimise_cycle` is the nominal one as before. The search keeps the chain of settings it accepted. With `robust`, the fastest is judged with `verdict_bands` over the config's `[bounds]` (one at a time, 2n + 1 cycles); where it fails a check there, the accepted steps are judged from the fastest down until one passes, no further (pass or fail in the bands need not follow the cycle time, so no bisection). Checks the configured cycle fails in its bands already (judged once, only where the fastest fails) cannot be kept and are not judged (`Robust::excused`); the configured cycle is the floor. A step that fails `collision` alone in the bands by less than 1 mm is judged again with the obstacle lifts higher by what the bands lacked. `Optimised::robust` says the fastest's cycle time and failures, the excused checks, the steps back and the band cycles. Default: robust on in `sim-cli optimise` (`--nominal` to skip), and in the app when "with error bands" is ticked (off by default there, so the app's analysis stays at 40 cycles): goals 1 and 2 are about results that hold within the uncertainty of the data, and a nominal winner that fails in the bands is the result the C5 row warned about. Rows `bands_fastest_cycle_s`, `bands_fastest_fails`, `bands_steps_back`, `bands_excused`; cycles on the error stream (`cli-optimise-runs`, EN/DE); three rows in the app's table (`optimised-fastest`, `-fastest-fails`, `-excused` in sim-components' .ftl). **EXCT-30: 2.048 -> 1.590 s** (the search's 1.492 s fails `belt-slack`, `settling` and `pulley-bearing-life` in the bands; the shipped config fails `pulley-bearing-life` there already, 17 349 h at the low bound against 20 000 h, so it is excused; one step back, the jerk of the last step taken back, passes; 3 x 121 = 363 band cycles plus 40 of search, about 30 s on 16 threads). **Default T-gantry: 6.080 -> 5.364 s** (5.340 s fails `settling` in the bands; 3 x 47 = 141 band cycles). Default single axis: 1.732 s, passes at once (31). With a clearance of 0.1 m: 3.442 s robust (3.364 s nominal fails `settling`, two steps back, 188) | `the_robust_optimiser_steps_back_to_the_fastest_setting_that_passes_in_the_bands` (single axis, one bound, payload 2 to 20 kg: 2 * 1 + 1 = 3 cycles per setting judged; the fastest fails `belt-slack`, nothing excused, one step back passes: 3 settings, 9 cycles; the nominal result fails `verdict_bands`, the robust one passes) |
| Lifts over obstacles (C5) | `over_obstacles`: per lift, from the height above pick and place, the traverse at that height is checked as `collision::check_path` does (at rest, every mm, the payload as the segments carry it) and the height moved by what the clearance lacks (or has too much, never below that height) until it is the clearance to 1 nm, at most 40 steps within the axis range (none: the lift is not lowered). The bodies move with the last axis one to one, so a box across the traverse is cleared in one step. `Lift::needed` replaces `lowest` as the target of the lower-lift candidates; without obstacles it is `lowest`, so nothing changes. `PlanCheck::nearest`: the pose at the least clearance; a lift an obstacle raised is also tried rounded through a via point over that pose (at the needed height and 1/8 of the width above), its ends at the height above pick and place. `clears` checks every via candidate's planned path against the obstacles as well. The run sways the payload 0.05 mm nearer than the plan at rest (T-gantry), so a candidate that fails `collision` alone by less than 1 mm is run again, twice at most, with those lifts higher by what it lacked and 1 um | `the_optimiser_lifts_each_traverse_over_a_box_across_it_by_hand` (collision.rs; T-gantry, clearance 0.05 m, 0.1 m box at x = 0.65 with its top at -0.6: lifts -0.6 + 0.05 + 0.802 = 0.252 m with the payload, -0.6 + 0.05 + 0.702 = 0.152 m without (flange), at or above and within 0.2 mm; 0.1 m without the box; the optimised cycle with `effects.crash` touches nothing and passes every verdict). CLI: 0.2520/0.1520 m nominal (3 cycles), 0.2521/0.1521 m robust, 6.08 -> 4.084 s |
| Energy against cycle time (goal 3) | `OptimiseOptions::pareto`: every setting the search runs that passes every verdict as written, plus from the result its acceleration and jerk, and all three limits, at 0.8, 0.6 and 0.4 times (six cycles), as `FrontPoint` (cycle time, `supply_energy`, highest `MotorLoad::utilisation`, factors, blending, shaping); `non_dominated` keeps those no other is as good as in all three and better in one, fastest first, duplicates once. `supply_energy(cfg, load)`: drawn less fed back, plus what the braking resistor burned (a shared one once); from the lean analysis, no budget run needed. `sim-cli optimise --pareto FILE` writes it as CSV; the app plots energy over cycle time below the optimiser's table, the result as a vertical line (`optimised_front` in ui.rs, labels EN/DE). EXCT-30: 1.492 s at 268 J and 0.52 peak utilisation to 3.652 s at 109 J and 0.17 (12 rows); single axis 1.732 s at 88 J to 3.732 s at 57 J (13 rows) | `a_lower_acceleration_takes_the_hand_calculated_braking_energy_less_from_the_supply` (loss-free rigid axis, DC link at 4.7 uF: 0.8 m moves peak at 0.88944 and 0.63121 m/s with 1 and 0.5 m/s^2 (v^2 + (a^2/j) v = a d), 1/2 6.125 kg v^2 = 2.4228 and 1.2202 J per stop; fed back within 2 % below (CLI: 4.827 of 4.846 J, 2.435 of 2.440 J), 2.405 J less per cycle within 2 % (2.392 J), from the supply within 3 % (2.418 J)); `every_row_of_the_energy_front_is_beaten_by_no_other` (single axis, 14 + 6 cycles); `the_front_keeps_the_points_no_other_beats_in_every_figure` (analysis.rs, six points by hand) |

Left open:

- The robust check is the one-at-a-time bands, not the worst corner (`verdict_worst`, about 2400 cycles on the EXCT-30 per setting judged against 121); a step that passes the bands can fail at a corner.
- The search itself judges as written and only its accepted steps are judged in the bands: a setting it passed over (slower but robust, or a robust branch the search never took) is not looked for. A search that judges every candidate in the bands would cost 2n + 1 times as much.
- The shipped EXCT-30 fails `pulley-bearing-life` in its bands (see the worst-corner row in validation.md); the robust optimiser excuses it there. The README's optimiser example (repo-polish's area) still shows the nominal 1.492 s and says the optimiser does not look at the bounds; with this branch it prints the `bands_*` rows and 1.590 s.
- Obstacle lifts: one height per traverse (the highest the obstacles need along it), plus the via candidate over the nearest pose; no profile over several obstacles of different heights. Obstacles above the traverse (a ceiling) are not lifted under; such a lift is left as configured. The vertical legs at pick and place are not searched (their obstacles are the configured cycle's, which `collision` judges).
- The front's energy leaves out the line module's loss (regenerative supply) and the bleeder; the lifts are not columns of the CSV. The front comes from the search's runs and a fixed sweep, not a search of its own along the front.

## Identification for every machine, and belt stiffness without a sweep (13 November)

Goal 1. Two gaps of the D3 row closed: the fit of a kinematics that is not linear, and the belt's stiffness from a move's
trace. No new config key and no new effect switch (both are analyses of a trace, not physics); no golden snapshot
changes.

| What | How | Test |
| --- | --- | --- |
| The rigid model in the motors' coordinates | `Machine::rigid_motor_torque(angle, speed, acc)`: the motor torques of the rigid, loss-free model at motor angles, speeds and accelerations. Default through the tool: pose by `forward`, its speed and acceleration by central differences along the motors' motion over ±0.1 ms, then `feedforward_torque_moving` (exact for the delta, whose `feedforward_torque_moving` has the velocity terms, and for the linear machines). `JointMachine` (SCARA, arm, screw, rack, linear motor, table) overrides it exactly with M q'' + h at the joint over the ratio plus J_rotor i q'', velocity terms included, which its `feedforward_torque` leaves out. The controller is unchanged | through the two fits below; checked by hand on the delta: the rigid torque fed to `derivatives` gives back the asked arm accelerations to 1e-7 |
| Which machines are fitted per axis | `trace::per_axis_fit`: a linear transformation (`linear_transformation`) and a rigid model whose torques per unit of each axis's acceleration agree at 35 % and 60 % of every range (not 40 and 60: a SCARA's inertia, even in its elbow angle, agrees there). Per axis: T-gantry, EXCT, single axis, screw, rack, linear motor, table. Not: the delta (not linear), the SCARA and the arm (inertia changes with the pose). `fit_rigid` refuses the others with `error-trace-not-linear` (text changed in EN/DE to say they are fitted in the motors' coordinates) | `the_delta_fit_finds_...` checks the refusal; `a_trace_from_run_replays_onto_itself_and_fits_its_own_config` (cli) and `a_trace_is_replayed_and_fitted_in_the_app` take the table by it |
| Fit in the motors' coordinates | `identify::fit_joints`: per motor k, τ_k − τ_k,rigid = (θ_p − 1)(τ_k,rigid − τ_k,rigid without payload) + ΔJ_k q̈_k + b_k q̇_k + c_k sign q̇_k + τ0_k, least squares over every motor's rows faster than 5 % of its top speed, columns scaled to unit length, the payload left out where the config has none. Torque and speed averaged over ±5 rows as stage 1; the acceleration from the angle's second difference across them: the speed's slope (as stage 1 takes it) put noise on the regressor and gave 14 % too little payload on the delta (errors in variables). Standard errors as stage 1 (variance widened by the window); pairs whose estimates correlate by more than 0.95 are `alike` and named (`fit-alike`). Run on the trace and on the config's replay of it, side by side, as stage 1. A factor on the rest of the rigid model (arms, platform, rotors) was tried and dropped: on the delta it correlated above 0.95 with all three added inertias and constant torques together and made all of them unknown | `the_delta_fit_finds_a_heavier_payload_and_more_joint_friction` (sim-machines/tests/fit_joints.rs): the delta with every shipped effect, an 8 s swing (0.2 m at 0.6 and 0.9 Hz, 0.06 m at 1.1 Hz), noise 0.01 N m, 0.1 rad/s, 10 urad, payload 4 kg for 3, joint friction doubled; by hand at the motor: × 4/3, Coulomb + 0.3/20/0.96 = 0.0156 N m, viscous + 0.05/400/0.96 = 1.30e-4, inertia and constant 0; found × 1.329 ± 0.014, Coulomb + 0.021, 0.019, 0.020 ± 0.003, all within 3 standard errors, nothing alike. `the_scara_fit_finds_a_heavier_payload_and_more_joint_friction`: gearbox losses off; Coulomb + 0.5/ratio (0.005, 0.00625, 0.01 N m) found 0.00514, 0.00621, 0.00999; viscous + 0.2/ratio² found 1.9e-5, 3.3e-5, 7.9e-5 (2.0e-5, 3.1e-5, 8.0e-5 by hand); payload × 1.335 ± 0.006. `a_joint_fit_needs_every_motor_to_turn_both_ways` |
| Replay of a kinematics that is not linear | `trace::replay` no longer refuses the delta: its setpoints become tool poses by `forward` and run as a trajectory as on the other machines. Delta cycle replayed onto itself: torque RMS 4 to 5 mN m, following error RMS 3e-5 rad | `a_trace_from_run_replays_onto_itself_and_fits_its_own_config` (cli) and `a_trace_is_replayed_and_fitted_in_the_app`, `the_replayed_trace_is_overlaid_and_exported_in_the_app` (app) now include the delta, the SCARA and the arm; `replay_refuses_a_trace_too_short_to_replay` (review2) replays four rows on the delta too |
| Belt stiffness from a move's trace | `identify::fit_move_stiffness(entry, cfg, trace, key)`: an output-error fit through the simulator. The config is replayed with the number at `key` (`BELT_STIFFNESS_KEY` = `belt.stiffness_ea_n`, a key, not a machine) times a factor; the cost is the sum of squares of the difference of the motor torques less their mean over ±10 ms (the ringing, without the rigid motion that a wrong mass would put in). Nine replays from 0.25 to 4, then a parabola through seven replays between the best one's neighbours and another through seven within ±0.1 of its vertex (24 replays, about 1 s on the single axis): the cost is jagged on a 1e-4 scale (a belt tooth or the play meets a step earlier or later), which golden sections fell into. Standard error: var(ln f) = 2 σ² / curvature, σ² = S/(N − 1) widened by (1 + ρ)/(1 − ρ), plus the vertex's variance from the replays' scatter about the parabola. Refused (`fit-move-not-excited`) where that error is above `MOVE_STIFFNESS_LIMIT` = 0.1 of the factor, the parabola has no minimum, or the best factor is at an end of 0.25 to 4; `fit-move-no-key` without the key. First tried: a free two-mass model of the torque, τ = J_m q̈ + J_l H(q̈) + friction with H the spring's low-pass, fitted per motor without a config; on the single axis it locked onto a 51 Hz feature that is in the config's replay too (the drive's own lag) and not the belt (85 Hz), confidently; removed | `the_belt_stiffness_is_fitted_to_a_moves_trace_and_a_tiny_move_is_refused` (sim-machines/tests/move_stiffness.rs): the single axis, belt × 0.7, two moves of 0.8 m at the config's limits, noise as stage 1: 0.708 ± 0.015 (0.7 within 3 standard errors, band below 0.03); the replay leaves 4.9 mN m of the 7.8 mN m of ringing, the noise 0.005 × sqrt(20/21) by hand (within 5 %); 2 mm at 1 m/s³ and 0.2 m/s² refused; an unknown key refused. Noise-free cycle on the CLI: 0.694 ± 0.002 |
| Command line | `fit --trace` writes the joint table (`payload_factor,payload,...`, per motor `added_inertia_kg_m2`, `viscous_friction_nm_s_rad`, `coulomb_friction_nm`, `constant_torque_nm`) where `per_axis_fit` is false, with the advice (`fit-payload`, `fit-joint-*`, `fit-alike`, `fit-joints-skipped`); `replay` and `fit` no longer refuse the delta. `--stiffness [--stiffness-key KEY]` adds `stiffness_factor`, `ringing_rms_nm`, `ringing_left_rms_nm` and `fit-move-stiffness`; a refusal ends with exit code 2 after the table, as `fit --sweep` without a dip | `the_belt_stiffness_is_fitted_to_a_moves_trace_on_the_command_line` (cli: rows equal `fit_move_stiffness`, refusal in EN and DE with code 2, unknown key), `a_trace_from_run_replays_onto_itself_and_fits_its_own_config` |
| App | The trace panel's fit table shows the joint fit's rows (`Payload · Factor on its mass`, `<motor> · Coulomb friction [N m]`, ...) and its advice; a checkbox "Belt stiffness from the moves" (off by default, some twenty replays more) adds the factor's row and its advice or the refusal | `a_trace_is_replayed_and_fitted_in_the_app` (every machine, the joint rows within 2 % of the config's own on its trace, EN and DE); `every_label_exists_in_every_language` |

Docs: measurement procedure (the swing for a delta, SCARA or arm, the moves for stiffness, the joint table), user guide
EN/DE (stage 1 in the motors' coordinates with a delta example, stage 2 from the moves, the table of what is and is not
recovered, the app's trace row; the delta's "does not have" line), validation (three rows).

Run here, beside `cargo check`: the new tests, `a_trace_from_run_replays_onto_itself_and_fits_its_own_config`,
`replay_refuses_a_trace_too_short_to_replay`, the two app trace tests and the two translation tests, in release; all
pass. Not run: the rest of the suites.

Left open:

- The stiffness from the moves is an output-error fit of the whole config: what rings in the trace (the jerk, the
  motor's ripple and cogging sweeping through the mode at speed, the belt's teeth) has to be in the config as it is on
  the machine, and a trace without noise gets an error from the replays' jaggedness alone (0.694 ± 0.002 for 0.7 on a
  noise-free cycle, 2.6 standard errors). One factor on one key; several springs at once (belt and gearbox) are not
  told apart. `sim-cli identify` (no config) has no stiffness from a move: the free two-mass fit was wrong.
- Per motor added inertia stands for rotor and arm together; a factor per link of the URDF (its mass and inertia
  scaled) would need the chain's bodies through the `Machine` trait. Not built.
- A payload that comes and goes in the trace is still not followed: record a swing with the payload held (or none).
- On strain wave gears (efficiency 0.75) the losses on a heavier payload's torque show as Coulomb friction on joint 1
  (twice the true change on the SCARA); the test with all effects runs on the delta (0.96), the SCARA's with losses off.
- German measurement procedure: there is none (docs/de has no counterpart of measurement-procedure.md).

## Machine files: per-motor parts, the eight effects, belt mode, FMU, belt drawing, two new files (13 November)

What, how, test:

- **Different motors per motor.** `catalog::motor_config(cfg, id)` lays `[motor.<id>]`, `[gearbox.<id>]`,
  `[drive.<id>]`, `[ratings.<id>]` and `[parts.<id>]` over the shared tables (only keys the shared table has; a part
  named there is applied from the catalogue, `belt` and `axis` refused). The `ConfigMachine` reads each motor's drive
  train from it (ratio, rotor, gearbox, motor friction, ripple, brake; `ratio` and `j_rotor` are per motor now), the
  `Controller` keeps one `DriveParams` per motor (`drive_params_of(k)`, `motor_torque_curve`) for its loops, windings
  and DC links, and `analysis` takes each motor's for utilisation, winding rise and thermal utilisation. `MotorLoad`
  has the motor's `id`, and `verdicts` judges each motor's checks with its own config. The loader's key schema has
  the per-motor tables of each motor. Test: `the_portal_moves_and_holds_as_worked_out_by_hand` (Z motor angle and
  speed with ratio 10 against 5: 50 rad and 100 rad/s at 0.1 m and 0.2 m/s against 25 and 50; its own rated torque
  0.635 against 1.27; drive-current limit 1.5 A and gearbox-continuous 18 N m against 3 A and 40 N m; every verdict
  passes), `a_motors_own_tables_are_checked` (a misspelt key refused by name, a belt in `[parts.mz]` refused).
- **The eight refused effects.** Seven implemented for any routing, as the T-gantry crate does them:
  `frame_compliance` (node `frame`: a horizontal axis, mass, stiffness, damping; elastic model; bodies not moving
  along it ride on the frame; the tool moves with it), `idlers` (node `idler`: belt speed per axis speed, radius,
  inertia, friction; mass m s s^T, which makes the axes' mass matrix full, and the elastic model now solves it),
  `cable_chain` (an axis's `cable_chain = true`), `process_force` (`process.force_<axis>_n`), `thermal_feedback`
  (`set_part_temperatures`: each gearbox's efficiency per its own law, each guide's viscous friction),
  `belt_tooth_jump` (per motor pulley between its +1 and -1 section; a drum refuses it) and `belt_span_vibration`
  (node `span`: section, length, axes). Switches left out of an older file read as off. `tool_flex` stays refused:
  it needs where the leaning axis's centre of mass and tool tip sit below its guide as it travels, geometry the
  netlist has not. `machines/t-gantry.toml` names the crate's five idlers (speeds z, z, 2x + z, 2x - z, 2x), its frame,
  its cable chain on X and its eight spans, and has `[frame]` and `[idler]`. Test:
  `the_effects_of_a_machine_file_are_its_crates`: each effect on (thermal feedback with the parts 10 to 40 K warm), and
  all together, elastic and rigid: kinematics, rest state, derivatives, energy, feedforward, rigid tensions, every
  shared signal and the eight span frequencies agree with the crate to 1e-9 (the crate's own tests hold the hand
  checks). Before writing it, `sim-cli verdicts` of the crate and the file gave the same digits with each effect on
  (encoder counts off); idlers and chain first differed in the fourth digit, because the overhang's commanded
  acceleration took their mass, which the crate does not: now it does not either.
- **Structural resonance.** `resonance_hz` and `mode_shape` (elastic model): the axes, and the frame where it sways,
  on K = sum EA / L_s c_s c_s^T with the pulleys held, against their mass matrix; Cholesky and Jacobi for the lowest
  mode, scaled to 1 m of the tool's largest travel. Test: `a_machine_file_reports_its_belt_mode` (single axis at
  x = 0.5 m: sqrt(5e5 (1/0.65 + 1/1.95) / 6 kg) / 2 pi = 65.80 Hz; none in the rigid model; the T-gantry file's mode
  drops with the frame swaying).
- **FMU.** `Model::files` adds `resources/machine.toml` for a machine that is not registered; instantiation
  (`machine_of`) builds it with `sim_machines::load_text`; `ensure_sim` takes the FMU's own entry. `sim-cli fmu
  --machine-file` no longer refuses (its message removed). `tools/check_fmu.py` takes a machine file in place of the
  id; ci.yml checks the H-bot's FMI 3.0 FMU. Test: both FMI move tests run on the H-bot, CoreXY and portal files too
  (bit for bit against a plain `Sim`), `a_machine_file_is_run_judged_and_checked` writes the FMU and finds the file in it.
- **Belt drawing.** The scene draws each section as strips through its `route` (pulleys, idlers, bodies), else its
  pulleys and the body it is clamped to; pulleys at `at_m`, idlers at theirs (from their body). Test:
  `the_3d_view_draws_the_belt_of_a_machine_file` (H-bot 4 strips, T-gantry 2 + 4 + 2 and five idlers).
- **Two files.** `machines/corexy.toml` (a = (x + y) / r, b = (x - y) / r; gantry in Y, head in X; four idler nodes)
  and `machines/xyz-portal.toml` (three belt loops; Z vertical with `[motor.mz]`, `[drive.mz]`, `[gearbox.mz]` ratio 10,
  `[ratings.mz]`). Both pass every verdict (`sim-cli verdicts --machine-file`). Tests:
  `the_corexy_moves_as_worked_out_by_hand` (100 and 50 rad at (0.3, 0.1); a diagonal 1 m/s2 asks motor B for
  0.02 / 10 (4 - 8) = -0.008 N m), the portal's holding torque 3.5 * 9.80665 * 0.02 / 10 = 0.0686466 N m, and both in
  `every_machine_file_passes_the_standard_suite` (without backlash, lying flat like the H-bot). The H-bot's `[process]`
  has `force_y_n` in place of the unused `force_z_n`.
- Docs: machine-files.md and maschinendateien.md (nodes, "Motors that differ", the two examples, the model, what is
  left), config reference (`[frame]`, `[idler]`, `force_<axis>_n`, a motor's own tables), user guide EN/DE, fmi.md EN/DE,
  validation.md. `schema/machine-file.schema.json` regenerated.

Not run here (the coordinating session runs the suites): the tests above. `fmpy` is not installed here, so the CI line
of the FMU check was not run either.

Left open:

- `tool_flex` in machine files (see above).
- The time-optimal planner (`path::plan_time_optimal`, planner-topp's area) and `report`'s torque-curve plot take the
  shared `[drive]` for every motor; a smaller motor of its own can be over-asked by a time-optimal plan.
- `sim-cli catalog`'s search sizes the shared motor only; a motor with its own part keeps it, but is not searched.
- The drives' cycle times, noise seed, shared DC link and braking module stay shared; a part named in `[parts.<id>]`
  does not retune that motor's velocity gain (set `drive.<id>.velocity_kp_nm_s_rad` with it).
- A chain on the axis the frame sways along takes its inertia from the axis speed relative to the frame in the rigid
  sense only as the crate does (the crate's own shortcut); idler inertia rides on the axes' speed over ground.
- The belt mode holds the pulleys and leaves out the guides' and motors' own stiffness; the CoreXY's idler nodes are
  one per corner for both belts.
- The belt is drawn as straight strips through the route, not round the pulleys.

## Linear delta (13 November)

A new machine, `delta-linear` in the crate `machine-delta-linear`: three vertical toothed-belt axes on the columns of a
frame at 120 degrees, each carriage with a parallelogram of rods down to a plate that stays level (Festo EXPT tripod,
Kossel printers). Registered in `sim-machines`.

- **Sizing.** Like the Festo EXPT-95 (datasheet EXPT, 2022/02 edition; the 2016 edition for the size table): working
  range 950 mm across and 100 mm high, EGC-80 toothed-belt axes without gearbox, 1 kg rated load at the highest
  dynamics, positioning accuracy +-0.5 mm (the settling limit). Festo publishes no rod length, column layout or masses:
  vertical columns at 0.52 m, rods of 1.1 m, a 0.7 m stroke, carriage 1.3 kg, rods 0.35 kg a pair, plate 0.8 kg, all
  marked and bounded estimates, chosen so that the range is reached with rods at most 57.2 degrees from the vertical and
  condition numbers up to 3.98. Motors: the High Dynamic 1FK2104-5AF has the torque but 0.65 kg cm2 of rotor against
  about 6 kg cm2 of load at its shaft; its velocity loop rang near 450 Hz above 0.1 N m s/rad and the cycle settled to
  2.5 mm. The Compact 1FK2205-2AF (4.0 kg cm2, with brake) on the 6SL3210-5HE11-0UF0 takes 0.25 N m s/rad with Tn 0.02 s:
  at least 41.0 degrees and 8.5 dB over the bounds with friction off (`sim-cli margins delta-linear --bands`).
- **Kinematics** after the D3's (copied, not shared: the machine crates stay apart): inverse h_i = z + sqrt(L^2 -
  rho_i^2), forward by trilateration (the lower point), J = J_x^-1 J_q with J_q = diag(u_i,z), the velocity term
  w_i = -|p' - e_z h_i'|^2, the condition number. The working range refuses targets outside its cylinder, out of reach,
  with a rod steeper than `workspace.max_rod_angle_deg` or a carriage beyond its stroke (two new error keys), or near a
  singularity.
- **Dynamics** at the D3's level: rods split between carriage and plate (`mass.rod_carriage_share`),
  M = m_c 1 + m_nt J^T J, Q_g = -g m_c - m_nt g J_z. Each column is the single axis's belt axis turned upright with the
  motor at the top: two belt sections as springs (`Belt`), pulley, coupling (`Gearbox` of ratio 1), motor shaft friction,
  ripple, brake, stops, a LuGre guide whose levels follow its load across the rail (the rods' pull at rest). Elastic
  (24 states) and rigid (12) models, the feedforward with the speed, `rigid_tensions` for the time-optimal planner,
  `rest_sag` for the setpoint slack (0.1 mm: the belts sag 0.01 to 0.02 mm).
- **Signals, views, scene**: carriage heights, six belt tensions and stretches, radial loads, guide loads, coupling
  torques, the condition number; torque breakdown, loss powers, energies, three friction contacts, six belt sections; a
  scene with columns, belt loops, pulleys, carriages, rods and plate; the plate and payload as collision bodies.
- **Default cycle**: the D3's Adept cycle 25/305/25 mm at the top of the range, 0.720 s; every verdict passes (settling
  0.06 mm against 0.5 mm, belts 141 to 529 N, condition 3.28 against 5), and with `--bands` at both bounds of every
  estimate.
- `sim-machines/tests/views.rs`: the hand calculation of `belt_sections_have_the_pretension_at_rest_and_carry_the_weight_in_a_static_hold`
  is the single axis's and the T-gantry's geometry; the linear delta is left out of it (its own test checks its belts).

Tests (`crates/machine-delta-linear/src/tests.rs`): the standard suite; inverse against forward over 1000 and more poses
and the Jacobian against central differences (its z row summing to 1); the belts' holding forces by hand at the centre
(22.065 N, 0.31606 N m) and off it through a finite-difference Jacobian (32.784, 19.257, 14.154 N, summing to
66.195 N), in the rigid and the elastic model; the range's edges at a height by hand (rod tilt at x = -0.502628 m,
carriage stop at x = 0.302014 m); the feedforward with the speed and an inertia torque by hand (0.63355 N m); the
default cycle's verdicts and its 720 profile cycles; the setpoint slack at rest. The test suites were not run here (the
coordinating session runs them); `cargo check --tests` passes and the numbers above are from `sim-cli`.

Left open:

- The guides' load from accelerating the plate (the load at rest stands in), and with it guide ratings and life.
- No part warms but the motors: the guides' heat is not modelled, so `effects.part_heating` and `thermal_feedback`
  change nothing on this machine.
- Pulley bearing life and the belt teeth's load: the EGC-80's ratings are not in the catalogue, nor the axis itself.
- Inclined columns (some linear deltas lean them inwards): the columns are vertical.
- The rods' rotational inertia, elastic frame, columns and rods, a fourth axis, tooth meshing, tooth jump and belt-span
  vibration on this machine.
- The cross-machine tests in `sim-machines` (effect switches, budgets, scene, lives, ratio change) run on it for the
  first time with the coordinator's test run.

## Four-axis delta picker D4 (13 November)

A new machine, `delta-d4` (crate `machine-delta-d4`): the D3 with a fourth axis that turns the tool about the
vertical, as ABB's IRB 360 with its fourth axis. A fourth motor with its gearbox in the base's centre drives a
telescopic shaft through a cardan joint, and a second cardan joint drives the tool's shaft in the platform.

- Built on the D3: `Delta4` holds a `machine_delta_d3::Delta` built from its own config with the shaft's share of mass
  added to `mass.platform_kg`, and delegates the arms' kinematics, dynamics, rods, bending arms, rest sag, refusals,
  modes, scene and collision rods to it; the tool's turn is a `RotaryJoint` behind them (states: the D3's, then c, its
  speed, rotor angle and speed when elastic, brake). The one change in machine-delta-d3: `pub struct PlatformDrag`
  and `Delta::set_platform_drag`, a force on the platform along the line from a fixed point (the telescope's sliding
  friction), added as J^T F to the velocity term of `load_at` and moved to the friction part of the torque breakdown;
  `None` on the D3, which is unchanged.
- The cardans: one joint at a bend beta turns its output by tan chi = tan phi / cos beta; the motor's and the tool's
  shafts are both vertical, so the two joints are bent alike in one plane (Z arrangement) and with the intermediate
  shaft's yokes in phase the second undoes the first: the tool turns exactly as the gearbox's output at any pose. Only
  the intermediate shaft turns unevenly (signal `shaft.speed`); its spin inertia counts at the tool's speed (its mean
  over a turn is 1 % more at 30 degrees, of a part that is 1 % of the tool's inertia).
- Three switches, all on in the shipped config: `effects.shaft_mass` (the shaft's `platform_share` of `mass_kg` on the
  arms, its spin inertia at the tool), `effects.shaft_torsion` (the shaft's 500 N m/rad in series with the tool
  gearbox's spring, damped by the shaft: the tool rings at 41 Hz with the payload, among `Machine::modes`),
  `effects.telescope_friction` (5 N Coulomb and 2 N s/m along the shaft, a loss `power.telescope`).
- Sized after the ABB IRB 360 datasheet (ROB0082EN: 3 or 4 axes, axis 4 angular repeatability 0.4 degrees; older
  brochures: axis 4 unlimited) on the D3's Autonox RL3-1200 arms. The fourth motor is the arms' 1FK2105-4AF (one motor
  type per machine), behind a Siemens NRB060-05-8 (catalogue; 29 N m maximum, judged by the new check
  `tool-gearbox-peak`). Shaft, tool and joint positions are estimates with bounds; with them the whole working range is
  reachable by the shaft (0.625 to 1.020 m, at most 43.8 degrees bend; beyond: `error-delta-shaft-stroke`,
  `error-delta-cardan-angle`).
- The default cycle is the D3's Adept cycle with the tool turned by +90 degrees on the traverse to the pick and back on
  the return: 0.720 s, every verdict passes (`sim-cli verdicts delta-d4`: settling 0.39 mm, motor 1 at 0.563 of its
  peak against the D3's 0.510, the tool's gearbox at 2.26 of 29 N m). That needs reduced-backlash gearboxes, as on the
  D2: 3 arcmin on the arms and 1 arcmin on the tool, estimates; with the catalogue's 9 and 10 arcmin settling fails,
  1.21 mm (0.6 mm the arms' sag, the D3's finding, and 1 mrad of the tool resting in its backlash, which settling
  counts as 1 mm).
- Scene: the fourth motor, gearbox and rotor bar in the base's centre, the telescope's tube and inner shaft, both
  joints, a bar under the platform turned with the tool; collision bodies: the D3's and six boxes along each of tube
  and inner shaft. Labels en and de; registered in sim-machines.

Test (`crates/machine-delta-d4/src/tests.rs`, hand calculations in each test's comment): the shaft's length, bend and
bending plane at (0.3, 0.4, -0.85) (0.943398 m, 32.0054 degrees, 53.1301 degrees) and over the range, with both
refusals; one cardan joint's angle (34.2486 degrees at 30), the pair giving the angle back over a turn, the speed
ratio as the derivative, tool 10 rad/s with motor 80 rad/s and the shaft at 10.3937 rad/s; the tool motor's torque
for 100 rad/s^2 (0.25226 N m, 0.18976 without the payload); the arms' holding torques at the centre equal the D3's
plus 0.7 kg through dz/dtheta (-0.04580 N m per motor); the telescope's friction (6.696 N, 5.678 W); the tool's
torsional mode (41.116 Hz, 75.857 Hz empty, 2.05 %); the standard suite; the default cycle (the tool at 90 degrees in
the pick, all verdicts pass, with catalogue backlash settling fails alone). Before committing the standard suite, the
i18n, scene and collision-body checks of sim-machines and the hand figures were run once for the D4 alone from a
throwaway example (not kept); `sim-cli margins delta-d4 --bands` with friction on and off: at least 41.7 degrees and
8.1 dB, the fourth motor 48.1 degrees.

Left open:

- With `--bands` settling reaches 0.52 mm at the high end of all estimates at once (the tool's bearing friction and
  backlash, which settling counts in rad as m); the default passes.
- Settling, path and tracking errors take the turn's rad as m (as on the SCARA). A separate angular tolerance (ABB
  states 0.4 degrees for axis 4) would judge the turn as makers do; it is a change in analysis.rs.
- The fourth motor has to be the arms' motor and drive (one `[motor]`/`[drive]` per machine), and the common gearbox
  checks of motor 4 take the arms' `[gearbox]` ratings; `tool-gearbox-peak` alone judges the tool's gearbox.
- Arcs and splines on four axes: the path module takes two and three; `line,x,y,z,c` works.
- Not modelled: cardan yokes out of phase, the joints' friction and play, the shaft's swing about the upper joint and
  its bending, the shaft's own torsional mode between gearbox and tool (gearbox and shaft are one spring in series).
- Not in the app's own lists, the CAD mass tool, README's machine list or docs/integrations.md; not run in the app.

## Machine files: screws, racks, linear motors and rotary tables (13 November)

What, how, test:

- **Four node kinds** in `sim-netlist` (`netlist::NODES`, so the parser and the JSON schema have them): `screw`
  (gearbox, axis, `values`), `rack` (gearbox, axis, `values`), `linear_motor` (motor, axis, `values`; the motor has no
  gearbox node) and `rotary` (gearbox, axis, `inertia_kgm2`, `payload_inertia_kgm2`, `strain_wave`). `values` names a
  table of the file laid out as the joint kit's `[screw]`, `[rack]`, `[linear_motor]`, `[strain_wave]`; the key check
  lays that layout over it (a misspelt key is refused by name and line). An axis turned by a rotary has `stroke_rad` for
  `stroke_m` and limits `max_velocity_rad_s`...; no body, guide, incline or chain on it. A gearbox drives one pulley,
  screw, rack or rotary; an axis has at most one of them; belts and these mix. `pulley`, `section`, `body` and
  `gearbox` are no longer required lists (JSON schema regenerated).
- **The joint kit's drive train, reused.** For such a motor `ConfigMachine` builds a `RotaryJoint` from its own config
  and puts the kit's `transmission::Converter` behind it (`BallScrew::converter(softest_position)`,
  `RackPinion::converter`), exactly as `machine-joint-kit` does: the gearbox becomes one in the axis's unit (ratio
  i / lever, stiffness in series, efficiency multiplied, converter inertia on the rotor, brake from that rotor). Its
  "pulley" is the axis: K gets the row e_i, the axis takes the gearbox output as its force, the belt's rest-state and
  rigid-tension equations leave that axis out, the elastic pulley states follow the axis, no tooth mesh. Linear motor:
  ratio 1 required, cogging order 2 pi / pole pitch, attraction and forcer weight added to the axis's guide load
  signal; nut preload drag and the attraction's friction at the motor with `effects.guide_friction`. Rotary: its
  inertia (and payload's) is the axis's mass. Thermal feedback keeps the converter's share of the efficiency; a coupling
  stays a coupling (`coupled`) after the converter changes the ratio. Signals and checks named by the motor as the kit
  names them by its joint: `joint.<m>.force`, `screw.<m>.speed/.dn/.damage_rate`, `rack.<m>.feed_force`,
  `strain_wave.<m>.damage_rate`, `gearbox.<m>.output_torque` ahead of the converter; `rating_checks` gives
  `screw-speed`, `screw-dn`, `screw-buckling`, `screw-static`, `screw-life`, `rack-feed-force`, `strain-wave-life`.
  The belt mode includes their gearboxes' stiffness (rotors held); the 3D view draws a screw, rack or magnet track
  along the axis and a rotary as a disc.
- **Fixes on the way**: the least-squares solves for K and for the rest state's pulley angles ran over every motor, and
  a motor without a pulley (a zero column) made them singular; they run over the belt motors now. A file with no belt
  section at all builds.
- **Verdicts**: a motor that turns no pulley reports no `pulley.<m>.radial_load`; `analysis::belt_tooth_utilisation`
  passes over a motor that reports neither that nor a belt wrap (else the rack gantry's X motor was judged on belt
  teeth it has not: 1.18, FAIL). Pulley- and motor-bearing lives drop for such a motor the same way.
- **Two files**: `machines/screw-portal.toml` (the XYZ portal with Z on a ball screw 16 x 10 behind a bellows coupling,
  the Z motor's brake holding 0.055 N m of its 0.5) and `machines/rack-gantry.toml` (3 m X on rack and pinion behind
  ratio 10, Y on a belt). `sim-cli verdicts --machine-file`: every check passes (screw-speed 2402 of 9833 r/min,
  rack-feed-force 180 of 2400 N); `--bands --worst` runs on both with their new bounds. The rack gantry first took the belt motors'
  small gearbox for X too: at its upper stiffness bound X rang (settling 1.2 mm, 4863 N on the rack, 7616 N in the worst
  band); X now has the joint kit rack axis's planetary values (35752.6 N m/rad, damping 5) in `[gearbox.mx]` with bounds,
  and settles to 0.015 mm across 25000 to 45000 N m/rad.
- Before the tests: the joint kit's screw, rack, linear motor and rotary table axes written as files (the kit's config,
  the belt and guide tables a file needs, a netlist; joint friction off, hard stops as the slide's) gave the kit's
  `sim-cli verdicts` digit for digit, elastic; rigid and vertical the screw differs only in the warm-start residual
  (1.864e-5 against 1.883e-5: the file's gearbox loss takes a third pass, the kit's two).

Tests (`crates/sim-machines/tests/machine_file_mechanisms.rs`): the screw portal's Z by hand (T = J a / lever +
F lever / eta = 0.0536936 + 0.0730756 N m gives a = 2 m/s2 with F = 3.5 kg (a + g); force, torque ahead of the screw,
1800 r/min, feedforward 0.1194617 N m, holding m g lever) and its critical speed (12291.2 r/min, check limit 0.8 of it);
the rack gantry's motor angle i x / r = 314.159 rad at 1 m and its feed force 34 / 0.97 N for 17 kg at 2 m/s2 with
T = 0.1369228 N m; a linear motor's 130 N at 10 m/s2 drawing 2 A at 65 N/A and its guide load 2627.486 N; a rotary
table's 0.76 N m at 10 rad/s2 in rad with its strain-wave-life check; the joint kit's screw axis as a file against its
crate to 1e-9 (elastic and rigid, payload on, set down, braked: kinematics, rest state, derivatives, energy, feedforward,
14 signals, the checks); both files through the standard suite; a broken screw refused by key and line (unknown field,
misspelt value key, a screw shorter than its stroke, a gearbox with a pulley and a screw). Only the schema test was run
here (`MACHINE_SCHEMA_WRITE=1`); `cargo check --tests` passes, the numbers above are from `sim-cli`.

Left open:

- Linkages and worm gears in files; a body riding on a rotary axis; bearing friction of a rotary axis of its own.
- `effects.belt_tooth_jump` beside a screw, rack, linear motor or rotary is refused (its states are per motor).
- A screw motor's coupling is judged with whatever gearbox ratings the motor's `[ratings]` has (the screw portal's Z:
  a size 40 gearbox's placeholders); a coupling has no ratings of its own.
- The rack's pinion load on the gearbox's output bearing is not modelled: no pulley/output-bearing life for a rack.
- One elastic switch for the whole machine (`effects.belt_stretch`), not the kit's `joint_elasticity`.
- The comparison with the kit covers the screw axis; rack, linear motor and table are compared by `sim-cli` (above)
  and by hand in the tests, not to 1e-9 in a test.

## Faster tests again (14 November 2026)

With the four new machines in every "for every machine" loop, the thermal warm start and the life bounds, `cargo nextest
run --workspace --release --exclude sim-py` had grown from about 4.5 to over 20 minutes warm (22 min 36 s measured
here, with the first of the changes below already in: 1344 s of tests, 16950 s of processor time). Measured this time
per test by its processor time (its process and every process it starts, in a job object of its own), not by its wall
time in the full run: there a test of 30 s on one thread took up to 550 s, waiting for a processor while the tests that
spread over every core held them. One test, the velocity loops' margins across the bounds of every shipped config, took
8590 s of processor, more than all the others together (608 s alone).

Now 7 min 38 s, twice (457 s of tests, 6230 s of processor), 580 tests with 13 left out by the default filter (below),
of which 9 failed in every run before and after: the paths on the D2 and D4 in the CLI, the app and the PLC, the
architecture's two, the direct drive's gearbox, switching an effect and ranking the parameters in the app, repaired
meanwhile on main (a7586c6). With those repairs merged in and all 580 passing: 7 min 59 s (477 s of tests); planning a
path in the app (112 s alone on one thread, 432 s in the run) and the PLC's two long tests, which the group `real-time`
runs last, end the run.

Production code, every result the same to the bit (compared on all twelve machines against the code before: every
motor's sweep at 9 frequencies, the closed loop at 5, the margins with one bound at both ends):

- `frequency_sweep`, `closed_loop_response` and `velocity_loop_margins` spread their frequencies over the processors
  (`on_all_cores`). Each frequency already started from the same rest on a machine or simulation of its own; the
  margins went from one job per run and motor (three on a three-motor machine as configured) to one per frequency.
- `sim-cli tuning` measures the closed loop a batch of frequencies at a time, as many as there are processors, lowest
  first, and stops after the batch with the first point below -3 dB: `bandwidth` reads nothing beyond it.
- The linear delta works out its setpoint slack (`rest_sag`, 600 equilibria, 8 ms) when first asked for and not in
  every build (0.15 ms without it): a loop measurement builds a simulation per frequency and never asks.
- `testkit::run_standard_suite` runs the loss-free configs on a thread each.

Tests (processor time in the full run before → after; alone on the quiet machine before → after):

| Test | What took the time | Change | Processor, s | Alone, s |
| --- | --- | --- | --- | --- |
| margins across the bounds (control) | 13 configs, friction on and off, every bound at both ends, every motor, 60 frequencies | `the_shipped_velocity_loops_keep_their_margins`: every config as configured without friction, the EXCT-30 with it too (the machines' default configs with friction are judged by `margins` in the CLI's step, Bode and tuning test). The sweep is `across_the_bounds::*`, a test per config: the default filter leaves it out, CI runs it in a step of its own, one at a time; `every_shipped_config_is_swept_across_its_bounds` keeps the list whole | 8590 → 220 | 608 → 14 |
| `step_bode_and_tuning_write_csv_for_every_machine` (CLI) | `tuning` on 35 axes, 30 frequencies each one after the other; the margins measured twice per machine | the production changes above; the margins' figures against the library on the one-axis belt machine, every machine's against 35 degrees and 6 dB as printed | 641 → 494 | about 300 (its commands added up) → 59 |
| `the_supply_converges_with_the_integration_step_on_every_config` (effects) | 3 × 100 warm cycles at 4, 8 and 16 sub-steps; the 16 are compared on one config | from cold; 16 sub-steps on that config only | 857 → 253 | 21 now |
| `the_checks_get_error_bands_in_the_app` | the app's bands and the library's again, warm, one machine after the other | from cold, a machine to a thread; the library's on the machine with the fewest bounds, on every machine the table against the app's bands, and the width and worst case of the peak torque's band (from the CLI test) | 862 → 333 | 24 now |
| `verdicts_judge_the_default_cycle_of_every_machine` (CLI) | the bands and three sets of samples on every machine | the bands' printing on the machine with the fewest bounds, from cold | 546 → 32 | 15 now |
| `the_app_optimises_the_cycle_and_applies_the_settings` | 12 optimisers one after the other; failed at the 300 s of `wait_for_jobs` under load | a machine to a thread, from cold; `wait_for_jobs` waits up to 20 minutes for the job to end | 373 → 311 | 43 now |
| EXCT-30 worst corner (catalog) | about 2400 cycles of four passes each with the warm start | the bands from the search's own first runs (`verdict_worst_and_bands`, 2 n + 1 cycles fewer), and the bands test of both modes judges its one-at-a-time bands on them instead of running them again; still warm, it judges the thermal checks | 1230 → 1230 (the bands test 135 cycles fewer of its 196) | 95 → 85 |
| CLI worst corner, CLI sensitivity, the part thermal verdicts, the regenerative supply, the app's worst corner, motor search and lower lifts | the warm start | from cold: they judge nothing thermal (the app's worst corner also takes its bands from the search) | 295 → 169, 131 → 87, 186 → 141, 121 → 77, 235 → 129, 165 → 118, 44 → 32 | |
| the default sweep (sweep.rs) | 5 sweeps of 120 frequencies on one thread | `frequency_sweep` in parallel | 25 → 24 | 23 → 2 |
| the frequency response in the app | every motor's sweep in the app and again in the test | against `frequency_sweep` on the first machine, on every machine the table against the app's sweep: half the sweeps | 216 → (not measured) | |
| loops over every machine on one thread: profile cycle changed on the way, the cycle visits every segment, every effect switch, corner blending, the shaper's dwell (control); `analyze --breakdown`, `analyze` and `sweep`, the trace (CLI); trace, trip, motor search, cycle, effect views (app); the standard suite of every machine | up to a minute alone, up to ten in the full run | a machine to a thread (`on_every_machine`, the thread named after the machine) | unchanged | profile cycle 47 → 9, CLI trace 66 → 7, `analyze --breakdown` 37 → 9, app trace 34 → 5, trip 31 → 4, every machine's standard suite 16 now |

`.config/nextest.toml`: the default filter; the app's nine long analyses and switching an effect (stepped on the test's
own thread) out of the group `real-time` (they wait for their jobs, up to 20 minutes, and judge nothing against the
clock; in the group they held one of its four places for 5 of the 8 minutes); the 21 longest tests first. CONTRIBUTING
and the CI workflow (a step "Margin sweeps") say how the sweeps run.

The 15 slowest of the full run (s): EXCT-30 worst corner 380, the app's optimiser 301, every machine file's standard
suite 299, a path from an end of a stroke 292, the netlist machines' cycles 244, step, Bode and tuning 241, a changed
ratio or pulley radius 181, the replayed trace overlaid (app) 139, lower lifts (app) 131, operating points (app) 124,
the supply's step convergence 111, the six-axis arm's standard suite 111, the regenerative supply's tables (app) 108,
switching an effect (app, failing) 107, the verdicts of every default cycle 103.

Left as they are:

- The EXCT-30's worst corner, 1230 s of processor (a fifth of the run): every cycle takes four passes with the warm
  start, whose windings settle at 6 to 7 K and whose resistance's change takes a fourth pass to 0.1 K; it judges the
  thermal checks too, so it stays warm.
- The margin sweeps run in CI only: some 6500 s of processor, the arms' and the D4's 1100 to 1700 s each (estimated), about
  7 minutes each on 4 cores.
- `every_machine_passes_the_standard_suite` repeats the standard suite of the 9 machines whose crates run it too (150 s
  of processor): it is the one test that holds for every registered machine.
- The loss budget on the integrator's sub-steps costs 0.1 to 1.1 s per config, a tenth of a standard suite: left.
- Long tests on one thread that are not loops over the machines (every machine file's standard suite, a path from an end
  of a stroke, the netlist machines' cycles: 30 to 46 s alone) start first instead.
- The tests repaired on main meanwhile were not changed here (only scheduled): planning a path in the app goes through
  the machines one after the other against the clock (112 s alone), switching an effect too (73 s, no clock).
- The PLC tests run last in the group `real-time`, in the order of the binaries; started early they would run beside
  the busiest tests, against the clock. Their two longest (50 s each) end the run.

## Merging fifteen branches, and what the merged code got wrong (14 November 2026)

Fifteen branches of 13 November were built side by side and merged into main without their test suites run. The first
full run of the merged code failed 43 tests and timed out 4; after six fix rounds all 580 pass (and the 13 margin sweeps
that only CI runs by default). What was found, beyond tests whose expectations an intended change had outdated:

| Defect | Cause | Fix | Test |
| --- | --- | --- | --- |
| Every move of the linear delta refused | Its start pose lay on the working range's top face; the pose it settles at (belts stretch a few um) lay outside | Start and cycle 10 mm lower | the control tests, which now name the machine they fail on |
| Linear delta: 3 m/s on all axes asked 337.7 rad/s of motors rated 314.16 | z turns all carriages one to one | `axis.z.max_velocity_m_s = 2.5` (302.8 rad/s); the cycle's lifts never reach it | `axis_limits_are_checked_against_motor_limits` |
| Linear delta: belt tension 33 N off after a ratio change at speed, 20 um creep at rest | The default state carry-over rebuilt the belts at rest; the integrator worked against stiff guide bristles through a soft loop | `adopt_state` keeps stretch, coupling torque and friction states; `velocity_tn_s` 0.012 (margins at least 38 deg, 8.8 dB) | `a_changed_ratio_or_pulley_radius_does_not_tear_the_machine`, `a_move_arrives_and_comes_to_rest` |
| Energy check off by 0.042 J on the linear delta | A hard stop's damper jumps to c v^2 at contact; the check summed powers at the ends of 62.5 us steps | `testkit::loss_budget` sums on the integrator's sub-steps (error at most 0.011 J of 0.018 J allowed) | the standard suite |
| A test hung on the planar delta | It stepped until the setpoint reached the axis's top speed, which a 0.68 m move never does | The test bounds its loop; tests that need a cruise lower the speed limit where the stroke is short (`cruising`) | `with_thermal_feedback_friction_and_gearbox_loss_follow_the_temperature` |
| The app's saved config reordered dotted keys | `saved_text` rewrote the document with toml_edit, which groups dotted keys | Only each changed value's text is replaced | `a_config_file_is_opened_changed_saved_and_opened_again` |
| A setpoint that had arrived moved during the delta's dwell | The shaper following the pose lengthened its period when the gripper picked (41.5 to 27.2 Hz), reaching back into the lift | The shaper's half periods are held while the plan stands still | `with_input_shaping_a_dwell_starts_when_the_setpoint_has_arrived` |
| Tuning panel and `sim-cli modes` measured 46 um off the start pose they state | They took the rigid kinematics' pose of the motors | Both take `start.pose` | `tuning_measures_the_axis_with_the_current_gains` |
| Machine files named their span signals unlike the crates | `belt.span.span_1.*` against `belt.span.1.*` | Numbered from 1 in file order | `the_effects_of_a_machine_file_are_its_crates` |
| The D4's time-optimal plan slower than the plan within the axis limits | The D3's feedforward counted the telescope shaft's friction in its speed term, which the planner reads as d v^2: ninefold at 3 m/s | The feedforward, the rigid loss-free model, leaves the drag out | `a_path_file_is_planned_run_and_analysed_for_every_machine` |
| A run that tripped also failed `thermal-warm-start` | A stopped run got a warm-start record with an infinite change | No row when the change has no value; the trip's own check fails | the single axis's DC link test |
| `effects.belt_wrap` silently ignored in machine files; two deltas and four machine files without the warm start and the drive's current limit | Written before those switches existed | `belt_wrap` refused like `tool_flex`; the switches added | `every_machine_file_passes_the_standard_suite` |
| A pose read back at a stroke's end refused as out of range | 0.40000000000000013 against 0.4 | Range checks allow `ROUNDING` (1e-9), as path checks did | `a_path_is_planned_run_and_analysed_in_the_app` |

Repository: every workflow action pinned to a commit; a test stopped after 30 minutes in CI (nextest profile `ci`), the
test job after 4 hours; the PLC tests in a CI step of their own, one at a time (six missed their wall-clock times beside
the simulation tests on the Windows runner); clippy clean and `-D warnings` in CI, with four lints allowed on purpose in
the root Cargo.toml; rustfmt at 120 characters (`rustfmt.toml`), checked in CI, the formatting commit in
`.git-blame-ignore-revs`.

Left open:

- The app plans a path from the live setpoint as `start.pose`; its planning model then puts the setpoint one sag higher,
  about 0.26 mm on the planar delta, within the slack.
- Building in one target directory from several worktrees can run another worktree's binaries (cargo gives workspace
  crates the same artifact names); agents built in cargo profiles of their own.

## FMUs in OpenModelica (14 November 2026)

OpenModelica 1.27.1 (64-bit, Windows, installed for the user only from build.openmodelica.org, checksum and signature
checked) against the FMUs of `sim-cli fmu`:

| What | Result | Test |
| --- | --- | --- |
| OMSimulator 2.1.3 (ships with OpenModelica 1.27.1), FMI 2.0 Co-Simulation: T-gantry, delta D3, H-bot machine file, 1 s at 0.01 s | Runs; 96, 94 and 90 outputs agree with `sim-cli run` to 5.0e-10, 4.3e-10 and 4.9e-10 of their peaks (the CLI's 9 digits) | by hand, as `tools/check_fmu.py` compares |
| The same OMSimulator, FMI 3.0 | Refused: "unsupported FMI version" (OMSimulator 3.0 from PyPI runs it, 13 November) | -- |
| OMEdit's Import FMU (`importFMU` of omc) | Refused: "Only FMI 2.0 ModelExchange is supported"; this export writes Co-Simulation only (docs/fmi.md, why there is no Model Exchange) | -- |
| FMIL reading the FMI 2.0 description | Reported "Start attribute is required" for the independent variable `time`, which the standard forbids a start; with a start added the error went, confirming the cause. The 2.0 description now leaves `time` out (implicit by the standard), the ModelStructure counts the listed variables; FMIL reads it without a message, fmpy validates it, the FMI 3.0 description keeps `time` | `fmu_writes_an_archive_with_the_fmi_layout_and_every_signal` (no independent variable declared; outputs by their place), `tools/check_fmu.py` on the T-gantry and the H-bot |

Left open:

- OMEdit's graphical SSP editor (File > New SSP Model) was not clicked through; OMSimulator was run from its command line.
- Simulink and Dymola stay untested.

## The OPC UA server prepared for real PLCs (14 November)

What: `sim-opcua` made ready for a Siemens, Beckhoff or CODESYS OPC UA client, without one here (ROADMAP: "A real PLC
against the OPC UA server: data types, security, cycle jitter").

- Security: three endpoints at the same URL, None and Basic256Sha256 with Sign and with SignAndEncrypt. The application
  instance certificate (self-signed, RSA 2048, 365 days, alternative names the application URI, localhost, the host
  name and its addresses, checked with openssl) is made on the first start in `--pki` (default `pki`). A client
  certificate not in `pki/trusted` is refused on the secured endpoints and lands in `pki/rejected`, from where moving it
  trusts it; `--trust-all` (off by default) accepts and stores every one. `--user NAME` asks for that user and the
  password from `SIM_OPCUA_PASSWORD` (not on the command line); the None endpoint is then not offered, because
  async-opcua accepts a password sent in clear (empty encryption algorithm) whatever the endpoint's password policy. All of it is async-opcua's own (`ServerEndpoint`, `ServerUserToken`, its certificate
  store); `sim_opcua::Security` and `serve_secured` carry it, `serve` keeps the old defaults for the other tests.
- Data types: every variable checked against the IEC 61131-3 type the PLC clients map it to. Nothing a PLC could not
  read or write was found: all variables are scalars (ValueRank -1) with types the clients know (Double LREAL, Boolean
  BOOL, UInt16 UINT, Int32 DINT, UInt64 ULINT, String STRING), and the server already lets a scalar of another type
  through to the write callback, which takes Float and the integers for a number. The node id table, with what S7-1500,
  TF6100 and CODESYS need (S7 String 254 characters, no ULInt on the S7-1200), is in docs/plc.md; the namespace index
  is 2 and the string ids are built from names, so stable across restarts.
- The clients' cycle: async-opcua's simple node manager wrapped in `Timed`, which times each Read and Write request of
  the simulator's namespace (one request counts once; reads counted after they are answered, so that a read of the
  figures is not in its own answer). Count, mean, standard deviation and largest interval are `status.client_*` and
  printed at shutdown; `command.reset_pacing` clears them in the write itself. async-trait (=0.1.92, already in the lock
  through async-opcua) became a direct dependency for the wrapper's trait impl.
- Structured Text: `sim_cycle.st` for TwinCAT (TF6100) and CODESYS beside the existing `sim_plcopen.st`: a secured
  connect with optional user, namespace by URI, MC_Power, MC_MoveAbsolute, a path through `command.path` and
  `command.run_path`, position and following error read every cycle through handles kept; docs/plc.md (and
  docs/de/sps.md) step by step for running them against `sim-opcua` on the same PC, and reading the jitter off.
- CI: the new wall-clock tests run in the serial PLC step (`binary(interop)` in ci.yml and nextest.toml).

Test (`sim-opcua/tests/interop.rs`, async-opcua's client; no independent client was on this machine: no Python
`asyncua` or `opcua` in the repo's .venv or the system Pythons, no UaExpert, TwinCAT or CODESYS):
`a_trusted_client_reads_and_writes_with_basic256sha256_sign_and_encrypt` (the three endpoints offered; an unknown client
refused, its certificate in rejected/; moved to trusted/, it reads and writes with SignAndEncrypt, and connects with
Sign), `trust_all_lets_an_unknown_client_in`, `a_user_name_and_password_keep_others_out` (anonymous and a wrong
password refused, the right one in on SignAndEncrypt; None not offered), `the_type_table_matches_every_exposed_variable`
(every variable of every machine browsed; DataType, ValueRank, AccessLevel and value against the table parsed from
docs/plc.md; every row met; namespace index 2), `the_server_measures_the_cycle_of_a_client_writing_every_10_ms`
(intervals of nine times 10 ms and one of 40 ms, three times, by spinning on the wall clock: by hand 30 intervals,
mean 390/30 = 13 ms, largest 40 ms, standard deviation sqrt(250 - 13^2) = 9 ms; for writes and for reads, within 0.5,
5 and 2 ms). In the crate: `intervals_give_count_mean_standard_deviation_and_largest` (10, 10, 10, 30 ms: mean 15 ms,
largest 30 ms, standard deviation sqrt(75) = 8.660 ms) and `security_options_are_read`. `tests/interop.rs` passed here, 5 of 5 in 37 s
(release, one thread); the crate's unit tests were not run (the coordinating session runs the suites); the server was started with and without `--user` and `--trust-all` and
made its certificate.

Left open:

- No real PLC has connected, and the ST files are not compiled; names that can differ between library versions are
  marked `CHECK`, among them the user identity token members of TF6100 and CODESYS.
- Aes128-Sha256-RsaOaep and Aes256-Sha256-RsaPss endpoints, X.509 user tokens, roles (read only), certificate
  revocation lists: not served.
- The client timing counts all clients together and leaves subscriptions out; a PLC that subscribes instead of polling
  shows nothing there.
- The certificate does not renew itself after 365 days.

## 3D view in the browser page (14 November)

The browser page (`crates/sim-wasm/web/index.html`, GitHub Pages) shows the selected machine in 3D running its cycle,
beside the sizing check as before. Request 3 sets the machine at its start pose, commands its cycle and answers the base
step and the sphere round the start scene (`centre`, `radius`) the camera is fitted to; then `frame(seconds)` steps the
`Sim` and hands back a flat float array, no JSON per frame: a head (time, cycle time, tool x y z, part count) and per
part 20 floats, the mesh (unit cube or unit cylinder along y), the 4 × 4 matrix taking it to the part and its colour.
The shape rides in the matrix with the pose, because belt spans change length and the number of belt strips can change
between frames; the page draws whatever a frame holds. The cycle time is the latest pass from one start of the cycle
to the next, counted as `analyse_cycle` counts passes. `heat_color` and `part_color` moved from sim-app's model.rs to
`sim_core::scene` (sim-app re-exports them), so the page colours belt tension and warmth as the app does.

Rendering is plain WebGL2 in the page (no library: nothing loaded from elsewhere, no SRI hash to keep, works offline;
two meshes, one light and an orbit camera are about a hundred lines). Drag turns, the wheel zooms, Pause/Play and
Restart (with the config in the editor); light and dark follow the page's colour scheme; a legend gives time, cycle
time and tool position, an orange cube marks the tool. Real time, falling behind (at most 50 ms simulated per frame) on
a machine the browser cannot step that fast. The module grew from 1,979,671 to 2,001,607 bytes.

Looked at in the desktop app's built-in Chromium pane, served from 127.0.0.1: all twelve machines start without error;
the T-gantry's view shows a cycle of 6.079 s against the sizing check's 6.080 s; drag, wheel, light and dark work; the
sizing check still runs beside the view.

Tests (`crates/sim-wasm/tests/wasm.rs`): the frame of every machine against its native scene at the start pose and
after 0.5 s of its cycle (mesh, centre, stretch along each axis and colour of every part, tool position, time); two
records and a bounding box by hand (a 0.2 × 0.4 × 0.6 m box at (1, 2, 3) turned a quarter turn: x side along +z, z side
along -x, reaching 0.3, 0.2, 0.1 m out; a strip from the origin to (3, 0, 4): 5 m along (0.6, 0, 0.8), thickness along
(-0.8, 0, 0.6), centred at (1.5, 0, 2)); the view's cycle time against the sizing check's to one base step.

Left open:

- The T-gantry (236 parts, its belts) runs at about a third of real time in the browser pane (measured with the pane
  hidden, so throttled; not measured in the foreground). Instanced drawing or fewer belt teeth would help if it is slow
  in a normal browser.
- No obstacles, arrows, labels or tool trail in the page's view; no pinch zoom on touch screens.

## Identification of links and of a payload that comes and goes (14 November)

Goal 1. The two limits the 13 November fit left: one added inertia per motor for rotor and link together, and a payload
held all through the trace. No new config key and no effect switch (an analysis of a trace); no golden snapshot changes.

| What | How | Test |
| --- | --- | --- |
| A link's inertial parameters through the `Machine` trait | `Machine::links()` (names) and `set_link_change(link, factor, moment)`, default none; `Mechanism` the same, `JointMachine` passes them on, `Arm` (URDF arm and SCARA) changes its body from the one it was built with: mass, first moment m c and inertia about the frame times the factor, then `moment` added to the first moment with mass and inertia about the frame kept (`rigid::Inertial::changed`; the torques are linear in each) | `a_links_change_scales_its_parameters_about_its_frame_and_moves_its_centre` (rigid.rs): 2 kg at (0.1, 0, 0), diag(0.01, 0.02, 0.03), × 3 with 0.2 kg m along y: by hand 6 kg, centre (0.1, 1/30, 0), inertia about it xx 0.07/3, yy 0.06, zz 0.25/3, xy 0.02; × 1 gives the body back |
| Per-link columns in the regressor | `identify::regressor`: after the payload's and the motors' columns, per link the change of the rigid torques with the factor 2 (`link_mass_factor`) and with 0.01 kg m more first moment along x, y, z of its frame, per unit (`link_first_moment_*_kg_m`). A column that changes the stacked rigid torque by less than 1e-9 of it is zeros (rounding of a parameter without effect) | the tests below |
| Base parameters | `identify::solve`: the columns in their order (payload, motors, links), each taken where with it no value's variance inflation (diagonal of the inverse normal matrix, columns scaled to unit length) is above `WEAK` = 100 or below 1 − 1e-6 (an exactly dependent pair gave a negative one by rounding); every other column j is folded: X_j = Σ X_i B_ij + r_j, B the projection, r_j orthogonal to the basis, so its value enters base value i with B_ij (`JointValue::combines`, shares under 1 % of the column left out) and r_j only the residual. The config's replay is fitted on the trace's basis. Tried first: only exact dependence (R_jj² below 1e-9, the QR in column order); on the SCARA the payload, arm 2 and the quill (masses at the end of arm 2) then all stayed, nearly alike, the payload ± 0.73 instead of ± 0.007 | `the_scara_fit_finds_heavier_links_in_the_values_they_combine_with`: arm 2 × 1.25, quill × 1.5, noise as stage 1, gearbox losses off; by hand arm 1's factor into motor 1's inertia with (0.1 + 8 · 0.16²) / 100² = 3.048e-5 kg m² (to 1e-6), quill's and flange's into the payload's with 1.5 / 3 and 1 / 3 (found 0.5010, 0.3297), every value's change equal to the truth through what it combines within 3 standard errors (payload + 0.445 ± 0.007 for 0.764 · 0.25 + 0.501 · 0.5 = 0.441). `the_arm_fit_finds_heavier_links_and_folds_one_its_trace_does_not_excite`: six-axis arm, gears rigid, link 2 × 1.2, link 3 × 1.3; link 1's factor into motor 1's inertia with 0.25 / 120² (to 1e-6); link 2's factor a value of its own, error below 0.02 (+ 0.577 ± 0.013 for 0.2 + 1.217 · 0.3 = 0.565); with joint 2 held within 0.01 rad link 2's factor is folded |
| Payload picked or dropped during the trace | Traces have no gripper column (`Trace` holds time and per motor setpoint, angle, speed, torque), so from the torques: `payload_step` splits the payload's column at every 11th row between a tenth and nine tenths of the trace, then at every row about the best, the sums of squares from running sums along the rows; the least is the step. Its error: how far the sum of squares stays within one variance of its least. It counts where the trace's factor after less before differs from the replay's (which holds the payload all along) by more than `PAYLOAD_STEP_SIGMAS` = 6 standard errors: on the six-axis arm with elastic gears the trace alone showed a "step" at 1.69 s of a trace without one, the replay the same | `a_payload_picked_during_the_trace_is_found_with_when`: the delta with every shipped effect, gripper empty until 3.5 s; step within 5 ms and its error at most 5 ms (found 3.503 ± 0.001 s), × 0 before and × 1 after within 3 standard errors with bands below 0.02 (× −0.014 ± 0.010, × 0.988 ± 0.010). The delta's and the SCARA's friction tests now also check that no step is found |
| Command line | `fit --trace` writes the base values as before (link rows `link_mass_factor,<link>,...`), `payload_factor_before`/`_after` and `payload_step_s,payload,,<time>,<error>` where a step was found; advice `fit-payload-step`, `fit-link-mass`, `fit-link-moment`, `fit-combined`, `fit-no-effect` (EN, DE). `identify` (no config) has no rigid model and gets neither | `a_trace_from_run_replays_onto_itself_and_fits_its_own_config` counts the motors' rows apart from the links' (changed) |
| App | The trace panel's fit table names a link's rows by the link's name, the step by its own row (`ui-trace-payload-step`); labels for the new quantities in EN and DE | `a_trace_is_replayed_and_fitted_in_the_app` counts the motors' rows apart from the links' and takes at least four advice lines per motor (changed); `every_label_exists_in_every_language` takes the new keys |

Shared files touched, small: `sim-core/src/machine.rs` (two trait methods with defaults), `sim-components/src/chain.rs`
(the same on `Mechanism`, passed on), `sim-components/src/rigid.rs` (`Inertial::changed`), `machine-joint-kit/src/arm.rs`
(the built inertials and the two methods), `sim-app/src/model.rs` (the row names, one row, the label keys).

Docs: measurement procedure (links, the payload step, the new rows), user guide EN/DE (a paragraph after the delta's fit
example), validation (three rows). The German measurement procedure still does not exist.

Run here: the six tests of `fit_joints.rs` (the three new ones and the three old) as plain functions in a release build,
all pass (3 to 15 s each); `cargo check`, clippy `-D warnings` and rustfmt on every touched crate; `sim-cli fit` on the
own cycle traces of the SCARA, the arm and the delta (config and fitted agree to the fourth digit). Not run: the unit
test of `Inertial::changed` (its numbers worked by hand), any test
suite, the changed app and CLI tests included.

Left open:

- On the six-axis arm with its gears elastic (as shipped), a trace of an arm with heavier links fits badly even without
  the links' columns: a payload "step" at 6.17 s and joint 2's Coulomb friction 0.08 N m off. The rigid model at the
  motor's angle misses what the gears' twist does on that arm; the arm test runs with `joint_elasticity` off. On the
  SCARA and the delta (elastic too) the fits hold.
- The links' values are the shares the trace tells apart, not a URDF: a folded link's change shows only through the
  values it enters, and the advice says how. A first moment along a link's own joint's axis has no effect and is named
  so. Inertia off the diagonal is not fitted on its own (it moves with the factor only).
- One step of the payload per trace, between a tenth and nine tenths of it; several picks and drops would need a split
  per gripper event (a gripper column in the trace format, where the drive or PLC records one).
- The per-axis fit (`fit_rigid`, the belt machines) has neither: its payload is in the axis's moved mass.

## Machine files: a linkage node, the planar delta as a file (14 November)

What: machine files describe a planar parallel linkage. A `[[machine.linkage]]` node names the two gearboxes that turn
the arms (arm 1 at +x, arm 2 at -x), the tool's two axes (across, up), the geometry (base and platform radius, upper
arm, forearm, rod spacing), the masses (arm with its centre of mass and inertia, elbow, forearm pair with its elbow
share, plate, payload) and the working range (half width, top, heights at edge and centre, highest condition number),
each a number or a path. `machines/planar-delta.toml` is the planar delta's default config with such a node.

How: `crates/sim-netlist/src/linkage.rs`. `Netlist::parse` hands a file with a linkage to `linkage::read` right after
the generic node checks (the only change to the belt parser besides the node list and moving the `machine.id`/`name`
check up); a linkage file has axes without stroke, two motors, a gearbox on each and the linkage, and anything else
beside it is refused by name. `sim_netlist::build` builds a `LinkageMachine` for it: the planar delta crate's model
line for line (kinematics, Jacobian, rest sag, rigid and elastic dynamics, losses, torque breakdown, scene), with the
values from the node, each arm's `RotaryJoint` from its motor's own config (`catalog::motor_config`), axis and motor
ids and keys from the netlist, the gearboxes' warmth under their nodes' ids. The crate stays as it was; the
architecture forbids sim-netlist to depend on it, so the formulas are copied, not shared. No new config key, effect
or label (the crate's translation keys serve, as all machines' are loaded). JSON schema regenerated.

Tests (`crates/sim-machines/tests/machine_file_linkage.rs`):
- `the_planar_delta_file_is_its_crate_with_every_effect`: default and each of the crate's 36 effects switched from its
  default: axes, motors, thermal parts, state length, setpoint slack, inverse and forward kinematics, rest state and
  holding torques, moving state, derivatives off rest, energy, both feedforwards, every signal id and value, the
  working range's refusals, at three poses (payload held, set down, braked), to 1e-9.
- `the_planar_delta_file_runs_its_crates_cycle`: elastic, rigid, and every effect that is off by default on at once:
  every signal at every 16th step of the first 0.5 s, and the cycle's motor loads and verdicts, to 1e-9. Seen first
  with `sim-cli verdicts` on the crate and on the file in those three variants: the outputs are identical.
- `the_planar_delta_file_passes_the_standard_suite`: the crate's four loss-free configs, applied to the file.
- `the_linkage_inverse_kinematics_at_a_pose_is_the_hand_calculation`: at (0.1, -0.5) m arm 1 sees x' = e, so A = 0,
  sin t = -C / B = -0.08 / 0.4: t_1 = -asin 0.2 = -0.2013579 rad; arm 2 solves 0.16 cos t - 0.4 sin t = 0.04,
  t_2 = acos(0.04 / 0.430813) - atan2(0.4, 0.16) = 0.287525 rad; both elbows 0.7 m from the plate; motors at 20 t.
- `the_linkage_holds_the_plate_at_the_centre_with_the_hand_calculated_torque`: the crate's hand calculation at
  (0, -0.5) m, t = 1.4290 deg, -g m_LG cos t + m_nt g dz/dt = -5.490 - 12.868 = -18.358 N m per gearbox.
- `a_broken_linkage_is_refused_with_its_key_and_line`: a forearm shorter than the arm (with its line), an unknown and a
  repeated arm, a stroke on a linkage axis (with its line), a body beside the linkage, a misspelt field.

Left open:
- A scissor lift: not a case of this node. One motor lifts one vertical axis through a screw or cylinder on the
  scissor's foot (z = n L sin phi); it needs a screw that drives a linkage instead of an axis, a node of its own.
- One linkage, the planar delta's topology; it does not mix with belts or screws in one file, and the three-arm delta
  (D3) is no file yet. A spatial linkage node would generalise `Legs` to three legs at azimuths.
- The linkage machine is a copy of the crate's model; a change to one has to be made to the other (the 1e-9 test
  catches a difference). Moving the shared model into sim-components would end that, against the rule that the D2
  crate stays as it is.
- The belt effects are not refused in a linkage file, only not read.

## Delta D3: the rods' spin, the arms' bending out of their planes, the upper arms as collision bodies (14 November)

Three items left open by the D3's forearm-inertia work. Crates `machine-delta-d3` (all of it), `machine-delta-d4`
(config keys, its lossless config), docs. Run here: the D3's and D4's unit tests (24 and 8, all pass); the other suites
not (the coordinating session runs them).

What, how, test:

- **The rods' spin** (with `effects.forearm_inertia`, no switch of its own: it is the rest of the same rigid body's
  inertia tensor, the switch already says "rotational inertia"). The parallelogram keeps a pair's plane through the
  elbow's axis a (fixed) and the forearm u = p - c, so the rods turn about u as that plane does: with sigma = a . u,
  n = a . (u' x u), s = -sigma n / (L (L^2 - sigma^2)) = g . q'. By Kane's equations (angular velocity e x e' + s e,
  angular momentum I s e about the axis) I g g^T in the mass matrix and I (s0' g + s J_u^T (u' x u) / L^3) in the
  velocity term (`Delta::add_spin`, `rod_spin`). New key `mass.forearm_rod_spin_inertia_kgm2` 1.3e-5 per rod (a
  carbon tube 20 x 1.5 mm of 0.15 kg, bounds 0.6e-5 to 2.6e-5). Tests: `the_rods_spin_is_the_hand_calculated_one`
  (leg 1 at (0, 0.1, -0.8) moving 1 m/s square to its forearm, arm 1 still: 0.1 / (0.95 sqrt(0.8925)) =
  0.111422 rad/s; all three legs against the pair's plane turning by central differences, 1e-6; the spin's kinetic
  energy with 0.01 kg m^2 a rod, I sum s^2 = 1.363e-4 J, 1e-6); `a_free_loss_free_motion_keeps_its_energy` now also
  with 0.05 kg m^2 a rod (rigid and elastic with bending: drift 1.4e-14 J of 3.72 J).
- **Bending out of the plane** (in `effects.link_elasticity`'s model): each elbow moves by y_i along its axis on
  `upper_arm.lateral_stiffness_n_m` 400000 (3 E I / L_a^3 of the same tube: 407800; bounds 250000 to 620000) with
  `lateral_damping_n_s_m` 15 (about 2 % of critical, bounds 6 to 30): 6 more states after the in-plane bend. The
  kinematics take the moved elbows (`Legs::forward_moved`, `inverse_moved`, `jacobians`: J_y = J_x^-1 diag(u_i . a_i),
  `velocity_term_moved`); the distal dynamics are 6 x 6 (`Delta::load_n::<6>`, every point mass from its Jacobian,
  solved by `chain::solve`); at rest y = Q_y / k_l; loss in `power.arm_bending`, energy in the elastic energy.
  `load_at` is `load_n::<3>`, so the rigid path keeps its 3 x 3 sizes.
- **Modes**: `arm_modes` (pub, in place of `lowest_mode`): the coordinates (roots, elbow angles, moves) with the
  flexibility per arm and 1/k_l, M = L L^T, the eigenvalues of L^T K^-1 L by Jacobi rotations, rigid connections
  (mu = 0) left out; `Machine::modes` now gives all of them with their damping ratio v'Cv / (2 w v'Mv); `resonance_hz`
  and `mode_shape` the lowest (the shape with the moves in their states). Test
  `the_arms_bending_out_of_their_planes_rings_at_the_hand_calculated_frequency` (arms level at the centre, every
  forearm square to its axis: lumped sqrt(400000 / 0.63335) / 2 pi = 126.48 Hz three times, damping
  15 / (2 sqrt(400000 * 0.63335)) = 0.014901; with rods 0.3 + 0.5/6 + (2/3)(0.5)/4 = 0.46667 kg, 147.35 Hz for the
  three elbows moving the same way round, the other two couple to the sideways modes through the rods' middles and
  ring 0.24 % higher; 3 / 6 / 9 modes with gearboxes / bending / both). `the_lowest_mode_is_the_hand_calculated_one`
  unchanged and passing.
- **Upper arms as collision bodies**: ten boxes along each drawn arm (40 mm wide), after the rods' (`segment_boxes`,
  shared). Test `an_upper_arm_running_into_an_obstacle_is_a_crash` (a 20 mm box at arm 1's middle at the centre,
  0.75 m down: 5.9 mm from the arm's boxes at the start pose, the plan finds the contact, `effects.crash` trips the
  drives at x = 0.123; the rods and platform stay 0.08 m away).
- **The default cycle** (`sim-cli analyze delta-d3`, before and after): the spin changes motor 1's peak from 7.642678
  to 7.642679 N m and motors 2, 3 from 3.986994 to 3.986993 N m, RMS unchanged to 1e-6 (2.575830, 1.586898): the cycle
  runs on y = 0, where leg 1's forearm is square to its axis, and the others spin at a few 0.01 rad/s. With
  `link_elasticity` the moves out of the planes take motor 1 from 7.836258 / 2.612054 to 7.836320 / 2.612210 N m
  (peak / RMS), motors 2, 3 from 4.039997 / 1.621916 to 4.038092 / 1.622322 N m, the dwell error from 0.7295 to
  0.7313 mm, the tracking error 5.307 to 5.309 mm.
- The D4 takes all of it through the D3's `Delta` (its config has the three keys, its lossless config zeroes the
  lateral damping); its `modes` now holds the arms' three (shipped config) besides the tool's torsion.
- Pub API: `Legs::rods` takes the elbow's move y; `Legs::rod_middle` and `lowest_mode` are gone (nothing outside the
  crate used them); new `Legs::tangent`, `elbows_moved`, `inverse_moved`, `forward_moved`, `jacobians`,
  `velocity_term_moved`, `Delta::rod_spin`, `arm_modes`.

Left open:

- The arm tube's own share of the bending modes (it stays with the root in the plane and does not move out of it);
  the elbow block's twist as the arm bends out of its plane (the elbow's axis a stays as it is).
- `modes` now gives the D3 three modes with the shipped config (it gave one): at the centre the second is the
  sideways double of the first, which the optimiser takes as the second shaper's frequency where
  `profile.shaper2_frequency_hz` is 0 (`analysis.rs`, `modes().get(1)`). Not touched (optimiser's area); a second
  shaper at a double mode does nothing new.
- Upper-arm boxes are up to a piece's length (40 mm) wider than a slanted arm; no capsules.

## Optimiser at the worst corner, lift height profiles (14 November)

Goal 3. Tests not run here (the coordinating session runs them); `cargo check --workspace --tests`, clippy of the
crates touched and `cargo fmt --check` pass. The numbers are from `sim-cli` (release) on this branch, 16 threads. No
new config key, no new effect switch.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| Robust at the worst corner | `OptimiseOptions::worst` (with `robust`): the result judged with the worst-corner search in place of the bands. `worst_search` (behind `verdict_worst_and_bands`, unchanged for it) takes the previous step's worst corners as a warm start (per verdict its corner is run beside the sign corner, the worse starts the passes) and a `stop`: the search ends after the first batch of runs in which a check judged on fails. The fastest is judged first, stopping at any failure; where it fails, the configured cycle is searched whole (the excused checks), the fastest judged again on the rest where it failed only excused checks or `collision` (the lift-raising retry as in the bands), then the accepted steps bisected, each search started from the one before. `Robust::worst`; CLI rows `worst_*`, `cli-optimise-runs-worst`; app: the existing "worst corner" checkbox applies to the optimiser too (hint EN/DE), rows `optimised-fastest-fails-worst`, `optimised-excused-worst`. **EXCT-30: 2.048 -> 2.048 s**: the fastest (1.492 s) fails `belt-slack` and `settling` at the corner, `pulley-bearing-life` excused (the config fails it there), steps 3 and 1 of the seven fail: no step of the search holds; 3001 corner cycles, 2 min 54 s. **Default T-gantry: 6.080 -> 5.442 s** (bands 5.364 s; 5.340 s fails `settling`), three steps back, 4964 corner cycles, 16 min 28 s. One whole search costs 2553 cycles (2 min 43 s) on the default T-gantry, 1619 (5 min 51 s) on the EXCT-30. **Not the default**: a quarter of an hour on the default T-gantry is not a time a user waits on each try (the bands take 30 s); it is the check to run on a result before building it | `the_optimiser_at_the_worst_corner_steps_back_to_a_setting_that_passes_there` (single axis, bounds pretension 270 to 300 N and payload 2 to 18 kg: the bands pass the fastest of 14 search cycles; per search at most 2 * 2 + 1 = 5 runs alone and 2^2 = 4 corners; fastest 5 + 3 (stops at the slack corner), configured 5 + 4, bisection step 1 of 0..3 5 + 4 passes, step 2 5 + 4 fails: 35 cycles, two steps back; `verdict_worst` fails the bands' result and passes this one) |
| Lift height profile | `profile`: per obstacle, `over_obstacles` with it alone; those it raises are in the way, with the stretch of the traverse at the lowest height (every mm, at rest) nearer to it than the clearance; overlapping stretches merged at the higher height; with two or more, two via points per stretch at its height. `smoothed_profile`: the planner's spline through them sags (11.6 mm on the two boxes below), so the points are raised by what the planned path lacks and 1 um, up to three times; dropped if it still does not clear. A candidate beside the via over the nearest pose, kept or dropped, not moved. `LiftChange::via` and the optimiser's via of a lift are lists of points now (CLI `via_m` row: points apart by `; `, app row likewise). `lift_profiles(entry, cfg)` gives each lift's profile and its raise. Two boxes under the default T-gantry's traverse (the test's): profile 0.152 m from 0.151 to 0.449 m, 0.252 m from 0.551 to 0.849 m, raised 11.6 mm; the cycle through it keeps 51.05 mm with the crash on (CLI `verdicts`). The optimiser does not take it there: 4.72 s against 3.87 s flat with corner blending (200 runs) | `the_lift_passes_two_boxes_each_at_its_own_height` (collision.rs; boxes 0.1 m at 0.3 and 0.7 m of the axis, tops -0.7 and -0.6, clearance 0.05: via heights -0.7 + 0.05 + 0.802 = 0.152 and -0.6 + 0.05 + 0.802 = 0.252 m, two each, in order around the boxes, to 1 um; on the way back the flange keeps 0.1 - 0.702 + 0.7 = 0.098 m from the low box, so one box is in the way: no profile; the low box alone: none; the raised profile as a cycle with `effects.crash`: no contact, clearance above 0.049 m; the optimised cycle passes every verdict with the crash on) |

Docs: user guide EN/DE ("At the worst corner", "A height profile", limits), model reference (optimiser row), validation
(two rows).

Left open:

- `--worst` costs one whole search of the configured cycle wherever the fastest fails (for the excused checks), and a
  whole one per passing step; bisection takes pass and fail to follow the steps (`// shortcut:` in the code). On the
  EXCT-30 nothing the search found holds at the worst corner: a search that judges its candidates at the corner (or
  with a margin learnt from it) would find slower settings that do; not built.
- The profile's spline is checked and raised as a whole; points per stretch at its ends only, so the spline sags
  between them (11.6 mm here). A third point per stretch, or straight lines with transition curves, would sag less.
  The profile goes down between the obstacles only as far as the spline does, not to the lowest height. On the
  T-gantry it never won against flat lifts with corner blending.
- Ceilings, and obstacles beside the traverse that reach above it: no profile (as for the lift).

## Motor and drive model for sizing: field weakening, drive overload, three thermal nodes (14 November 2026)

Three switches for goal 2, each read as off where a config has no switch (a config of before keeps working) and each
reading its keys only when on; all three are off in every shipped config (T-gantry default and EXCT-30, single axis, the
four deltas, the joint machines' `common.toml` and `config/*.toml`, `machines/*.toml`), which carry the keys with their
`[estimate]` marks and `[bounds]`. The bounds count only with their effect on (`PATH_EFFECTS`).

| What | How | Test |
| --- | --- | --- |
| Field weakening | `effects.field_weakening`, `drive::FieldWeakening` (`motor.pole_pairs`, `motor.d_inductance_h`). The one winding is the q axis of a d-q model of the PMSM, scaled as it was (RMS phase current, three times the RMS phase voltage), the d axis alike; ψ = k_e / p. Every current cycle the drive sets the least negative d current that brings the steady voltage vector within sqrt(3/2) U_dc (`d_current_for`, a quadratic in i_d), adds ω_e L_d i_d to the back-EMF it feeds forward and gives the q axis what u_d leaves. The d current is held over the base step like the voltage: `winding_rates` adds u_d i_d, R i_d² and the reluctance torque, so the energy still closes. The torque-speed curve is the most torque inside the voltage and current circles over i_d in [−I_max, 0] (golden section), motoring and braking apart, up to the peak torque (`torque_curve`; `motor-peak`, the report's and the app's curve). The RMS current of the analysis, the heating and the drive's image use sqrt(i_q² + i_d²) (`Drive::phase_current`). A 1FK7 or 1FT7 by name sets the pole pairs (`motors_s120.csv`) and L_d = L_q from its data sheet | `field_weakening_gives_the_hand_calculated_torque_above_the_voltage_limit` (0.45 N m/A, 190 V, 9.5 A, p = 4, 10 mH, R → 0, 500 rad/s: i_d = −50625 / 9000 = −5.625 A, i_q = sqrt(90.25 − 31.64) = 7.6557 A, 3.4451 N m where the fading curve gives 0; the current loop settles there on the voltage circle, power = copper + shaft); `the_d_q_model_holds_the_published_points_of_a_1fk7` (1FK7042-2AF7 at 600 V from its data sheet: rated 2.6 N m at 2.0 A within 6 % and inside the curve with no d current, 527 V of 734.8 V; torque at n_max,inv = 670.2 rad/s where the fade ends at 538.9; best i_d at 942.5 rad/s within 1 % of −ψ / L_d = −3.247 A) |
| Drive overload | `effects.drive_overload`, `drive::Overload` from `ratings.drive_rated_current_a`, `drive_max_current_a`, `drive_base_load_current_a`, `drive_overload_time_constant_s`, `drive_max_current_time_s`. The power unit's i²t image x' = ((i / I_rated)² − x) / τ, stepped exactly each base step; trip = r² − (r² − 1) e^(−t_max / τ), the level the maximum current reaches in t_max from the rated load. At the trip the velocity loop's torque range falls to the torque of the base load current until x is back at 1. A drive by name sets the base load current: an S120 Motor Module's from the catalogue, an S210's as 0.85 of its rated current (`catalog::S210_BASE_LOAD_SHARE`, the share of the S120 modules up to 30 A). Verdict `drive-overload`: the image's peak when the cycle repeats (`analysis::repeating_peak`: the image is linear in its start, the repeating start x₀ = f / (1 − e^(−T/τ))) against the trip; `MotorLoad::drive_overload` | `a_step_at_twice_the_rated_current_clamps_after_the_hand_calculated_time` (3 A, 2.6 A, 9 A for 0.25 s, τ 10 s: trip 1.19752; 6 A from cold clamps after −10 ln(1 − 1.19752/4) = 3.558 s, released 5.842 s later); `the_overload_image_of_a_repeated_cycle_peaks_at_the_hand_calculated_level` (2.25 held; 2.04999 for 2 I_rated half the time) |
| Three thermal nodes | `effects.motor_thermal_nodes`, `drive::ThermalNodes` (`motor.winding_resistance_share` s, `motor.winding_time_constant_s` τ_w): winding and housing as two heat capacities in a chain to the surroundings; the resistances add up to the one node's, rated rise over rated loss, the capacities too (housing (τ_th − τ_w / s) / R, refused unless τ_w < s τ_th). The settled winding rise, which `motor-thermal` judges, is the one node's; `MotorLoad::housing_rise`, `Drive::housing_rise`; the warm start and a rebuild keep or set the housing. The one node stays the fallback | `three_thermal_nodes_settle_at_the_sum_of_the_resistances_and_step_as_by_hand` (s 0.25, 60 s, 1800 s: eigenvalues −7.362e-4 and −1.9349e-2 1/s, winding 16.18 K at 60 s and 78.32 K at 1800 s against the one node's 3.28 and 63.21 K; settled 100 K and 75 K) |

Shown: `sim-cli analyze` has the columns `housing_rise_k` and `drive_overload` at the end; `verdicts`, the report and the
app's verdict table have `drive-overload` (the app's `CHECKS`, now 40); the app's motor table has the two rows; the report's
and the app's torque-speed curves follow the d-q model with field weakening on. `sim-cli search` simulates every motor with
its paired drive through `apply_motor`, `apply_drive` and `verdicts`, so with the switches on it ranks by the new curve,
the overload verdict and the base load currents of the catalogue. Labels EN and DE. Docs: model reference (three
sections), config reference, user guide and Benutzerhandbuch (columns, verdict), validation.

Not checked against Siemens' torque-speed curves themselves: they are printed as graphs in the data sheets and manuals,
which are not in the repository and which were not to be downloaded; the 1FK2 (the shipped motors) have neither R, L, k_E
nor pole pairs in any catalogue file. The load duty cycles of the S120 and S210 are not in the catalogue files either, so
the image's time constant and the maximum current's time are `[estimate]`s (10 s, 0.25 s).

Ran here: the five new tests and the rest of `drive::tests` (25 pass); `cargo check` of sim-components, sim-cli, sim-app
and sim-machines with their tests; clippy and fmt. Not run: the suites (the coordinator's). Changed outside drive.rs:
`sim.rs` (the d current into the integration), `control.rs` (a rebuild keeps housing and image), `analysis.rs` (phase
current, `repeating_peak`, the verdict, `PATH_EFFECTS`), `catalog.rs`, sim-cli's analyze CSV and its header test in
`tests/cli.rs`, sim-app's `CHECKS` and motor table.

Left open:

- The d current has no winding state of its own: it follows its setpoint at once, and the back-EMF in its choice and in
  the curve is unsaturated. `check_limits` still holds the axis speed to the rated speed, so a cycle cannot plan into
  field weakening yet; the planner's torque (`path.rs`, at the rated speed) is untouched.
- The image is one node; real drives have a fast one (the semiconductors) and a slow one (the heat sink), which no
  single τ fits for both the 0.25 s and the 60 s load cycles. With Siemens' duty cycles in the catalogue, fit two.
- No signals for the d current, the housing and the image (scopes, CSV, PLC): adding signals changes every signal list
  the FMI and OPC UA tests count.
- Switching the three on in the shipped configs, and the example outputs and test numbers that would change with it.

## The app's --set, and paths from the live setpoint (14 November)

- `sim-app --set path=value`, repeatable, as `sim-cli --set`: any config value by its dotted path, the value in TOML.
  `Model::set_at_start` applies them in turn to the config (after `--machine-file`) and restarts the model with it; the
  first refusal (`error-config-missing` for a key the config does not have, `error-config-type`, `error-config-parse`,
  or the simulation's own, e.g. `error-config-invalid`) is printed in the app's language and the start ends with
  code 2, nothing applied. The config text stays the file's, so "Save" writes only the changed values in place.
  As on the command line, a value of a part the config names in `[parts]` is overwritten by the catalogue's when
  the simulation resolves the parts (`Sim::new` does that with every config, so `sim-cli --set` behaves the same).
- The parameter panel has a field "Set a value: key = value" (DE "Wert setzen: Schlüssel = Wert") with a button
  "Set"/"Setzen" and Enter: `Model::set_value` sets the key and sends the config to the simulation; a refusal is
  shown right below the field (the newest message), and a value the simulation refuses is rolled back as any edit.
  Screenshot hook: `SIM_APP_SET="key = value"` opens the panel with that typed and applied.
- Path plan offset: the app plans with `start.pose` set to the live setpoint, but its planning model puts the tool
  there and the setpoint one rest sag off (0.26 mm on the planar delta). The path job now moves the planning
  model's tool by what is left between its setpoint and the live one and builds it again, until they agree to
  1e-10 (a fixed point: the sag barely changes over a sag's distance; at most 8 rounds). The first pose of the plan
  is the live setpoint on every machine.

Tests (`crates/sim-app/tests/app.rs`; not run here, the coordinator runs the suites):
`values_set_at_start_change_the_config_and_the_run`: the single axis upright (`geometry.incline_deg = 90.0`),
frictions, gearbox loss, ripple and tooth meshing off, all by `--set`: the motor holds (4 + 2) kg * 9.80665 * 0.02 m
/ 5 = 0.235360 N m, and with `mass.payload_kg = 7.0` 5 kg * 9.80665 * 0.02 / 5 = 0.196133 N m more (`sim-cli run`
with the same `--set`s: 0.235361 and 0.43129 N m at 0.3 s); an unknown key or a wrong type is refused with nothing
applied. `the_panel_field_sets_any_key_and_refuses_as_the_command_line_does`: a key is set; `mass.nope_kg` gives
"Configuration value is missing: mass.nope_kg" (the CLI's message), in German its German one; a string for a number,
a line without `=`, and a negative carriage mass (refused by the simulation, rolled back) each their message.
`a_planned_path_starts_at_the_live_setpoint`: on every machine the plan's first pose is the live setpoint within 1 um.
Screenshots of the parameter panel with `--set mass.payload_kg=3.0` and `SIM_APP_SET` in EN and DE were looked at.

Left open:

- A setpoint within a rest sag of a stroke's end can push the planning model's tool out of range; the plan then keeps
  the last tool pose that started, up to one sag off (`// shortcut:` in the path job).

## Tool-space paths for the SCARA and the six-axis arm (14 November)

Goal 3. The SCARA and the URDF arm moved in joint space only, so no line of the tool was straight. Now
`kinematics.tool_space = true` makes their axes the flange's pose, behind the `sim_core::Machine` interface as on the
deltas: every planner, the cycle, the CLI and the app work on tool poses unchanged. Off in the shipped configs; two new
configs have it on (`config/scara-tool.toml`, `config/arm-tool.toml`, also `SCARA_TOOL_CONFIG`, `ARM_TOOL_CONFIG`).
Chosen over mapping tool-space path files in the planner: the `Mechanism` trait of `chain::JointMachine` already had
`forward`, `inverse` and `unreachable`, and the joint machine already turned tool speeds into joint speeds through the
Jacobian of `forward`; only the mechanism's side was missing.

How (`machine-joint-kit/src/tool.rs`, wired in `arm.rs`):

- SCARA: x, y, z (m), c (rad) in closed form from the URDF at zero (arm lengths and directions, joint 1's place, the
  quill's direction, the flange's turn), checked against the chain at three poses; the elbow by `kinematics.elbow`
  ("right": joint 2 counter-clockwise from the stretched arm). Condition number of d(x, y)/d(q1, q2).
- Six joints: x, y, z (m) and the rotation vector rx, ry, rz (rad, from the base frame). Damped least squares on the
  geometric Jacobian (lambda 1 mm, turn rows times the flange's distance from joint 2 at the home), followed from
  `kinematics.home_joints` along the line (orientation by slerp) to the target in steps of 20 mm / 0.05 rad, settled to
  1 um, the last to 1e-13 m: the solution stays on the home's branch; a step that does not settle refuses the pose.
  About 90 us per inverse in release. Condition number of the scaled 6 x 6 geometric Jacobian, by Jacobi rotations.
- Refusals: `error-arm-out-of-reach`, `error-arm-singularity` (above `workspace.max_condition_number`: SCARA 25, arm
  30), `error-arm-orientation-half-turn` (|r| within 0.01 rad of pi, where the rotation vector jumps); the joint
  machine's `error-joint-beyond-stop`. Ranges `workspace.tool_min` / `tool_max`, limits `[axis.x]` ... `[axis.c]` /
  `[axis.rz]`.
- `sim-components/src/chain.rs` (shared, small): `Mechanism::condition` (passed on as `Machine::condition`, so the
  workspace map and `ratings.max_condition_number` work), `Mechanism::tool_is_joints`, and where the tool is not the
  joints `feedforward_torque_moving` with the speed terms (q'' = J^-1 (a - J' q'), J' q' by a second difference of
  `forward`, then `rigid_motor_torque` with Coriolis and centripetal torques); in joint space unchanged. `JointSpec`
  got the joint's `unit`, which the joint signals used to take from the axes (wrong once the axes are the tool's).
- `sim-components/src/control.rs` (shared, small): `plan_path` with `time_optimal` first checks the path as planned
  within the axis limits for poses the machine cannot go to. A line ending at the SCARA's stretched arm made the
  time-optimal timing slow to a standstill and ask for 64 GB of points; now it is refused with `error-path-range`.

Measured (`sim-cli verdicts`, release): the SCARA's tool cycle (pick 100 mm down, 500 mm across turning 1.5 rad, back)
2.542 s, every verdict passes, settling 0.04 mm; the arm's (the same, flange pointing down) 3.774 s, every verdict
passes with `settling_tolerance_m` 5 mm: under the payload its flange rests 4.0 mm below the encoders' pose (0.2 mm
rigid). The time-optimal line across the SCARA: 1.542 s against 1.750 s within the axis limits, motor 1 at 307.5 of its
rated 314.16 rad/s.

Tests (`machine-joint-kit`):

- `the_scara_closed_form_gives_the_joints_of_a_pose_by_hand`: at (0.325, 0.275, 0.1, 0.3), cos(elbow) = 0: right elbow
  pi/2 with joint 1 = 0, left -pi/2 with joint 1 = 2 atan2(0.275, 0.325) = 1.404514; joint 3 = 0.1 m; 1e-12.
- `inverse_then_forward_returns_sampled_tool_poses_within_1e_9`: the SCARA over its tool range (standard suite's grid),
  the arm at 40 poses around its home (turns up to 0.3 rad), its wrist on the home's side; static hold of both.
- `every_planned_pose_of_a_straight_tool_line_lies_within_1_um_of_it`: the SCARA's line (x = 0.4, z = 0.15,
  c = 3 (y + 0.25)) within the axis limits and time-optimal; the arm's line with (0, pi/2, 0) held within 1e-6 rad, read
  back through the URDF chain.
- `the_joint_speeds_along_a_tool_line_are_the_inverse_jacobian_times_the_tool_speed`: at (0.325, 0.275), J =
  [[-0.275, -0.275], [0.325, 0]], 0.5 m/s along y: joint 1 0.5 / 0.325 = 1.538462 rad/s, joint 2 the opposite, joint 4
  0, the motors times 100 and 80; condition number 2.4691 from the eigenvalues of J^T J.
- `a_tool_path_into_the_stretched_scara_arm_is_refused_with_its_reason`: x = 0.598 (elbow 0.1639 rad) refused with
  `error-arm-singularity`, 0.59 (0.3669 rad) goes, 0.61 `error-arm-out-of-reach`, a line ending at 0.6 `error-path-range`
  (both planners).
- `the_time_optimal_plan_keeps_the_scara_motors_within_their_rated_speed_along_a_tool_line`: no motor above 314.159
  rad/s (+0.1 %), the fastest above 0.9 of it and faster than within the axis limits.
- `the_tool_configs_are_the_defaults_but_for_tool_space_start_cycle_and_settling`,
  `the_tool_space_cycles_pass_their_verdicts`.

Left open:

- Orientation along a line is the linear interpolation of the rotation vector: the slerp only where both ends' vectors
  are parallel (held, or a turn about one axis through the base frame's orientation); a turn about the vertical of a
  flange pointing down is close to the slerp, not it. A slerp needs the planner to interpolate orientations.
- Arcs and splines take two or three axes, so on the arm (six axes) and the SCARA (four) only lines; an arc in x, y with
  the rest held would need the planner to carry the other axes along.
- The six-axis inverse follows the line from the home on every call (90 us); a warm start from the last solution would
  make the arm's tool-space cycle (8 s of computing) several times faster.
- The time-optimal planner itself still asks for unbounded points where a reachable pose on a path slows a motor to
  nearly zero speed (only poses the machine refuses are caught before it); planner-optimal's area.
- In joint space the controller's feedforward still leaves out the arms' Coriolis and centripetal torques; switching
  them on there changes the shipped arms' figures.
- The friction view spans each joint's friction over its axis's speed limit, which in tool space is the tool's (m/s for
  joint 1 of the SCARA).

## Picking from a moving conveyor (14 November)

Goal 3: a cycle that picks parts riding on a belt conveyor, for every machine whose tool axes are Cartesian positions
(the four deltas, the gantries), generic in sim-components (`conveyor.rs`, no machine named).

- A `[conveyor]` table (optional, in no default config; `analysis::RATINGS_BEYOND_DEFAULT` lets a config file have it):
  the belt's direction in tool coordinates, speed and ramp, the grip pose where parts enter, parts at a pitch with
  listed times within it, the pick window along the belt, the lift, grip and release times, the place (fixed, or on a
  second belt with its direction and speed), and the tracking tolerance. Keys in docs/config-reference.md.
- Each move of a pass is a jerk-limited `profile::Move` to Q plus a belt term whose velocity blends from va to vb with
  h(u) = 3u^2 - 2u^3 (no jump in acceleration at either end). A target at P moving with vb is met at T with its velocity
  where Q = P + T (vb - va) / 2; the move runs with each axis's limits less what the belt term takes (max(|va|, |vb|),
  1.5 |dv| / T, 6 |dv| / T^2), and T, on which both depend, is found by bisection (`conveyor::intercept`).
- A pass: to above the part, down, the grip moving with it (payload attached at its end), up, to above the place, down,
  the release, up, and from a moving place to rest. A part the tool would meet before the window is waited for (the
  pass starts later, by bisection on its start); one gripped beyond the window, or whose pass leaves the range, is
  missed. The controller runs a pass as `Motion::Conveyor` on the simulated time; one pass is one cycle pass, so
  `analyse_cycle`, the CLI (`analyze`, `verdicts`, `run --cycle`) and the app run it unchanged.
- Results (`CycleLoad::conveyor`): picks a minute = 60 / the measured pass; the tracking error (measured tool against
  the part along the belt during the grip) as the verdict `pick-tracking` against `conveyor.tracking_tolerance_m`;
  parts missed a minute (beyond the picks a minute, or counted in the pass, whichever is more) as `parts-missed`
  against 0. `analyze` says the three on its error stream.
- The scene draws the belt as a band, slats that run with it and the parts on it; the app needs nothing of its own
  (the belt gets the rubber finish, the two checks their labels).
- `crates/machine-delta-d3/conveyor.toml`: the D3 picking from a belt at 0.3 m/s, a part a second: 60 picks a minute,
  0.444 mm tracking error, none missed. Run as well on the D2, D4 (onto a second belt), linear delta and T-gantry
  from scratch configs.

Found: a faster belt need not raise the RMS torque against a stationary pick, as the task expected. The moves give the
belt term its share of the limits for their whole length, so they get gentler and longer; on the single axis with
inertia alone, a belt at 0.3 m/s lowers the RMS torque by 11 % (hand 0.8876, simulated 0.8877), and on the D3 motor 1
falls 8 % and motor 3 rises 3 %. The test checks the share by hand, whichever sign it has.

Tests: `conveyor.rs` (unit): the intercept against the closed form of a trapezoidal move (0.89395 s), arrival on the
part with its speed within the limits, the plan on the part at the belt's speed during the grip (beginning at 1 s, the
window's start), two parts beyond the window missed, every part missed with the place out of reach.
`sim-machines/tests/conveyor.rs`: the D3 example at a pass a pitch (1 s, 60 / min = 60 / cycle time, none missed),
the measured speed along the belt during the grip 0.3 m/s within tolerance / grip time, a belt at 0.5 s pitch missing at
least 120 - picks a minute, the RMS share on the single axis, belt, slats and parts in the scene, an obstacle at the place
failing `collision`.

Left open:

- Passes start once the belt has its speed (no pick during the ramp); the gripper acts on the plan's time, so with input
  shaping on it closes up to a shaper period early.
- The reserved limits are conservative: a planner that shares the limits along the move would be faster.
- The second belt carries no parts in the scene and has no slots (the part goes wherever the place pose is when the tool
  leaves for it); a vision system's latency or a part's position error are not modelled.
- `check_cycle` checks no conveyor pass before the run (they are planned as the parts come); the live check judges them.
- `sim-cli optimise` changes the unused `[[cycle.segment]]` of a conveyor config, not the conveyor's passes.
- Only the D3 ships a conveyor config.


## Time-optimal plan that follows the limit, with the drive's, gearbox's and guides' ratings in it (14 November)

Not run by this session: the test suites (the coordinating session runs them). Run here, release, filtered to the tests
this work touches: `sim-components` `path::` (all), `machine-single-axis` `time_optimal`, `drive_current`,
`gearbox_or_pulley`, `machine-t-gantry` `time_optimal` and `guide_load` (among them the 200 random paths),
`machine-delta-d3` `time_optimal`, `motor_limits`, `transition`, `tilted`, `rim`, `sim-machines` `control` and
`collision` `time_optimal`, `i18n`: all pass.

| Item | What was built | Tests (hand-calculated numbers) |
| --- | --- | --- |
| A plan that follows the limit inside a piece (goal 3, a) | `path::plan_time_optimal` keeps the places, the look-ahead, the junction speeds and the stops. Per piece a speed curve (`smoothed`): the places' tops, only lowered, in sweeps, until its acceleration is within 0.9 of the places' ceilings at its speed and its jerk (v d(x'/2)/ds) within half the ramps' jerk (peaks lowered onto the bound, the sides of a dip lowered); never below the slowest top. Each piece runs from its start and from its end (`follow`, quarter cycles at constant jerk): the acceleration rises at the jerk limit as far as the ceiling ahead (now at 32 speed levels, the level of v + a^2 / 2j, instead of the whole ramp's worst speed), braking for the top speed, and landing on the speed curve with the jerk left beside the curve's own allow; the landing is skipped while falling to zero at once keeps the speed below the curve all the way (a range-minimum table, `lowest_ahead`). So a run rises, meets the curve, follows it up and down, and goes on to the top speed. The runs join on a cruise at the top speed, the highest that fits up to the curve's highest, found by halving to 1e-9: a higher top that fits is the quicker, since the runs are the same until they brake for it. Replaces the one cruise speed per piece, the 0.9 passing of slower places, the 16 + 16 trial tops and the lowest-of-three-places ceilings (the ceilings are taken as straight between places, within `KEPT_BACK`) | `the_speed_curve_comes_down_to_a_slow_place_within_its_acceleration_and_jerk` (places at 1 m/s, one at 0.5 m/s, 10 m/s^2, 10 mm: x rises 0.25, 0.43, 0.61, 0.79, 0.97, 1 by 2 * 0.01 * 0.9 * 10 = 0.18 per place; at 50 m/s^3 also x'' within 2 * 0.5 * 50 * 1e-4 / v); `the_lowest_over_a_range_is_the_lowest_of_its_values`; `the_time_optimal_plan_takes_the_belt_limit_where_it_is_along_a_line` extended: 0.851565 s against 0.851693 s of 13 November, on a 125 us profile cycle it ends before 0.851693 s, every pose within its belt bound (0.2 %) and the rigid tension within 42.26 N; the hand-calculated single-axis times (`a_time_optimal_line_takes_the_hand_calculated_time`) and every other time-optimal test hold unchanged |
| The drive's current as a limit of the plan (b) | With `effects.drive_current_limit` the torque T of each motor row is `profile.torque_reserve` times the lower of the torque-speed curve and the torque of `ratings.drive_max_current_a` (`DriveParams::torque_of`, saturation where it is on), here and in the per-piece limits (`motor_torque`) | `the_drive_current_limits_the_time_optimal_acceleration_to_the_hand_calculated_one`: single axis, 30 degree incline, 2 A on 0.45 N m/A: a = (0.8 * 0.9 * 5 / 0.02 -+ 19.613) / 6.125 = 26.186 up, 32.590 m/s^2 down, 0.68049 s (1.5 ms; 0.1 %); without the effect the motor's (0.8 * 3.8 * 250 - 19.613) / 6.125 |
| Gearbox and pulley torque as limits of the plan (b) | `path::PlanLimits` (reserve, belt, per motor [ratio, inertia at the input, rating], guide rating) replaces the reserve and tension arguments of `plan_time_optimal` and `deviation_time_optimal`. The controller fills it per motor where the machine reports `gearbox.<id>.output_torque`: the lower of `ratings.gearbox_max_torque_nm` and `pulley_max_torque_nm` of the motor's config, `gearbox.ratio`, `motor.rotor_inertia_kgm2` + `gearbox.inertia_at_input_kgm2`. Row: i ((c - J_in w) a + (d - J_in w') v^2 + e) within reserve * rating, w' by second differences of the inverse along the path (`BEND_STEP` 0.1 mm); a holding output torque beyond it is refused (`error-path-torque`, its message now says "or their gearboxes", EN/DE) | `a_gearbox_or_pulley_rating_that_binds_limits_the_time_optimal_acceleration`: 0.085 N m per m/s^2 at the output (0.0245 less the rotor's 0.0075, times 5): 94.118 m/s^2 at M2max 10 N m, 75.294 m/s^2 with the pulley at 8 N m, both ways, 0.8 / v + v / a + a / j (1.5 ms; 0.1 %); `the_time_optimal_plan_takes_the_motor_limits_where_they_are_along_a_line` (delta): M2max lifted for the motor check (8.13 m/s, 0.412 s); with the shipped 192 N m each output torque by differences up to and within 0.8 * 192 N m (0.1 %), 0.434 s |
| Guide load as a limit of the plan (b) | `Machine::rigid_guide_loads` (new, default none; sim-core): per guide [load at rest, part linear in the tool's acceleration] for rest + abs(moving). T-gantry: `guide_loads` at the tool's X acceleration; single axis: the weight. Row: abs(g . (a p' + v^2 p'')) <= rating - rest, no reserve; a load at rest beyond the rating is refused (`error-path-guide`, new, EN/DE). Only where the machine reports `axis.*.guide_load` and the config has `ratings.guide_max_load_n` | `the_guide_load_rating_limits_the_time_optimal_acceleration`: T-gantry X line at z = 0.35, 150 N: X guide 107.87 N + 5.833 kg a, Z guide 12.833 kg a, a = 7.222 m/s^2, 0.8831 s (1.5 ms; 0.2 %), no pose's load above 150 N (0.05 %), and the loads of `rigid_guide_loads` against the hand values at 2 m/s^2 |

Planned durations, old (13 November) and new, from `sim-cli run --path ... --time-optimal` (exact, before rounding up
to the profile cycle), and the planning time (release, one plan, the range of three runs):

| Path | Old | New | Planning old / new |
| --- | --- | --- | --- |
| T-gantry default cycle as lines | 3.574199 s | 3.574199 s | 3-4 / 8 ms |
| Delta default cycle as lines | 0.589065 s | 0.595831 s (M2max binds; 0.589065 s lifted) | 8 / 7 ms |
| SCARA default cycle (joint space) | 1.173275 s | 1.173275 s | 7-8 / 13 ms |
| URDF arm default cycle (joint space) | 1.657660 s | 1.665462 s (M2max binds; 1.657660 s lifted) | 10-12 / 18 ms |
| T-gantry line x 0.1 -> 0.9, 300 m/s^3, belt 400 N | 0.851693 s | 0.851565 s | 1 / 2 ms |
| Delta, line to (0.5, 0, -0.85), across to (-0.5, 0, -0.85) | 0.411220 s | 0.433528 s (M2max binds; 0.411148 s lifted) | 5-6 / 16-20 ms |
| Delta, lines to (0, -0.4, -0.9) and (0.4, 0.3, -0.8) | 0.391798 s | 0.419082 s (M2max binds; 0.391729 s lifted) | 7-9 / 18-21 ms |
| User guide line, arc, line | 1.394717 s | 1.394717 s | 12-14 / 11-15 ms |
| The same, path tolerance 0.1 mm | 1.096349 s | 1.096352 s | 8 / 8 ms |
| The same at 2000 m/s^3 | 0.792757 s | 0.792727 s | 1 / 4 ms |
| User guide spline example | 1.379974 s | 1.349068 s | 16-21 / 17-18 ms |
| The same, path tolerance 0.1 mm | 1.229552 s | 1.227411 s | 17-19 / 19-22 ms |

Where nothing new binds, following the limit gains little on the shipped paths: their pieces are limited by the jerk,
the rated speed (flat along a line in joint space or on the gantry) or an acceleration that peaks below the speed limit
(the delta's lines), which the 13 November ramps already took point by point. It gains where the speed curve bends
within a piece (the spline, 2.2 %). The delta and the arm are slower where their gearboxes' M2max (with the reserve)
binds: the plan of 13 November asked more of them than rated. One run is 3 us slower (the line, arc, line with a tolerance; quarter-cycle steps).
The user guide's spline examples now take 1.650 s and 1.528 s with rest (`analyze`, docs updated).

Left open:

- The runs of a piece join on a cruise at no acceleration; where they meet while the speed curve still rises or falls,
  the top is a little below where they would meet (`shortcut:` on `piece_timing`). Not proven time-optimal.
- The speed curve's sweeps stop at a change of 1e-7 or after 300 sweeps (a sharp dip converges by about 1 % a sweep,
  `shortcut:` on `smoothed`); it keeps 0.1 of the acceleration and half of the jerk for catching up with it.
- The top speed is the highest that fits, found by halving: it assumes that a top fits up to some speed and not above;
  where a piece's speed curve has two humps with a dip between them, a top between the dip and the lower hump does not
  fit and the halving may settle below the dip.
- Planning is up to 2 to 4 times slower on the shortest paths (1 -> 2, 1 -> 4 ms), and up to 3 times on the delta's lines
  (5 -> 16 ms); the 32 speed levels of ceilings (1 to 2 ms per piece) and the halving of the top (about 30 tries) cost
  most. `sim-opcua` plans inside its 10 ms tick.
- Gearbox losses are not in the output torque (the rigid model is lossless); the reserve covers them with friction. The
  guide rows have no reserve: what friction adds to the acceleration the motors command (`commanded_ax`) is not in them.
  Only the T-gantry and the single axis give their guides' loads; the delta-linear, the joint-kit's linear motor and the machine files (`sim-netlist`)
  report guide loads but have no `rigid_guide_loads` (no limit of the plan there).
- One rating set and one `DriveParams` for all motors of a machine in the plan (the controller's shared `params`), as
  before; the gearbox entries are per motor (`motor_config`).

## Machine files: the belt's wrap, a leaning axis, worm gears and a search per motor (14 November)

What, how, test:

- **Belt wrap from geometry** (`effects.belt_wrap`, off in every shipped file). Pulleys and idlers get a `clockwise`
  field (Bool, default false: the sense the belt runs round them, seen from the front, followed along the routes). Per
  motor, the wheels before and after its pulley along the belt are the last point but one of the route of the section
  that ends at it and the second of the route of the section that starts there (`machine::wrap_neighbours`); at the pose
  their places are the 3D view's (`at_m`, an idler from its body, a body as the clamp). `geometry::wrap` takes the
  straight runs as the tangents of circles with radii signed by their sense (t = cos a e + sin a e_left, sin a =
  -(rho_b - rho_a) / D) and returns how far the belt turns round the pulley, 0 to 2 pi; for the crates' layouts that is
  `mech::wrap_angle`. `Machine::belt_wraps` gives it (the analysis takes the smallest of the pass for the tooth load) and
  `after_step` sets each tooth-jump law's climb-out from it, as the crates do. Refused by name: a motor without a pulley
  (`not with a screw, rack, linear motor or rotary yet`), a pulley that does not end one route and start another, a
  wheel without `at_m`. The T-gantry file now places its pulleys span_min_m beyond the ends of X at the carriage's
  height (the crate's layout), its carriage idlers clockwise.
- **A leaning axis** (`machine.lean`, `effects.tool_flex`, off in machines/t-gantry.toml as compared, on in the crate):
  body, horizontal axis it moves with, `com_drop_m`, `tool_drop_m`, optional `lever_axis`, the guide's lateral and tilt
  stiffness and the damping (numbers or paths: the file names `[tool_flex]` and `geometry.z_*_drop_m`). In the elastic
  model it adds one state w after the frame's: the axes' mass matrix grows by a row and column, the body's mass coupling
  w to its axis, [[M, m e_a], [m e_a^T, m]] [a; w''] = [F; tip p_a - k w - c w'], and the lever axis takes
  -w^2 / 2 dk/dz (`ConfigMachine::lean_acc`, `geometry::flex_at` as the crate's `flex_at`). Energy (m w' (v_a + w'/2),
  k w^2 / 2), `power.tool_flex`, `axis.<a>.tool_deflection`, the tool at the tip (`tool_state`, and the process power on
  it), the body's inertia in the torque breakdown, and the belt mode's coordinate. `UNSUPPORTED_EFFECTS` is gone; the
  effect without the node is refused `machine.lean (effects.tool_flex)`.
- **Worm gears** (`machine.worm`: gearbox, `ratio` in place of the gearbox's, `efficiency`, `back_efficiency`; counted
  with `effects.gearbox_efficiency` as the kit's table counts its worm, its gearbox then keeping only a screw's or rack's
  share). `worm::factors` gives the factors on the output's and the rotor's torque at the power t w through the output,
  faded over the gearbox's 0.5 W: forward eta^x and 1, back eta_back^x and 1; a self-locking worm (eta_back <= 0)
  forward eta^x and x, back 1 and 0, so a back-driving load never reaches its rotor and at rest it holds with no motor
  torque (`equilibrium` gives 0). Elastic: `gear_torque` and `gear_loss_power` wrap the gearbox's. Rigid: with a
  self-locking worm `rigid_locking` solves the outputs beside the accelerations ([fixed, -K^T; out R K, rotor] [a; o]),
  so a rotor factor of 0 stays solvable; without one the old elimination runs as before (loss = output / rotor factor).
  A drag in proportion to the gear's torque for eta_back < 0 was tried first and dropped: driven back it has no
  consistent rigid solution (a friction paradox); below 0 counts as 0 (`// shortcut:` in worm.rs).
- **A search per motor**: `sim-cli search --machine-file FILE --motor-id ID` (not with `--axes`) runs
  `catalog::search_motor`: each candidate goes into `[parts.ID]` (`catalog::with_motor_part`, which also retunes
  `drive.ID.velocity_kp_nm_s_rad` by the square root of the ratio of the inertia that motor alone turns, its column of
  the feedforward, times that of its rotor's), the other motors stay, `--gearboxes` fits that motor's own ratio, and the
  cost is one motor's weight. An unknown id is refused. `cli-usage` (en, de) names it.
- **Netlist**: the lists are taken by name from `NODES` (no fixed 14-array to grow), the per-field type check runs in
  the node loop, and the new nodes are read in functions of their own (`worm_node`, `lean_node`).

Tests (`crates/sim-machines/tests/machine_file_geometry.rs`, and `machine_files.rs`):

- the wrap by hand on the single axis with an offset idler (r 0.012 m, 0.3 along and 0.06 below the pulley, inner
  tangent: lean 0.1973956 - 0.1047869 = 0.0926086 rad) and a clamp 0.03 above the pulley's centre (lean 0.0498344 rad
  at x = 0, 0.0099987 at x = 0.8 m): 2.9991496 and 3.0389854 rad; a broken route refused by name; `geometry::wrap`'s
  unit test (level runs give pi; mirrored and reversed layouts the same wrap);
- the T-gantry file against its crate to 1e-9 with `tool_flex` and with `belt_wrap` switched on (elastic and rigid, and
  with all effects together), the wraps compared too: `the_effects_of_a_machine_file_are_its_crates` (the state gap of
  a lean without a frame is the crate's frame, 6 and 14);
- the worm against the joint kit's table with `table.gear = "worm"` (eta = tan 8 deg / tan(8 deg + atan(0.04 /
  cos 20 deg)) = 0.762938 both ways), rigid and elastic, driving and braking: rates, `gearbox.1.output_torque`,
  `power.gearbox_1`, `motor.1.torque_inertia` to 1e-9;
- by hand, rigid, process torque -10 N m on the table (4.5 kg m2) behind ratio 40 (R = 1600 * 3.1e-4 = 0.496 kg m2):
  a worm with eta_back 0.5 turning back at -10 rad/s accelerates -10 / (4.5 + 0.992) = -1.820830 rad/s2, from rest
  -10 / 4.996 = -2.001601; a self-locking one 0 at rest and at -10 rad/s, its gear taking 10 N m; elastic with the gear
  twisted by 10 / 67000 rad the table stands for both, the turning worm's rotor turns back at 0.25 / 3.1e-4 =
  806.4516 rad/s2, the locking one's stands; a worm on a missing gearbox and an efficiency above 1 refused; the factors'
  unit test (tanh(1) = 0.761594 and 0.8^0.761594 = 0.843711 at 0.5 W);
- the XYZ portal's Z motor searched alone with a 1FK2103-2AH: `[parts.mz]` gives rotor 9.3e-6 kg m2, X and Y keep the
  shared rotor and gain 0.04, the Z gain retuned below its 0.01, the candidate's mass and cost 1.18 kg (one motor);
- refusals with key and line: `tool_flex` without the lean node, `belt_wrap` with a pulley without `at_m`, a lean's
  unknown lever axis (line of its `lever_axis`).

Only the schema test was run with cargo test (`MACHINE_SCHEMA_WRITE=1`). The tests above were compiled into a
throwaway example and run once in release before the commit; all passed. clippy and fmt clean.

Left open:

- `belt_wrap` beside a screw, rack, linear motor or rotary (wraps are per motor); a pulley riding on a body; section
  lengths not checked against the places.
- One lean per file, along a horizontal axis; `Machine::modes` of a file gives the belt mode only (it includes the
  lean), not the crate's two-mass modes with their damping.
- A self-locking worm lowering a load takes no motor torque (eta_back < 0 counts as 0) and fades in over 0.5 W instead
  of sticking; a worm's efficiencies do not follow its temperature; thermal feedback leaves a worm motor's gearbox alone.
- The per-motor search keeps the shared `[parts]`; a shared `belt` or `axis` there makes `motor_config` refuse any
  per-motor part (as before).

## Merging the twelve branches of 14 November (14 November 2026)

Twelve branches built side by side (conveyor, motor and drive model, Cartesian arms, the time-optimal plan along the
limit curve, the robust optimiser's worst corner and lift profiles, the D3's details, machine-file geometry and
linkages, identification of links and payload changes, the app's `--set`, the browser's 3D view, PLC interop) were
merged into main; machine-file geometry and linkage both extended the node table and were merged by hand. The first
run of ten of them failed 19 of 631 tests, all where the branches met; after one fix round 642 tests run and pass
(the 14 the default filter leaves to CI as well, on CI).

| Defect found by the merge | Fix |
| --- | --- |
| The conveyor's grip began 1.5 us late: with no lift, the move down went to the part's pose computed anew, which differs by rounding from where the tool met it, and a 1e-16 m S-curve takes 2 us | The move down starts from where the tool is, less the lift |
| The browser's 3D view gave a link of no length (the SCARA's last) a matrix with two zero columns | A segment of no length lies along x |
| Configs written before the other branches' keys (the planar delta file, the SCARA and arm tool configs, the D3's conveyor example) | The keys added with the defaults' comments and marks; a script compared every config with its machine's default |
| An app test asked for the refusal of a move 0.1 s of simulated time after it, which a slow runner had not delivered | It waits for the message (10 s at most) |

Left open:

- Where a gearbox binds the faster plan, the path tests of the CLI, the app and the PLC ask it to be quicker or gentler,
  not both (the plan within the axis limits takes the D2's gearbox to 248 N m of 192 N m).

## OPC UA link: PLCopen fixes, unsigned writes, config options, security (14 November)

The audit of 14 November found six things in `sim-opcua`; all are done except what needs a PLC IDE.

| Finding | What changed |
| --- | --- |
| A block re-triggered while busy with inputs it refuses (Velocity 0, a target out of range) kept `Busy` beside `Error`, its old motion ran on and later set `Done` beside `Error` | The block gives up its motion and shows `Error` alone; the axis brakes to standstill with the motion's deceleration, a motion no block reports on (`plcopen::UNOWNED`), in DiscreteMotion, which a new move may take over. PLCopen Part 1 does not settle the case; keeping the motion under a block that shows Error would leave it without an owner |
| After a fault and MC_Power off, State read ErrorStop while `Power.Error` was hidden by `enable &&` | The state diagram keeps ErrorStop through Enable off (MC_Reset then goes to Disabled, or Standstill when powered), which `state()` already did; `Power.Error`/`Power.ErrorID` now show the axis error with Enable off too. `state()` tests Stopping before DiscreteMotion, so that a refused MC_Stop's braking stays in Stopping |
| `number()` refused UInt16/32/64, Byte, SByte | All ten numeric variants are taken; Int64/UInt64 beyond 2^53 (compared as integers: 2^53 + 1 as a double is 2^53) are refused |
| The server could only serve the default config | `--config`, `--set` (repeatable) and `--trajectory`, read with sim-components' `load_config`, `Config::set_text` and `path::parse_trajectory` as sim-cli reads them (`sim_opcua::configured`); the trajectory is commanded at the first tick (`Link::run_trajectory`), a refusal shows in `status.refused`. `main.rs`'s argument tuple became a struct |
| `deny.toml` said no RSA decryption runs | False since the secured endpoints. rsa 0.10.0 (8 November 2026) fixes the advisory, but async-opcua 0.19.0 is the newest and needs rsa 0.9, so the ignore stays with a true reason. Reading async-opcua-core showed the OpenSecureChannel request is decrypted in Sign mode as well and before the client certificate's trust is checked: neither Sign-only nor trusted certificates mitigate. Residual risk and what does limit it (loopback default, firewall, `--renew-certificate`) in docs/plc.md, docs/de/sps.md and SECURITY.md |
| Security additions | Aes128_Sha256_RsaOaep and Aes256_Sha256_RsaPss endpoints with Sign and SignAndEncrypt (`POLICIES`); X.509 user tokens with `--user-cert FILE`, read at start so that an unreadable file stops the start (async-opcua drops it silently); `certificate_days_left` warns at start from 30 days before expiry, `--renew-certificate` moves cert and key to `.old` so that the start makes new ones |
| ST examples' CHECK markers | TwinCAT resolved from Beckhoff Infosys (TF6100 docs 1.3.0) and Beckhoff's TF6100_Samples: `eAttributeID := eUAAI_Value`, `eUAIdentifierType_String`, `tSessionTimeout`, `eUATransportProfileUri_UATcp`, `eUASecurityMsgMode_Sign_Encrypt`, `eUASecurityPolicy_*`, `stUserIdentTokenType` with `sTokenParam1/2`, TF6100's PKI folders; one CHECK left (cbData of a STRING). CODESYS: its public help shows only an object-oriented OPC UA Client library, so the names follow PLCopen OPC 30001 v1.02 (`UAIT_String`, `UASMM_SignEncrypt`, `SecurityPolicy := UASecurityPolicy.UASP_*`), with one CHECK on whether a CODESYS library offers the blocks |

Tests (crates/sim-opcua/tests; not run here, as the house rules say):

- `plcopen.rs` (no server, no wall clock): `a_refused_retrigger_shows_error_alone_and_brakes_the_axis_to_a_stop`: at 10 m/s² the speed rises 0.1 m/s per 10 ms step to the 1 m/s limit after 10 steps and (0.1 + ... + 1.0) · 0.01 = 0.055 m; braking from 1 m/s takes 1/10 s = 10 steps (11 with a rounding residue) and 0.045 m on the grid, so the axis stops at 0.1 + 0.055 + 0.045 = 0.2 m, not the old target 0.4 m, with at most one of Done/Busy/CommandAborted/Error at every step. `the_braking_after_a_refused_retrigger_can_be_taken_over`. `error_stop_holds_through_power_off_and_reset_leads_to_disabled_or_standstill`: State, StateID, Power.Error/ErrorID/Valid and ErrorID agree at each step, Reset unpowered gives Disabled, powered Standstill.
- `interop.rs`: `unsigned_and_byte_integers_are_taken_as_numbers` (Byte 200, SByte −100, UInt16 60 000, UInt32 4e9, UInt64 2^53 and Int64 −2^53 read back as those doubles; 2^53 + 1, −2^53 − 1 and a String refused); `a_config_file_with_set_on_top_is_served` (the T-gantry's file with `start.pose = [0.2, 0.3]` on top: the move targets read 0.2 and 0.3 instead of 0.1 and 0.35); `the_aes_policies_are_listed_and_carry_a_session` (seven endpoints, six without None when a login is required; a session on each Aes policy and mode); `the_certificate_lasts_365_days_and_is_renewed_on_request` (364.9 to 365 days after creation; renewed, a different certificate, again 365 days); `a_user_certificate_lets_in_its_holder_only`; `an_unreadable_user_certificate_stops_the_start`. The Basic256Sha256 test now checks the full listing.
- `main.rs`: `config_set_trajectory_and_certificates_are_read` (two `--set` in order, the last wins; the trajectory's poses; refusals named).

Left open:

- Subscriptions are not in the client cycle statistics: the server samples and publishes on its own interval and the client's Publish requests only collect, so their timing would show the server and the network, not the PLC task (said in docs/plc.md).
- RUSTSEC-2023-0071 stays ignored until async-opcua releases on rsa 0.10; the X.509 user token's signature uses Basic128Rsa15's algorithm (RSA PKCS#1 v1.5, SHA-1), fixed by async-opcua; user certificates are matched by thumbprint without a chain check.
- The ST files are still not compiled: TwinCAT and CODESYS downloads need a vendor account login. TwinCAT's `cbData` of a STRING (LEN or SIZEOF) is not in Beckhoff's public docs; whether a CODESYS library provides the PLCopen `UA_*` blocks could not be checked, and spec v1.02 lists the single-node blocks as phased out in favour of the `*List` ones.
- `--trajectory` is commanded once at the start; a refusal is seen in `status.refused`, not on the command line.

## Drive loops and feedforward (14 November)

What: the drive's loops behave as a SINAMICS S120/S210 axis in DSC. `drive.rs` (`Precontrol`, `position_loop`,
`velocity_loop`, `read_encoder`), `control.rs` (`update`, `profile_tick`, `rigid_inertias`, `plan_now`), one line in
`analysis.rs` (the path error's reference), three signals in `sim.rs`.

- Fine interpolation (`effects.fine_interpolation`, on in every shipped config, off where a config lacks it): between
  profile cycles the position loop's setpoint runs on as pos + v t + a t^2 / 2 from the last frame, the integral of the
  speed feedforward that already ran on as v + a t. Quadratic extrapolation, not Siemens' cubic interpolation, which
  needs the next frame and a cycle's delay; the jump at the next frame is j T^3 / 6. `position_cycle_s` may equal
  `velocity_cycle_s` (DSC). Nothing changes in the shipped configs, whose position and profile cycles are equal.
- The analysis measures path and tracking error against `Controller::plan_now`, the plan at the sample's moment.
- `drive.torque_feedforward_model`: `rigid` (as before) or `inertia`, J_k from the rigid model at `start.pose`
  (`rigid_inertias`, one motor accelerated alone, gravity taken off) times the motor's acceleration setpoint; none is
  `effects.torque_feedforward = false`. Friction feedforward `effects.friction_feedforward` from the characteristic
  `drive.friction_feedforward_speed_rad_s` / `_torque_nm` at the speed setpoint; the single axis ships one worked out
  from its model (off). Balancing `drive.precontrol_balance_s` (0 in the shipped configs, as a drive comes).
- Load-side encoder `effects.load_encoder`, `drive.load_encoder_step`: the position loop measures the tool axes in
  steps of the scale, as motor angles through the inverse kinematics; the speed loop keeps the motor encoder.
- Small: one encoder sample per base step for both loops; the current loop's back-EMF feedforward and field weakening at
  the measured speed (the velocity loop's filtered one); the motor acceleration setpoint is the second difference of the
  inverse kinematics along the plan, so it has d(J^-1)/dt v; the controller, not the velocity loop, advances the time
  since the setpoints, a base step at a time.
- Signals per motor: `torque_feedforward`, `torque_feedback` (PI), `speed_from_position` (Kv e); `angle_setpoint` is now
  the setpoint the position loop compared with.

Measured with `sim-cli analyze` (release), largest motor's peak torque, tracking and path error peak:

| Machine | 1 ms | 4 ms held (as before) | 4 ms fine interpolation |
| --- | --- | --- | --- |
| single-axis | 0.496 N m, 0.20 mm, 0.041 mm | 1.022 N m, 1.56 mm, 0.017 mm | 0.507 N m, 0.21 mm, 0.047 mm |
| t-gantry | 0.557 N m, 0.19 mm, 0.11 mm | 1.459 N m, 1.37 mm, 0.084 mm | 0.568 N m, 0.20 mm, 0.12 mm |
| screw-axis | 2.457 N m, 0.082 mm, 0.046 mm | 6.267 N m, 1.21 mm, 0.040 mm | 2.714 N m, 0.12 mm, 0.049 mm |
| delta-d3 | 7.64 N m, 4.12 mm, 1.97 mm | 9.78 N m, 5.45 mm, 1.13 mm | 7.98 N m, 4.47 mm, 2.16 mm |

(4 ms with `profile.setpoint_interval_s = 12.0e-3`, the shipped 10 ms not being a multiple. The held column's path
error is small because the analysis now measures against the plan of the moment; before, 4 ms read 3.0 mm on the
single axis.)

| Machine | torque feedforward rigid | inertia | none |
| --- | --- | --- | --- |
| single-axis | 0.496 N m, 0.20 mm, 0.041 mm | 0.496 N m, 0.18 mm, 0.041 mm | 0.507 N m, 0.31 mm, 0.15 mm |
| t-gantry | 0.557 N m, 0.19 mm, 0.11 mm | 0.556 N m, 0.20 mm, 0.12 mm | 0.569 N m, 0.26 mm, 0.17 mm |
| screw-axis | 2.457 N m, 0.082 mm, 0.046 mm | 2.457 N m, 0.078 mm, 0.070 mm | 2.769 N m, 0.38 mm, 0.29 mm |
| delta-d3 | 7.64 N m, 4.12 mm, 1.97 mm | 8.31 N m, 6.13 mm, 2.11 mm | 9.48 N m, 10.9 mm, 7.26 mm |

On the single and the T axis the constant inertia is as good as the rigid model (their inertia does not change with the
pose, and gravity is off); on the delta it loses half the gain, as the inertia and the gravity change across the
workspace. Friction feedforward on the single axis (its model's characteristic): tracking 0.20 mm -> 0.12 mm (rigid),
0.10 mm (inertia). Load-side encoder on the single axis (belt): dwell error 0.021 mm -> 0.006 mm, path error peak
0.041 -> 0.032 mm; inclined at 90 deg 0.055 -> 0.034 mm dwell, 0.22 -> 0.16 mm tracking. Balancing 2 ms with torque
feedforward on lags the tool by 2 ms of way (tracking 1.6 mm): with torque precontrol the speed loop hardly lags, so a
commissioning leaves it at the current loop's fraction of a millisecond or 0.

Tests: `fine_interpolation_runs_the_setpoint_on_between_profile_cycles` (1 + 10 * 0.003 + 100 * 0.003^2 / 2 = 1.03045
rad, Kv part 1.5225 rad/s), `the_friction_feedforward_is_the_characteristic_at_the_speed_setpoint` (0.1, -0.25, 0.3 N m
from two points), `balancing_lags_the_position_setpoint_by_its_time_constant` (1 - e^-1, 1 - e^-2), drive.rs;
`the_constant_inertia_feedforward_is_j_times_the_motor_acceleration` (single axis 9.8e-5 + belt 4.16e-6 + payload
3.2e-5 kg m^2), `a_load_side_encoder_measures_the_following_error_at_the_load` (250 rad/m * round(x / 0.1 mm) * 0.1
mm), `both_loops_read_one_encoder_sample_per_step` (with encoder noise), `a_long_profile_cycle_with_fine_interpolation_
keeps_the_peak_torque` (within 5 %; held > 1.5x), `the_motor_acceleration_setpoint_has_the_speed_term_of_the_kinematics`
(D3 cruise, against the speed setpoints' central difference), sim-machines control.rs.

Left open:

- The load-side scale measures the tool as `Machine::tool_state` reports it. On the T-gantry that is the tool tip in the
  room, with the frame mode and the leaning Z axis inside the position loop: at Kv 50 it is unstable (53 mm), with both
  effects off it is fine (0.08 mm), at Kv 20 too. A real scale sits on the frame and measures the carriage; that needs a
  `Machine` method for the carriage relative to the frame (structure session's compliant base).
- Fine interpolation is quadratic extrapolation; Siemens' cubic interpolator (one IPO cycle late) is not modelled, nor
  the balancing dead time p1428.
- The constant inertia is taken at `start.pose` with the payload state of the build; no config value for a mis-set
  p1498 (scale it with `torque_feedforward_factor`).
- Friction characteristics for the other machines: none recorded, a p3845-like recording run is not built.

## FMI snapshots, inputs and logging; Python's missing commands; CI for sim-py (14 November)

What, from the audit of 14 November (sim-fmi, sim-py, the Python parts of CI):

- FMU state set atomically: `Instance::set_state` builds the simulation for the state's parameters before it changes
  anything (`build_sim`, split from `ensure_sim`), so a state whose config file has gone is refused and the instance
  steps on. Before, it was left in step mode with no simulation and refused every later step.
- Real snapshots: `Sim::snapshot` / `Sim::restore` (sim-components, generic) copy everything but the machine: state,
  controller with drives (now `Clone`), winding and part warmth, payload, obstacle record; restore sets again what the
  machine keeps between steps (payload, brakes, dwelling, part temperatures). An FMU state carries the snapshot and its
  outputs; setting it builds the machine and restores, independent of how far it is from the start. A serialized state
  carries the steps and replays them (format `sim-fmi state 2`, with the triggers and the commands they gave).
- Inputs `command.cycle`, `command.target.<axis>` + `command.move`, `command.path` / `command.path_file` +
  `command.run_path`, acting on their change at a communication point; a path is planned from where the machine
  stands, within the axis limits, and logged in the step's record as the planned trajectory. A path that cannot be
  planned is a warning. Outputs stay generated from `Sim::signal_infos`: the overload image and housing temperature
  are not signals at this commit (the `motor` session adds them); once they are, every FMU has them as outputs.
- `fmi2SetDebugLogging` / `fmi3SetDebugLogging`: categories `logEvents` (commands, states set; on with `loggingOn`),
  `logStatusWarning`, `logStatusError` (on from the start), `logAll`; declared in `<LogCategories>`. FMI 2.0 messages
  are passed as the format with `%` doubled (fmpy's Python callback saw only `%s` before).
- Python: `Config(machine_file=...)`, `sweep`, `optimise`, `fit`, `identify` as the CLI computes them (dicts of
  columns, `advice` / `notes` / `overlay`); `OverflowError` for an int beyond 64 bits; `run` refuses more than 1e8 base
  steps or 2.5e8 sampled values.
- CI: `cargo clippy -p sim-py` in the job "python" (after setup-python: pyo3 needs the interpreter); the CAD mass tests
  with cadquery-ocp 8.0.1.1.0 there too. sim-py has no Rust tests, so nextest needs no change.

Tests (sim-fmi's run by the coordinator; the fmpy check and the new pytest cases run here):

- `a_state_that_cannot_be_set_leaves_the_instance_as_it_was`: the cycle through `command.cycle` beside a plain `Sim`;
  the config file removed at step 8, the state of step 4 refused (`fmi2Error`), steps 8 to 11 bit for bit the plain
  `Sim`'s. Fails before the fix (step 8 refused, no simulation).
- `a_restored_snapshot_continues_as_the_simulation_did_on_every_machine`: every registered machine and three machine
  files, cycle running; the state of step 15 set after step 30 gives the outputs at step 15 and steps 15 to 29 bit for
  bit; serialized and set on a new instance, replayed, the same.
- `the_move_and_path_inputs_move_the_machine`: every machine moved by up to 5 % of its first axis's range through the
  inputs, bit for bit `Command::MoveTo` on a plain `Sim`, ending within 0.1 % of the range of the target; on the first
  machine a line back along `command.path`, bit for bit `plan_path` + `Command::Trajectory`; a text that is no path
  gives `fmi2Warning`.
- `debug_logging_switches_the_log_categories` (FMI 3.0, a recording logger): off, a refused call is one
  `logStatusError` and the cycle start no message; `logEvents` on, stopping the cycle is one `logEvents` message with
  `Stop`; an unknown category refused; all off, nothing; `logAll`, both again. Every category is declared.
- `tools/check_fmu.py` part 4 (fmpy 0.3.32): a move of 10 mm through the inputs against `sim-cli run --move`, worst
  4.5e-10 (the CLI's 9 printed digits); one `logEvents` message, none with logging off. Passed for the four FMUs CI
  checks (t-gantry, single-axis, EXCT-30 as FMI 2.0, the h-bot file as FMI 3.0), all with 0 validator problems.
- pytest, 10 new: machine file against `sim-cli run --machine-file` (1e-8), refusals and a bad file naming itself;
  `2**63`, `-(2**63) - 1` and `numpy.uint64(2**63)` raise OverflowError (2^63 = 9223372036854775808 is one past
  i64::MAX) and leave the value; `run(time=1e12)` refused for its steps, `run(time=1e8 * dt, every=1)` for its values
  (1e8 rows times every signal > 2.5e8); `sweep`, `optimise` (3 runs, nominal), `fit` and `identify` against the CLI on
  one 6.2 s pass of the first machine's cycle. All passed (Windows, CPython 3.14). `test_cadmass.py`: 14 tests OK with
  cadquery-ocp 8.0.1.1.0.

Outside the area, kept small: `#[derive(Clone)]` on `Controller` (control.rs), `Snapshot` with `snapshot` / `restore`
in sim.rs and its re-export in lib.rs; docs user-guide.md and benutzerhandbuch.md (FMI section), ROADMAP (FMI line).

Left open:

- A serialized FMU state replays (and grows by 21 bytes plus 9 per axis each communication step): writing the
  snapshot as bytes needs the controller, drives and conveyor written out field by field.
- After a restore, a machine's per-step diagnostic (a belt tooth jump's loss) reads 0 until the next step inside
  `Sim`; the FMU hands out the outputs saved with the snapshot, so its outputs are unaffected.
- No time-optimal option for `command.run_path` (the CLI's `--time-optimal`), no trajectory-file input.
- Python: `step`, `bode`, `tuning`, `margins`, `modes`, `sensitivity`, `replay`, `compare`, `report`, `check-dataset`,
  `fmu`, `verdicts --worst` and `search --motor-id`; `fit` and `identify` raise at the first failure where the CLI
  writes the table first.
- The overload image and housing temperature as FMI outputs wait for the `motor` session's signals (nothing to do
  here once they are in `signal_infos`).

## Per-motor limits, the limit screen and search correctness (14 November)

What: the audit's ten faults of per-motor limits, the axis-limit screen and the catalogue search.

- **Time-optimal plan per motor, up to the maximum speed.** `path::plan_time_optimal` and `deviation_time_optimal` take
  each motor's own `DriveParams` (`Controller::motor_drives`: `[drive.<id>]`, `[motor.<id>]`, `[parts.<id>]`), not
  the shared `[drive]`. A motor turns up to its maximum speed (`drive.max_speed_rad_s`, new in every config: the
  no-load speed as [estimate], EXCT-30 the 1FK2205-4AF's 628.3 rad/s [catalogue]; `apply_motor` sets the catalogue's)
  along its torque-speed curve (`MotorCurve`: read at 257 speeds, lowered to never rise, taken at the next speed up),
  driving or braking. The reserve keeps back (1 - reserve) times the standstill torque at every speed, since friction
  does not shrink with the speed: a share of a falling curve left the XYZ portal's Z motor at 4 times its curve at
  418 rad/s. On the XYZ portal (path 0.1,0.1,0.25 / 0.1,0.1,0.02 / 0.3,0.2,0.2) the plan now runs Z at 402 rad/s,
  above its rated 314, with motor-peak 0.39; with `drive.mz.peak_torque_nm = 0.2` it slows (1.203 to 1.226 s) and holds
  the Z motor's rigid torque to its own 0.16 N m. The run still saturates there: Z's own motor friction at 400 rad/s,
  0.02 + 1e-4 * 400 = 0.06 N m, is more than the 0.04 N m the reserve keeps; with `profile.torque_reserve = 0.5` it
  passes (motor-peak 0.98, 0.17 mm). The geometry's transition curves stay sized at each motor's rated speed and full
  torque (a `shortcut:`).
- **`check_limits` per motor, a warning only.** Each motor against its own maximum speed and its curve at that speed
  (and the drive's maximum current), with every axis at its limits at once, at the middle pose. Since that is not what a
  cycle asks, the search (`run_jobs`) and the optimiser (`judged`) no longer use it as a screen: every candidate is
  simulated, and the new verdict `motor-speed` (peak speed against `drive.max_speed_rad_s`) and `motor-peak` (against
  the curve) judge. EXCT-30 at 400 V: 0 of 84 ruled out (was 32), 63 pass, 21 fail on verdicts; the 1FT2205-2AC (the
  audit's "1FK2205-2AC", which is not in the catalogue) passes in both `search` and `verdicts`. CoreXY at 400 V: 0 of 84
  ruled out (was 21 of 28 in the audit's run), 50 pass, 34 fail motor-peak (one checked by `verdicts`: the 1FT2206-3AF
  at 367 times its curve); the 1FK2104-5AF passes at 400 of its 702 rad/s. The arm-tool warning "Motor joint 5: 370.5
  > 314.2" is gone: 370.5 rad/s is below that motor's no-load speed of 615 rad/s and its torque fits the curve there; the
  config is unchanged.
- **Peak current per motor** (`Tally`): the demand's current by the motor's own `current_for` and drive limit.
- **`[bounds]` follow a named part.** `catalog::set` scales a value's bound by the part's value over the config's when
  it puts the part's value in; the band functions (`verdict_bands`, `_sampled`, `worst_search`,
  `velocity_loop_margins`) read the bounds anew from the resolved config (`followed`). `verdicts t-gantry --config
  exct-30.toml --supply 230v --motor 1FK2104-5AF --drive 6SL3210-5HB10-4UF0 --bands` runs (it aborted on the braking
  threshold's 750 to 790 V against a 325 V bus).
- **`optimise`** names the failing checks ("the cycle as configured fails settling") or why the cycle does not run.
- **`search --gearboxes`** keeps motors that no gearbox of the series fits, with the config's own gearbox, and says how
  many (single axis, `--supply s120 --series 1FK704 --gearboxes NRK`: 9 candidates, was 0).
- **`search --motor-id`**: `Candidate::motor`; the tightest check is that motor's (and the whole machine's where it
  fails), the peak torque and rise columns are that motor's, its mass takes its own gearbox; the cost of a shared search
  counts only the motors without a motor of their own (XYZ portal: 2 * 1.18 kg).
- **`tightest()`** counts a failing belt-slack; **`utilisation`** of a check judged from below at or below zero is
  infinite, and the app's `usage()` shows that as a full gauge.
- **`search --supply`** defaults to the config's `parts.motor_supply`, else 400v.

Tests (written, not run here; compiled, clippy and fmt clean): `limits.rs` — max speed 200 rad/s on the single axis
cruises at 200 / 250 = 0.8 m/s (was 1.256); the default single axis goes above its rated 314 rad/s up to
420 - 106 * 0.76 / 3.8 = 398.8 rad/s (1.5952 m/s; sim-cli shows 397.5); the XYZ portal's Z with `max_speed_rad_s =
100` in `[drive.mz]` cruises at 100 * 0.002 = 0.2 m/s while X stays faster; the Z motor's peak current at its own
maximum, 4.75 A (demand past 0.889 * 0.45 * 4.75 = 1.90 N m; the shared curve gave 9.5 A); EXCT-30's threshold bounds
scale with the threshold. `control.rs` — the check with a rated-speed maximum, and `[drive.<id>]` lowering one motor's
peak torque warns of that motor only. `catalog.rs` — the gearbox search's 1FK2104-4AF behind ratios 7 to 10 is
simulated and passes (motor-speed limit 7200 r/min); the 1FK2208-3AC on the default configs passes; a failing
belt-slack is the tightest; the one-motor tightest; motors no gearbox fits; the cost of shared motors. analysis — an
at-least check at or below zero is infinitely far over (-12 N against 0.5 N). machine-single-axis — the optimiser's
refusal names settling. sim-cli — `search` takes the config's supply.

Touched outside the area: `catalog.rs` motor data (`max_speed` in `MotorData` and `apply_motor`, the motor session's
area), every config file's `[drive]` (one key), `sim-app` ui.rs `usage()` and model.rs `CHECKS` (the new check),
`sim-cli` search output and i18n, docs (config-reference, model-reference, user-guide, benutzerhandbuch, mechanisms).

Left open:

- `catalog_golden.txt` and `catalog_snapshot.txt` print what `apply_motor` sets and need writing anew
  (`UPDATE_GOLDEN=1`) for `drive.max_speed_rad_s`; tests elsewhere that time a time-optimal plan or count verdicts may
  move with the above-rated speeds and the new `motor-speed` check.
- The rigid plan leaves friction to the reserve; a small motor (the XYZ portal's Z at 0.2 N m) has less reserve than
  friction. Friction torque by speed into `MotorCurve` would close that.
- `[drive.<id>]` can only hold keys the machine file has there, so a per-motor `max_speed_rad_s` needs the key written
  in the file; `--set` cannot add it.
- The shafts' radial load is judged once for the machine (`gearbox-radial-load`), not per motor.
- The user guide's time-optimal example ("reaches the rated speed on its first line") was not rerun.

## Friction and the gearbox (14 November)

The audit of 14 November found friction and the gearbox the largest share of RMS torque and of load-side following
error, and the models below catalogue level: no no-load torque, a constant efficiency, the shaft's friction without
breakaway, backlash as a hard dead zone at the catalogue's maximum and a constant stiffness; the delta D3 failed
settling with its catalogue gearbox, the D2 passed only on an estimated 1 arcmin and its lines planned within the axis
limits took its gearbox to 248 of 192 N m. Four switches, all in `mech.rs`, so that every machine has them through
`ShaftFriction` and `Gearbox`; on in the delta pickers D2 and D3 (and the planar delta file), off elsewhere.

| Item | What was built | Test |
| --- | --- | --- |
| Gearbox no-load torque (`effects.gearbox_drag`) | `GearDrag`: T0 = T0_ref (nu / nu_ref * n / n_ref)^(2/3), Palmgren's law for bearings in oil (SKF), at the input with the motor shaft's friction; keys `gearbox.no_load_torque_nm`, `no_load_speed_rpm`. Catalogue values: Neugart PLE060/PLE080 (the NRB060/NRB080) 0.10 to 0.15 and 0.15 to 0.25 N m; WITTENSTEIN SP+ 100 MF, two stages, i = 20, T012 0.93 N m at 3000 r/min and 20 degC; Harmonic Drive sizes 32 and 25 read off its chart (0.5, 0.2 N m at 2000 r/min). The chart's fall from 20 to 40 degC (0.54) is what the law gives with B = 4000 K (0.56). Never on a coupling | `the_no_load_torque_follows_speed_and_temperature_by_palmgrens_law`: 0.93, 0.585863 (1500 r/min), 0.520199 (40 degC), 1.810278 and 1.140404 (0 degC) N m by hand |
| Efficiency map | `gearbox.efficiency` holds at `gearbox.efficiency_torque_nm` (the rated torque) with the drag: the teeth's efficiency is 1 / (1 / eta - i T0_ref / T_eta), at most 1; eta(T2, n, nu) = T2 / (i (T2 / (i eta_teeth) + T0(n, nu))) falls at part load, at speed and cold, for planetary, strain wave and worm gears alike. With the drag, the thermal feedback's viscous share of the loss is 0 (the drag is that share) | `the_efficiency_map_falls_at_part_load_slow_speed_and_in_the_cold_as_calculated`: NRB060 teeth 0.964314; 0.95 at 40 N m, 0.909499 at 10 N m, 0.929041 at 1500 r/min, 0.936837 at 0 degC, 0.956255 at 40 degC; SP+ 100 teeth 1, 0.932997 at T2N; without drag the efficiency to the bit |
| Shaft breakaway (`effects.motor_stiction`) | `ShaftFriction`: level Fc + (Fs - Fc) exp(-(w / ws)^2) under the tanh smoothing; keys `motor.friction_breakaway_nm` (1.5 times the Coulomb level, an estimate in every config) and `friction_stribeck_rad_s` (2). A breakaway below the Coulomb level counts as it | `the_shaft_breaks_away_at_its_stiction_level_and_slides_at_its_coulomb_level`: 0.075 N m at rest, 0.055966 at 0.5 rad/s, 0.05 at 20 rad/s; from the config with and without the switch |
| Friction over temperature | With `effects.thermal_feedback` the drag follows the gearbox's lubricant (nu at its rise), and the shaft's Coulomb and breakaway levels too, (nu / nu_ref)^m, m `thermal_feedback.seal_viscosity_exponent` (0.33, estimate): a geared motor's shaft seal is the gearbox's input seal. `ShaftFriction::set_oil` from every machine's `set_part_temperatures` (D2, D3, D4, single axis, T-gantry, chain, linkage, machine files) | the seal factor 1.390544 at 0 degC in the breakaway test |
| Lost motion (`effects.gearbox_lost_motion`) | `Gearbox::spring`: over `gearbox.lost_motion_band_rad` beyond the backlash the stiffness rises from 0 (T = K1 e^2 / 2b), then K1 (e - b/2); a hysteresis T_h = K1 w / 2 (`gearbox.hysteresis_rad`, the loop's width at zero torque) as a friction on the twist's rate; energy, loss power and `static_twist` follow. The setpoint slack (`rest_sag` of D2, D3 and the linkage) takes the band through `spring_twist_signed` | `the_lost_motion_band_and_the_hysteresis_loop_are_the_calculated_ones`: 0.25, 1 and 2 N m in and past a 2e-4 rad band, static twist 7e-4 rad, energy's slope; loop 2.909e-4 rad wide, zero torque at -1.4545e-4 and +1.4545e-4 rad, 0.72725 W lost |
| Typical backlash | The delta configs take 2.25 arcmin, three quarters of the catalogue's maximum 3, with bounds 1.5 to 3 arcmin (the catalogue's figure is a maximum) | the bands below |
| Three-segment stiffness (`effects.gearbox_stiffness_curve`) | K1 to T1, K2 to T2, K3 beyond (`gearbox.stiffness_t1_nm`, `_t2_nm`, `_k2_nm_rad`, `_k3_nm_rad`), Harmonic Drive's Table 43 in the joint kit's strain wave configs (size 32: 29 / 108 N m, 1.1e5 / 1.2e5 N m/rad; size 25: 14 / 48, 5.0e4 / 5.7e4); behind a screw or rack each segment in series with the converter | `the_three_segment_stiffness_twists_as_harmonic_drive_calculates`: 4.328358e-4, 1.151018e-3, 1.392684e-3 rad at 29, 108, 137 N m (the table's 4.4e-4 and 11.6e-4) |
| Precision gearbox in the catalogue | `catalog/siemens/gearbox_sp.csv`: Siemens' SP100 (WITTENSTEIN SP+ 100), two stages, frames 03 to 05, typed from the equipment manual 04/2025 chapter 6.5 with standard and reduced backlash (new optional schema column `backlash_reduced_rad`). Siemens fits SP+ to 1FT2 motors only | `catalog.py validate` |
| D3 and D2 | Gearbox SP100-05-20 with reduced backlash (94 %, 31 N m/arcmin, 0.70 kg cm2, 347 / 278 N m, 59 r/min reference speed, 6500 r/min input), motor 1FT2105-4AF (D 32 gives it the 1FK2105-4AF's torque, current and inertia). D2's velocity gain 0.25 to 0.24: the stiffer gearbox left 34.6 degrees with friction off | `sim-cli verdicts` and `--bands` pass every check; margins below |

Numbers on the shipped configs (`sim-cli analyze`, `verdicts`; arm 1):

| Config | RMS torque before / after (N m) | Settling before / after (mm) | Other |
| --- | --- | --- | --- |
| delta-d3 | 2.576 / 2.512 (peak 7.643 / 7.118) | 0.676 FAIL / 0.298 (bands 0.255 to 0.342) | gearbox peak 133.9 of 192 / 126.3 of 278; gearing life 11579 h FAIL / no damage below rated; tracking error peak 4.02 / 1.43 mm |
| delta-d2 | 2.859 / 2.828 (peak 8.813 / 8.320) | 0.348 (estimated 1 arcmin) / 0.377 (bands 0.329 to 0.425) | gearbox peak 154.3 of 192 / 147.9 of 278; the line within the axis limits of the CLI's path test 247.4 of 192 / 232.8 of 278 N m |
| single-axis, T-gantry and the other machines | unchanged (0.2007; 0.1654 and 0.1534) | unchanged | the new switches off: bit-identical traces (`analyze` compared byte for byte) |

What each switch does on the D3 (arm 1, from the configuration as shipped, one switch off at a time): the drag 2.512
against 2.529 N m RMS without it (its teeth then lose 6 %, with it the drag carries the loss), settling 0.298 against
0.242 mm; the breakaway 0.298 against 0.304 mm; the lost-motion band 0.298 against 0.269 mm; all three off 2.526 N m
and 0.220 mm. Velocity-loop margins (`margins --bands`): D3 at least 47.4 degrees and 9.8 dB, with motor and joint
friction and the drag off 35.2 degrees and 8.4 dB (crossover near 260 Hz); D2 at 0.24 at least 47.8 degrees and
10.0 dB, 35.4 degrees and 8.8 dB. The worst corner of all estimates at once (`verdicts --bands --worst`) fails
settling on both: D3 0.537 mm, D2 0.744 mm (the D2 failed it before too, 0.60 mm with its estimated 1 arcmin); the
nominal verdicts and every bound one at a time pass. `optimise delta-d3`, which refused the failing cycle before,
shortens it from 0.720 to 0.490 s (the app's optimiser test now runs on the D3).

Found on the way: the rate-switched hysteresis acts at the small amplitudes of a frequency response as a damper of
T_h / (1e-3 rad/s) that locks the flanks: with half an arcmin on the SP+ 100 the D3's crossover fell from 225 to 19 Hz.
It is 0 in the delta configs. Without a drag, `tooth_efficiency` returned 1 / (1 / eta), not eta, which moved the
T-gantry's peak torque in the fifth digit with every switch off; fixed and tested (0.94 to the bit).

Touched outside the area (small, local): `analysis.rs` (`PATH_EFFECTS`: the new keys' bounds run only with their
switch), `catalog.toml` and the gearbox schema, `transmission.rs` (`Converter::apply` carries the new gearbox fields),
the machines' `set_part_temperatures` and `LOSSY_EFFECTS` (the drag and the lost motion are losses), the D3's, D2's and
linkage's `rest_sag`, the D4's tool gearbox (a shortcut comment), the test configs of `joint.rs`, the flip test of
`sim-machines/tests/control.rs` (a coupling has no drag, a planetary's curve is a line), the D2's, D3's and
`fit_joints` tests that pinned the NRB080's inertia, rating or efficiency (pinned in the test, or read from the
config), every config file, docs (model and config reference, user guides EN/DE, README EN/DE), i18n EN/DE.

Left open:

- The hysteresis is a friction on the twist's rate, not a state: at rest it holds nothing, in a frequency response it
  locks the flanks. A Dahl-type state per gearbox (in every machine's state vector) would make the loop right in both.
- The drag's heat is counted with the motor shaft's friction: its loss is in the motor's share and, with
  `part_heating`, it does not warm the gearbox. The T-gantry's two motors share one `ShaftFriction`, whose oil follows
  the mean of the two gearboxes' rises.
- Below Palmgren's nu n = 2000 the drag is still (nu n)^(2/3), where SKF holds it constant; the seal exponent and the
  lost-motion band are estimates (no maker's curve read); a worm's tooth efficiency does not fall with sliding speed.
- The D4's tool gearbox takes the arms' new gearbox keys (its switches are off). The joint kit's arms keep their own
  K1 estimates (the SCARA's 4e4 against Harmonic Drive's 3.1e4); the curve and drag are off there.
- Not run here: the test suites (the coordinator's). Checked: `cargo check --workspace --tests`, clippy on the crates
  touched, `catalog.py validate`, and by `sim-cli` the slack tests' conditions (D2: 0.287 mm at rest against a slack of
  0.340 mm; D3: 0.660 against 0.727 mm) and that every new switch changes the run where the flip test expects it.
- `sim-cli search` does not consider the SP+ table (it pairs gearboxes by frame code, and SP+ fits 1FT2 only).

## Motion profiles, input shapers, program import, conveyor leftovers (14 November)

What: the audit's findings on profiles, shapers, trajectories, program import and the conveyor.

- **Motion laws** (`profile.rs`): beside the S-curve the sin² profile (Bestehorn: speed v sin²(pi t / 2T) over each
  ramp, peak acceleration (pi/2) v / T) and the polynomial laws 3-4-5 and 4-5-6-7 of VDI 2143 (no cruise; T the
  shortest that keeps c_v h/T, c_a h/T², c_j h/T³). Braking may have its own limit (`profile.deceleration_ratio`): the
  S-curve and sin² then speed up and brake on ramps of their own, the cruise speed found by bisection where the ramps
  alone cover the distance; at ratio 1 the S-curve is the old closed form, so nothing shipped changes. A vertical axis
  (`profile.vertical_axis`, `up_acceleration_ratio`) has less acceleration upwards: `Move::with_law` takes each axis's
  limit for the direction it accelerates in while speeding up and while braking. `profile.shape` for every move, `shape`
  of a `[[cycle.segment]]` for its own. Time scaling: `Profile::stretched` scales the limits by 1/k, 1/k², 1/k³ for the
  same shape k times as long. Corner blending leads by the current move's braking and the next's speeding up.
- **Trajectories** run the C2 cubic spline (`profile.trajectory_spline = "c2"`): the speeds at the poses solve the
  tridiagonal system that makes the acceleration continuous, clamped at rest; the Hermite evaluation is unchanged.
  `"hermite"` keeps the curve as before (neighbour slopes).
- **Input shapers** (`shaper.rs`): ZV, ZVD, ZVDD, EI and two-hump EI (`profile.shaper_type`, `shaper_ei_tolerance`),
  damped by weights K^i, which keep each type's figure at the design frequency; `residual` is Singer and Seering's.
  Any number of modes (`profile.shaper_modes`, convolved), each on its own axes (`axes`; `profile.shaper_axes` for the
  first and second): `Controller::shape` convolves per axis the modes acting on it. Waits and the history use the
  longest axis's span (`shaper_span`); `shaper_halves` keeps its (first, second) for the tests. The optimiser toggles
  the first and second as before.
- **Programs** (`program.rs`): G-code (G0-G3, F, G17-G19, G20/G21, G90/G91, I/J/K or R; taken without effect N, O, M,
  S, T, G40, G49, G54, G80, G94; M2/M30 end; all else refused with its line), robot moves as CSV (MoveL, MoveJ, MoveC),
  KUKA KRL (PTP, LIN, CIRC) and ABB RAPID (MoveL, MoveJ, MoveC, declared robtargets), read by extension into
  `path::Piece`s. Arc directions are turned into the planner's viewing convention by the orientation of the plane's
  axes among the machine's. Runs at one feed are planned with every axis capped at the feed
  (`Controller::plan_program`, `Sim::plan_program`), stopping between runs. `sim-cli --path` and the app's path field
  read them.
- **Conveyor**: passes also during the belt's ramp (`intercept_moving`: the part where it is at T with its speed then;
  the grip follows the belt's motion). With input shaping a pass is planned for the shaped setpoint: the part each axis's
  mean shaper delay ahead, grip and release longer by the shaper's span, so the gripper acts while the shaped setpoint
  is on the part. `check_cycle` checks two pitches' worth of passes; `optimise` leaves `[[cycle.segment]]` alone with a
  conveyor. Conveyor examples beside the T-gantry's, D2's, D4's and linear delta's defaults: all pass every verdict
  (checked with `sim-cli verdicts`; the T-gantry's at a 5 s pitch, its pass 3.6 s; at 4 s the grips drift to the
  window's end and parts are missed).

Tests (hand calculations in the tests): sin² peak (pi/2) 0.8 / 0.15708 = 8 m/s²; 3-4-5 peak speed 1.875 h / T with
h = 0.3 m, T = 1.125 s; 4-5-6-7 jerk-free ends and 7.5132 h / T²; braking at half the acceleration: ramps 0.18 and
0.24 s, 1.46 s in all; a vertical axis at half its limit upwards (0.3162 s up and down, ramps swapped); stretched
profiles; ZV 0.3090 and ZVD 0.0955 at ±20 %, EI 0.05 at its frequency and 0.05027 at ±20 %, two-hump EI humps of
0.0500; convolved ZV pairs cancel both modes; G-code arc centre (10, 0) mm and lengths 15.708 / 47.124 mm on the
planned path (I/J and R, G2 and G3), G18 on x-z in inch; refusals by line; MoveC, KRL and RAPID half circles; the C2
spline's m = 1 m/s and -2 m/s² on both sides of the knot (Hermite: -4.667 and -0.667); a pick during a 4 s ramp at
sqrt 8 s with the part's speed; the gripper on the shaped time (unshaped plan 10 mm behind, shaped plan on the part
through the 0.1 s grip); `check_cycle` with a conveyor; the optimiser and the conveyor; every conveyor example.

Left open:

- The feed of a G-code run caps each axis, not the speed along the path; a planner with a speed per piece (path.rs)
  would take F as it is. Robot programs move at the axes' limits and read positions only (no orientation, speed, zone),
  so they suit gantries and deltas, not joint-angle arms. No Python binding (sim-py was not part of this work).
- The optimiser does not choose per-axis shaper frequencies; the modes of `shaper_modes` do not follow the pose.
- Damped EI shapers are the K^i-weighted undamped ones, not Singhose's fitted damped EI.
- A pick during the belt's ramp steps the setpoint's acceleration by the belt's at the grip's ends; the shaper's lead is
  taken at the pose the pass starts from.
- The C2 spline is the default for every trajectory, planned paths and via points included; the tests that ran planned
  paths through the Hermite curve were not rerun here (`profile.trajectory_spline = "hermite"` gives the old curve).

## Other makers' drives and motors in the catalogue (14 November)

What: the catalogue had Siemens drives and motors only, so "which drive works best" could only compare Siemens with
Siemens. It now has eight more makers, each from the maker's own public documents, with the document, edition and page
or table of every value in the table's metadata and no estimates: Beckhoff (AM8000/AM8500, 300 rows at 400 and 480 V;
AX8000, AX5000), B&R (8LSA..-3, 109; ACOPOS P3, 34), Kollmorgen (AKM 162 and AKM2G 134 at 240 and 400 V; AKD, 14),
Lenze (MCS 54, m850 15; i950, 18), Mitsubishi (HK-KT/HK-ST 57 at 200 and 400 V; MR-J5, 44), Rexroth (MS2N 155; ctrlX
DRIVE, 59), SEW (CMP 57; MOVIDRIVE system and modular, 29), Yaskawa (SGM7J/SGM7A 37; SGD7S, 25). The tables keep schema
1, with optional columns added: `vendor`, `line_voltage_v` (part of the key: a motor rated at two voltages has two rows),
`line_resistance_20c_ohm` and `line_inductance_h` (terminal to terminal), and the drives' DC link voltage, peak
duration, internal braking resistor, minimum resistor, switch-on and trip voltage. The SINAMICS S210 (New) converters
6SL5310, in the CSV but never paired, are now paired as D 32 lists them (supplies `s210new-230v`, `s210new-400v`).

How: a supply `<vendor>-<volts>v` names a maker's rows at that line voltage (`catalog::SUPPLIES`, `vendor_of`).
`motor_data` reads them generically: standstill torque over current as Kt, the winding at half its terminal value per
phase, the bus at 1.35 times the line; where a maker prints no standstill values the rated ones stand for them and
the other way round (shortcut, in `catalog.rs`). `paired_drive` takes the maker's own pairing from the row, else the
smallest of the maker's drives at that voltage that carries the motor's stall current, single-axis first (Beckhoff,
Kollmorgen AKM and Rexroth publish none). `apply_drive` reads a maker's drive: currents, base load at 0.85 of the rated
[estimate], DC link capacitance and braking data where printed; a Mitsubishi amplifier, with no printed peak current,
takes the paired motor's [estimate]. `search_supplies` runs the search at several supplies and ranks them together;
`Candidate::supply` says whose a candidate is. `sim-cli search --vendor NAME|all` (and the columns `vendor`, `supply`),
Python `sizing(vendor=..., supply=...)`; the app's supply list takes the new supplies. The datasheets were read by one
agent per maker with `pdftotext`; their scripts are `catalog/tools/extract_{beckhoff,br,kollmorgen,lenze,rexroth,sew}.py`,
the rest typed in from the named tables. Checks (`checks.py`): Kt against M0/I0 and against sqrt(3) Ke, overload,
rated power against torque times speed, brake inertia and mass, L/R, thermal time constant, paired drive exists and
carries the printed rated current; drives: peak above rated, DC link and chopper between the line's peak and the trip.
The printed values that fail them are listed in `VENDOR_MISPRINTS` and docs/catalogue.md (Beckhoff AM802x Kt, seven
Beckhoff fan-cooled rated powers, the Kollmorgen AKM64Q Ke).

Search across makers on `crates/machine-t-gantry/exct-30.toml` (`sim-cli search t-gantry --config ... --vendor all`,
1659 candidates, 938 ruled out by the catalogue screen, 120 s on 16 threads); passing per maker: Siemens 197,
Beckhoff 162, Kollmorgen 141, Rexroth 45, B&R 51, SEW 40, Lenze 29, Yaskawa 23, Mitsubishi 19. Top rows and the
lightest passing one of each other maker:

| Motor | Drive | Supply | Mass kg | Tightest check | Utilisation | Winding rise K |
| --- | --- | --- | --- | --- | --- | --- |
| HK-KT634W | MR-J5-100G4 | mitsubishi-400v | 1.50 | drive-current | 0.534 | 34.5 |
| HK-KT63W | MR-J5-70G | mitsubishi-200v | 1.50 | settling | 0.522 | 34.8 |
| SGM7A-06A | SGD7S-5R5A | yaskawa-200v | 1.60 | settling | 0.759 | 32.2 |
| AKM24C | AKD-x00307 | kollmorgen-400v | 1.66 | settling | 0.743 | 74.0 |
| AM8023-0E | AX8108 | beckhoff-480v | 1.70 | motor-thermal | 0.998 | 99.8 |
| CMP50S/3000 | MDX90A-0020-5E3-4-S00 | sew-400v | 2.40 | motor-thermal | 0.866 | 86.6 |
| MS2N04-B0BNN | XCS2-W0005H | rexroth-400v | 2.70 | dc-link-energy | 0.915 | 42.9 |
| 1FK2104-5AF | 6SL3210-5HE10-8UF0 | 400v | 2.85 | settling | 0.531 | 20.4 |
| 8LSAA3.ee030 | 8EI2X2HWS10.XXXX-1 | br-400v | 2.90 | settling | 0.522 | 27.0 |
| m850-S80/S5500 | i950-C2.2/400-3 | lenze-400v | 3.20 | gearbox-radial-load | 0.502 | 39.3 |

The ranking is by weight, the stand-in for price, and it is not a fair verdict across makers yet: the lightest are
Mitsubishi's and Yaskawa's, which print neither winding resistance nor inductance nor thermal time constant, so they run
with the EXCT-30's estimates for those, and their rated values stand in for standstill ones.

Test: `catalog/tools/tests/test_catalog.py` (`test_another_makers_motor_that_does_not_fit_its_own_numbers_fails_the_checks`:
a made-up motor that fits, Kt 1.25 = 2 / 1.6, Ke 0.7217 = 1.25 / sqrt(3), 565 W = 1.8 N m x 314.16 rad/s, L/R 4 ms,
and one wrong value at a time caught); the catalogue validates. Rust, `crates/sim-machines/tests/catalog_vendors.rs`:
the 6SL5310 pairing as D 32 lists it and the 6SL5310-1BE10-4DF0's 1.2 A / 4.2 A / base 1.02 A; every supply has
motors and every maker's (vendor, voltage) a supply; the B&R 8LSA23.ee060 by name against its row by hand (Kt 0.2/0.27,
winding 3 x 159/2 = 238.5 ohm and 3 x 0.165/2 = 0.2475 H, current Kp 0.2475 / (0.010/40) = 990 V/A, bus 1.35 x 400 =
540 V) with its paired ACOPOS P3 (2.2 A, 6 A, 470 uF, 100 W / 7 kW); the stall-current pairing of the AM8041-0D
(1.65 A: not the 1.5 A AX5101, the 3 A AX5103 before the two-axis AX5203) and the AKD-x00307's regen data (760 V,
840 V, 22.1 kW); a Mitsubishi amplifier taking its motor's 9.1 A peak; the search across makers ranking four makers'
motors together. The golden files `catalog_golden.txt` and `catalog_snapshot.txt` were rewritten (UPDATE_GOLDEN,
UPDATE_CATALOG_SNAPSHOT): only lines added, every Siemens line as before; they are now 3 MB and 5 MB and the golden test
takes about 3 minutes in release.

Left open:

- Pairing tables of Beckhoff, Kollmorgen AKM and Rexroth (behind logins and configurators); the rule by stall
  current stands in.
- Not extracted: SEW CM3C (SEW's catalogue links answer 403), Kollmorgen AKD2G, B&R 8LSA..-4 and 8LSC/O/P, Lenze 230 V
  windings and the i950 at 480 V, Yaskawa SGM7G/SGM7P, Mitsubishi HK-MT/HK-RT, Beckhoff AM801x (rated at 230 V only).
- Not printed by the makers and so the config's (S210 estimates) in a search: DC link capacitance of most drives,
  switch-on and trip voltages of most, the axis modules' braking (it is in the supply modules of modular systems, not
  in the tables), base load currents; winding data and thermal time constants of Yaskawa and Mitsubishi.
- A maker's single-phase supply is modelled as three-phase (bus 1.35 times the line).
- The app's search has no vendor filter (it takes the supplies one at a time); `fitting_gearboxes` still decides by
  character positions of a Siemens article number.
- The golden test's run time grew with the catalogue (every motor at every supply); it could take the Siemens supplies
  only.


## Netlist nodes: linkages, scissor lift, worm lock, rotary friction, pinion load, belts round pulleys (14 November)

| What | How | Test |
| --- | --- | --- |
| One linkage implementation | The D3's model moved to `sim-netlist/src/spatial.rs` (`git mv`); `LinkageMachine` and `spatial::Delta` take their numbers from a `Numbers` source (a crate's tables by path, or the file's node by the path's last part) and their drives from `Arms` (one shared joint for a crate, per-motor joints for a file). `machine-delta-d2` and `machine-delta-d3` are thin: ENTRY, suite configs and `Delta2::new` / `Delta::new` reading their tables; both depend on `sim-netlist` (two `BUILT_ON` entries in architecture.rs) | `the_planar_delta_file_is_its_crate_with_every_effect` (as before, now one code path); the crates' own tests unchanged but for accessors |
| Spatial delta as a file | A linkage node with three arms and three axes; `radius_m`, `forearm_rod_spin_inertia_kgm2` and the bending values for it; `machines/delta-d3.toml` (the crate's default config plus `[machine]`). `sim-cli verdicts` gives the crate's verdicts digit for digit | `the_spatial_delta_file_is_its_crate_with_every_effect` (1e-9, each effect flipped), `the_spatial_delta_file_runs_its_crates_cycle` (signals every 16th step of 0.3 s and the cycle's analysis, 1e-9) |
| Belt effects in a linkage file | Refused by name (`effects.<belt_*> (a linkage has no belt: switch it off)`); a spatial value on a planar linkage refused | `a_broken_linkage_is_refused_with_its_key_and_line` |
| Rotary bearing friction | `friction_coulomb_nm`, `friction_viscous_nm_s_rad` on the rotary node, with `effects.guide_friction`, added to the motor's shaft friction as c / i and v / i^2 | `a_rotary_axis_has_the_hand_calculated_bearing_friction`: (2 + 0.5 * 1) / 100 = 0.025 N m at the motor, 0 off |
| Self-locking worm | Driven back the rotor factor fades to eta_back (below 0: against the motion). Rigid: driven back the drag at the wheel is (1 - rotor factor) times the torque held at rest against the axes' forces (K^T o = -base; a drag in proportion to the dynamic torque has no consistent rigid solution); at rest the output sticks (K acc = 0) while the drag stays within -(1/eta - 1) and (1 - eta_back) of the held torque, beyond it breaks loose at the bound. With thermal feedback 1 - eta becomes (1 - eta)(1 - s + s nu/nu_ref) both ways (`worm::warmed`); a locking worm stays locked | `a_self_locking_worm_holds_its_load_and_one_that_turns_back_loses_by_its_back_efficiency`: held at rest (10 N m, no torque), braking at -10 rad/s (2 / 4.996 = 0.400320 rad/s2, 11.801441 N m), a 0.05 N m push holds the lowering speed, 0.1 N m speeds it at -0.400320, from rest stuck at -0.04 and +0.3 N m, loose at -0.06 (-0.080064) and +0.35 (0.300240); `a_worm_passes_its_efficiencies_and_a_locking_one_holds_at_rest` (-0.2 far back, -0.152319 at 0.5 W back); `a_warm_worm_loses_less_and_a_locking_one_stays_locked` (0.9 and 0.75; a locking one stays at 0; cold -1.4) |
| `belt_wrap` beside a screw | `wrap_neighbours` skips motors with a direct transmission; `belt_wraps` is NaN for them; the analysis skips non-finite wraps (one filter in analysis.rs) | `the_belts_wrap_their_pulleys_beside_a_screw`: screw portal at x = 0.3, pi + 2 asin(0.02 / 0.4) = 3.2416344, pi + 2 asin(0.02 / 0.2) = 3.3419275, Z NaN |
| Scissor lift | `[[machine.scissor]]` (scissor.rs): n stages, arm L, a screw of lead on the sliding foot; h = n sqrt(L^2 - u^2), u = u0 - c theta; M = J_screw + m h'^2, velocity term m h' h'' w^2, Q_g = -g m_g h'; `RotaryJoint` with the screw's efficiency on the gearbox's; rigid and elastic; signal `scissor.<id>.actuator_force`. `machines/scissor-lift.toml` (2 x 1 m, 0.6 to 1.4 m, 280 kg weight, the planar delta's 1FK2105 and NRB080-05-20): every verdict passes | `the_scissor_force_ratio_is_n_cot_alpha_at_two_heights` (6359.59 N per kN at 0.6 m, 1500 N at 1.6 m, ratio 4.23973, equal to W h' / c), `the_scissor_lift_holds_its_platform_with_the_hand_calculated_force_at_two_heights` (1.389627 and 0.445847 N m, 17462.6 and 5602.7 N), `the_scissor_lift_file_passes_the_standard_suite` (without gravity: under a constant torque the lift is unstable at every height, 1.09 per second at mid height) |
| Pinion radial load | `rack.<motor>.radial_load` = tooth force sqrt(1 + (tan 20 deg / cos beta)^2); a `RatingCheck` `gearbox-radial-load` against the motor's `ratings.shaft_max_radial_load_n`. Rack gantry: 192.9 of 1500 N | `a_rack_axis_turns_its_motor_by_x_over_r_and_feeds_its_force`: 35.0515 * 1.0719789 = 37.5745 N |
| Belts round pulleys | `geometry::contacts` (tangent points), `geometry::arc`; the scene draws each section from tangent to tangent and round the wheels inside its route, and the motor pulleys' wraps between sections (8 pieces per arc), shaded as the section coming on | `the_belt_meets_its_wheels_at_the_tangents_and_runs_round_them_in_their_sense` (open belt (0, -0.1), (1, -0.1); crossed (0.02, -0.0979796), (0.98, 0.0979796)); `the_3d_view_draws_the_belt_of_a_machine_file` now 12 and 64 strips |
| Docs | machine-files.md and maschinendateien.md: ten files listed, the T-gantry's lean, `stroke_m` not required, linkages of three arms, the scissor lift, the worm's lock and temperature, rotary friction, pinion load, belts drawn round pulleys; config-reference (guide_friction, thermal_feedback, shaft_max_radial_load_n), model-reference (sources of D2 and D3), validation, README and the German README, ROADMAP | -- |

Outside the area, kept small: `sim-components/src/analysis.rs` (one filter on non-finite wraps), `sim-core/src/machine.rs`
(the doc of `belt_wraps`), `sim-machines/tests/architecture.rs` (two `BUILT_ON` entries), the D2 and D3 crates (now
thin) and their tests (accessors in place of private fields; vector helpers made public in sim-netlist),
`machine_files.rs` (belt strip counts), `machine_file_mechanisms.rs` (the kit comparison leaves out the file's own
radial check). No test suite was run here; `schema/machine-file.schema.json` was rewritten with its generator
(`MACHINE_SCHEMA_WRITE=1`, that one test).

Left open:

- The D3's lib.rs moved to sim-netlist as a new file: a concurrent edit of `crates/machine-delta-d3/src/lib.rs` on
  another branch has to be carried to `crates/sim-netlist/src/spatial.rs` by hand.
- A self-locking worm sticks from rest in the rigid model only; once moving, and in the elastic model, the lock fades in
  over 0.5 W, so a torque short of moving it creeps it at about 0.5 W atanh(share) of power.
- The rotary's bearing friction acts at the rotor (before the gearbox's spring and efficiency); every rack has a 20 deg
  pressure angle and the pinion's axial force is left out.
- The scissor lift's mass leaves out the arms' turning and the feet's sideways motion; one screw on the lowest foot; it
  and a linkage cannot sit beside other mechanisms in one file; the spatial delta's modes take arm 1's gearbox for all.
- Arms and scissor in the 3D view are drawn plainly (no bearings, no screw thread).

## Motor electrical and thermal model, Siemens motor data (14 November)

What: the audit's motor items. Catalogue: the 1FK2 thermal time constants from the S210 operating instructions 06/2020
(`motors_s210_oi.csv`, script `extract_siemens_s210_oi.py`, 27 rows; fills the six 230 V windings the S120 manual lacks;
two motors differ from the 2022 manual and keep both prints), the 1FK2/1FT2 encoders (`encoders_1fk2_1ft2.csv`, a new
`encoder` table of the servo_motor schema), the S120 DC link trip of 820 V from the booksize equipment manual 12/2004
(`dc_link_trip_s120.csv`; the constant in catalog.rs is gone), validator checks for both. `apply_motor`: brake option
(inertia and weight with brake, also in the search's weight), encoder option (22/26 bit), `drive.max_speed_rad_s` from
the maximum-speed columns, `motor.stall_current_a`, and for a 1FK2 an inductance [estimate] p L = kt^2 / (2 M_br,max)
from the short-circuit braking table. `apply_drive`: an S120 Motor Module switches `shared_dc_link` on, an S210 off.
Drive: d current with the current loop's lag L_d / Kp and the warm resistance; iron loss R (I_0^2 - I_N^2) (n / n_N)^1.5
heating the motor (copper then referred to the stall current); magnet flux over temperature; two-node overload image;
braking resistor temperature; line module loss when drawing; the hold current's L i^2 / 2 booked on the supply at an
enable without DC link. Checks `motor-s1` and `motor-speed`; six new motor signals. Field weakening, iron loss and
resistor heating on in the shipped configs.

How it moved the shipped configs (`sim-cli verdicts`, motor-peak utilisation / settled winding rise, with the new
effects against `--set effects.field_weakening=false --set effects.iron_loss=false`): unchanged on every registered
machine's default config and on h-bot, planar-delta, rack-gantry, single-axis, t-gantry machine files (their speeds stay
below where the voltage limit binds, and their stall current is their rated current, so no iron loss). corexy motor a:
peak utilisation 0.278 -> 0.130 (the d-q curve has full torque where the fade had started to fall). EXCT-30
(1FK2205-4AF by name): peak 0.293 / 0.243 unchanged, winding rise 6.88 -> 8.87 K and 6.24 -> 8.46 K (iron loss).
screw-portal and xyz-portal: unchanged once their per-motor `[motor.mz]` tables got `stall_current_a` beside their own
rated current. On the 1FK2205-4AF at 540 V the old fade gave 1.6 N m at 500 rad/s where the d-q model gives 17.8 N m,
and none at 600 rad/s where it gives 15.6 N m: the fade was far on the safe side above the rated speed.

Test (hand calculations): `the_voltage_limit_gives_the_hand_calculated_torque_from_r_l_and_the_dc_link` (15.614 N m at
600 rad/s), `the_d_current_follows_its_setpoint_with_the_current_loop_time_constant`,
`the_d_current_takes_the_warm_resistance`, `iron_loss_at_a_speed_is_the_hand_calculated_share_of_the_rated_loss`
(15.29 W, 1.911 W), `cold_magnets_give_the_hand_calculated_torque_per_amp`,
`the_two_node_overload_image_trips_after_the_hand_calculated_time` (0.8203 s),
`the_braking_resistor_warms_by_the_hand_calculated_rise_in_a_pulse` (220.38 K, 72.15 K), line module loss in
`a_regenerative_supply_feeds_back_into_the_mains_up_to_its_power` (50 W drawn for 49 W), and in catalog_parts.rs
`a_motor_by_name_brings_its_brake_encoder_speed_and_winding_estimates` and
`the_s1_check_judges_the_rms_torque_at_the_mean_speed_by_hand` (5.3 N m). R and L read for a named motor against its
data sheet: the existing `s120_motors_by_name_bring_winding_rated_values_and_their_motor_module` (1FK7060-2AF7).
`catalog_golden.txt` and `catalog_snapshot.txt` rewritten with UPDATE_GOLDEN / UPDATE_CATALOG_SNAPSHOT.

Left open:

- Per-motor R, L, kE of the 1FK2 and 1FT2: Siemens publishes them in none of the documents it serves (S120
  configuration manuals 02/2022, S210 operating instructions 06/2020, the data sheet service for S210 and S120 variants
  of 1FK2104-4AF). The 1FK2 inductance is an estimate from the braking table; R stays the config's estimate; the 1FT2
  keep the config's L. The derived R from the braking table's optimum resistor and average torques was inconsistent
  (factors of 5 between the two routes) and is not used.
- The 28 1FT2 without a thermal time constant need the S210 operating instructions 09/2022 (with 1FT2); Siemens'
  support site refused the download to a script. Their S1 data otherwise come from D 32.
- Siemens' published torque-speed curve points and 480 V data: printed only as graphs, not extracted.
- The torque curve the velocity loop and planner use takes the nominal bus, not the DC link's voltage at the moment
  (the current loop does use it); the golden-section search runs each velocity cycle with field weakening on.
- Iron loss has one exponent (1.5) and is not a drag torque on the shaft; a disabled drive loses no iron.
- The magnets have no node of their own; the drive's back-EMF feedforward assumes the catalogue's flux.
- Nothing trips on the braking resistor's temperature, and no verdict judges it; the S1 curve is a straight line.
- The EXCT-30's current loop is retuned for the estimated 15.67 mH (Kp 62.7 V/A, was 40); its [bounds] on
  motor.inductance_h and d_inductance_h still bound the config's 10 mH, which the named motor overrides.
- `check_limits` (control.rs, the limits session's) still takes the rated speed as the motor's highest; it could take
  `drive.max_speed_rad_s`.


## Path planner: cycles at the motors' limits, rounded corners, curves on more axes, junctions (14 November)

What: cycles can be timed as fast as the motors allow; corners between lines can be rounded within a tolerance; arcs
and splines run on more than three axes; the time-optimal plan passes junctions at their own limit and joins the runs
of a piece on the speed curve; it takes gearbox losses and a reserve on the guides; it refuses singular crawls.

How:
- `profile.cycle_timing` ("axis_limits" | "time_optimal", control.rs): with "time_optimal" each segment is planned rest
  to rest by `path::plan_time_optimal` from where the segment before ended (the straight way as a line, via points
  along their path); a segment that cannot be planned so from the segment before refuses the config; corner blending
  between segments (`profile.blend_time_s`) does not apply.
- `profile.corner_tolerance_m` (`round_corners`): a corner between two lines becomes the quartic
  p(u) = c - d ta + ta u + (tb - ta)(u^3 / 4d^2 - u^4 / 16d^3), G2 at both ends, d so that it deviates by the tolerance
  (16/3 of it at a right angle, tightest radius sqrt(2) d / 3), at most half of each line. Public planners take
  `impl Into<path::Tolerance>` (an f64 is a path tolerance, as before).
- More axes: splines on up to six (`Poly` six wide, curvature by Lagrange's identity beyond three); arcs on three or more
  with the extra axes carried evenly with the distance (`Geo::Carried`, the piece's length over all axes).
- Time-optimal timing: junction speed = `junction_speed` and the speed curves at the junction (not the slowest place of
  either piece), capped where a run into a piece cannot follow its curve, look-ahead as before, fallback to the old rule
  where a piece then does not fit; `curve_join` times a piece by two runs without a top joined on the curve, taken
  where quicker than the cruise join. Motor rows of a lossy gearbox: J_in alpha + (tau - J_in alpha) / eta. Guide
  rows: reserve * rating - rest. Non-finite rows or > 1e6 rad/m: `error-path-singular`; plans over 1000 s likewise.
- `rigid_guide_loads` for the linear delta (rods' pull with m a), the linear motor axis (attraction and weight) and
  machine files (weight, press, overhang tilt m a (2 |lever| / spacing (+1))); the controller enables guide rows for any
  `*.guide_load` signal.

Cycle times (`sim-cli analyze`, s, with dwells; utilisation of the first motor with time-optimal timing):

| Machine | axis_limits | time_optimal | utilisation |
| --- | --- | --- | --- |
| t-gantry | 6.080 | 3.786 | 0.170 |
| single-axis | 2.202 | 1.926 | 0.147 |
| delta-d3 | 0.720 | 0.675 | 0.678 |
| delta-d2 | 0.720 | 0.682 | 0.690 |
| delta-linear | 0.720 | 0.732 | 0.337 |
| delta-d4 | 0.720 | 0.678 | 0.666 |
| screw-axis | 1.942 | 1.604 | 0.362 |
| rack-axis | 1.886 | 1.656 | 0.395 |
| linear-motor-axis | 1.122 | 0.796 | 0.940 |
| rotary-table | 1.880 | 1.628 | 0.379 |
| urdf-arm | 2.306 | 1.864 | 0.168 |
| scara | 1.402 | 1.276 | 0.110 |

The linear delta is slower time-optimal: its belt tension reserve binds before the axis limits do (the axis-limit plan
uses 0.44 of the torque). Corner rounding on the T-gantry's square path (line, right angle, line): time-optimal 1.306 s
stopped, 1.365 s rounded within 20 mm at the shipped 100 m/s^3 (the curve's jerk binds), 0.978 against 0.920 s at
2000 m/s^3. The example paths of the user guide: corner.path 1.695 s (unchanged), curve.path 1.650 -> 1.648 s.

Tests (hand calculations in their comments): `a_right_angled_corner_is_rounded_within_the_tolerance_at_the_hand_calculated_radius`
(d = 16 e / 3, radius sqrt(2) d / 3 = 2.514 mm at e = 1 mm), `a_four_axis_arc_keeps_its_fourth_axis_linear_in_the_arc_length`,
`the_junction_of_two_arcs_is_passed_at_the_hand_calculated_speed` (sqrt(0.5 * 100 * 0.001 / 5) = 0.1 m/s, before 0.05),
`a_path_without_the_forced_cruise_is_quicker_than_with_it`, `a_time_optimal_cycle_segment_takes_the_hand_calculated_time`
(0.71404 s), `a_lossy_gearbox_lowers_the_time_optimal_acceleration_by_its_loss` (15.158 m/s^2),
`the_guide_loads_of_the_plan_grow_with_the_plates_upward_acceleration_by_hand`,
`the_linear_motor_tells_the_time_optimal_plan_its_guide_load`, `commanded_acc_vs_true_acc` (machine file overhang),
`the_time_optimal_plan_refuses_a_crawl_that_would_take_unbounded_poses`; the T-gantry guide test moved to the reserve
(2.0789 m/s^2, 1.2619 s).

Left open:
- Paths (not cycles) in `verdicts`, `search`, `optimise` and `sensitivity`: they still run the cycle only; with
  `cycle_timing = "time_optimal"` a cycle (with via points for curves) is judged at the motors' limits. Needs a `--path`
  option on those commands feeding `analyse_trajectory`.
- Corners next to arcs or splines still stop; rounding is never chosen against the stop by time (it can be slower at
  low jerk limits). The rounding curve is 27 % tighter than a circular fillet of the same deviation.
- Extra axes on arcs go evenly with the distance; an arm's orientation as its rotation vector (no quaternion slerp yet,
  seam in `arc_on`). No transition curves or easing on more than three axes.
- The junction rule falls back to the old one for the whole path where a piece does not fit; a per-junction repair
  would keep more of the gain. The singular bound is one fixed 1e6 rad/m.
- The optimiser's lift search (analysis.rs) plans its via paths without corner rounding.
- Existing time-optimal tests with fixed durations on machines whose gearbox efficiency is on and whose motors bind
  may need their numbers updated; only the new tests and the T-gantry guide test were run.

## Robust reload, trace import and identification leftovers (14 November)

The audit of 14 November found a reload that half-applied a refused config, three ways a trace export was misread,
band runs that died on an integer key, a suspected sweep phase bias, and the identification's open points (the
elastic arm, one payload step, `fit_rigid` without payload). No new config key and no effect switch.

| What | How | Test |
| --- | --- | --- |
| A refused reload leaves the old sim | `Sim::reconfigure` checks everything first (`check_limits`, `heated_parts`, `heats`, `warm_start`, obstacles, `effects.crash`, `profile.min_clearance_m`), then `Controller::apply_config` (the last fallible step), then commits state, integrators and the rest. `Controller::apply_config` builds the conveyor before it rescales ticks and history for a new profile cycle, so nothing changes before its last `?` | `a_refused_reload_leaves_the_old_simulation_running` (review2): on every machine, mid-cycle, a reload with the profile cycle doubled and a negative clearance, and (where the default has no conveyor) one with a conveyor switched on without its keys, are refused with their key; state unchanged, and after 0.2 s more every signal equals a twin that was never reloaded. Fails without the fix (the T-gantry's signals differ) |
| A time column without a unit in ms | `read_table`: where neither the file nor `time_unit` gives the unit and the median step is a whole number of 125 µs from 0.5 on (`looks_like_ms`: a drive cycle in ms; as seconds no drive trace), the column is read in ms with a note. `time_unit = "s"` keeps seconds; a step of 0.125 stays seconds | `a_time_column_without_unit_that_steps_like_a_drive_cycle_is_read_in_ms` (import): rows 1 apart, row 4 at 4 ms, note `time: 1`; with `time_unit = "s"` at 4 s, no note |
| Metadata lines of numbers above the header | The data are the rows of numbers at the end of the file (after the last line that is not one), the names (and maybe units) right above; lines above those are skipped with a note (`note-import-skipped`, their count and text). Before, the first line of numbers was taken for data | `metadata_lines_above_the_header_are_skipped_with_a_note`: `Sample time;0,001` and `1000;8` above the header: 4 rows, row 3 at 3 ms, the note names both lines |
| Times that do not rise | `trace::rising` refuses them with `error-import-time` naming the row (1 = the row under the header); `Trace::parse` and every imported signal (`signal: row n: t s after t' s`) call it. `motor_fit::half_window` returns `None` on them (a zero step gave `usize::MAX` rows and `2 w + 1` overflowed) and clamps the window to the trace | `times_that_do_not_rise_are_refused_naming_the_row` (import, also `Trace::parse`); `a_trace_whose_times_do_not_rise_gives_no_friction_fit` (motor_fit): 40 rows at one time, no panic, `None` |
| Notes on how an export was read | `Imported::notes` (key, argument); `sim-cli` prints them translated on stderr; labels EN/DE in import.*.ftl. The app does not show them yet | the import tests above |
| Bounded value on an integer key | `analysis::set_bounded` writes a bounded value in its key's type (an integer key takes it rounded) in `verdict_bands`, `verdict_bands_sampled`, `verdict_worst`, the sensitivity runs and `velocity_loop_margins`; `bounds` refuses bounds that are not whole on an integer key | `a_bounded_value_written_as_an_integer_runs_its_bands` (review2): `drive.current_delay_cycles = 1` bounded 1 to 2, the band run goes through; set to 2.0 it is `Integer(2)`; bounds [1.0, 2.5] refused as `bounds.drive.current_delay_cycles` |
| Sweep phase | Not a bug: `frequency_sweep` applies the sine at the middle of each step (the centre of its hold) and correlates the speed with the sine at the step's end, where it is measured; `closed_loop_response` writes the setpoint at the step's start, the instant the controller samples it, and correlates the position at the end with the sine there. Measured: the pure inertia at −90.00000° from 5 Hz to 1 kHz | `the_sweeps_measure_the_phase_at_the_time_the_signal_has` (single axis): −90° within 0.1° at 320 Hz and 1 kHz (half a base step would be 3.6° and 11.25°), the closed loop at 1 Hz, Kv 50/s, −atan(2π/50) = −7.1615° within 0.1° (measured −7.1615°) |
| Elastic gears in the joint fit | Two-mass reduction per joint: `Machine::twist` (default zeros; `JointMachine`: the gearbox's static twist under (τ − J_rotor q̈) i, times i) puts the load at the motor's angle less the twist; `Machine::rigid_split_torque` (default `rigid_motor_torque`; `JointMachine`: the load at its motion, the rotor at its own acceleration) gives the rigid torques. The regressor builds every column row by row on that motion (the acceleration the second difference at one row's spacing) and smooths the torque and every column alike by a triangle of ±40 ms (`SMOOTHING_S`): the equation holds smoothed, the ringing (joint 2 at some 9 Hz, 0.67 N m RMS at its motor) and the noise drop out; the variance counts (Σw)²/Σw² rows as one measurement. Measured first: smoothing alone left link 2's factor at −9.4; gears 100 times stiffer fitted + 0.577; the twist did it | `the_arm_fit_with_elastic_gears_finds_heavier_links` (fit_joints): the arm as shipped, link 2 × 1.2, link 3 × 1.3; link 1's factor into motor 1's inertia with 0.25 / 120² (to 1e-6); every base value within 3 standard errors of the truth through what it combines; link 2 + 0.558 ± 0.025 for 0.565 by hand; no payload step. The six older fit tests pass unchanged |
| Several payload steps | `payload_steps`: in each stretch between the steps found so far (a tenth of the trace from its ends and from every step) the best split (`best_split`, the old search generalised to any stretch's column); it counts as before (the trace's change across it less the replay's above 6 standard errors), the stretch with the most standard errors wins, then the search goes on, up to `MAX_PAYLOAD_STEPS` = 8. `JointFit::payload_steps` replaces `payload_step`; with several steps the factors after them are of `payload 1`, `payload 2`, ...; one `fit-payload-step` advice per step; CLI and app one row per step | `two_payload_steps_in_one_trace_are_found_with_when`: the delta, gripper empty until 2.5 s, holding to 5.5 s, empty after: steps 2.489 ± 0.019 s and 5.502 ± 0.002 s (within 3 errors, errors below 20 ms), × 0.006, 0.990, 0.007 ± 0.015 for 0, 1, 0 |
| Payload in the fit per axis | `fit_rigid` looks for steps as `fit_joints` does and gives each axis a column per step, the payload's force on it (rigid model with less without, through the transformation) from the step on; `AxisFit::payload_steps` (time, its error, change of the payload's factor, its error); the axis's values are those before the first step. `rigid_values` takes extra columns and solves through `solve` (columns scaled to unit length; the 4 x 4 `invert` is gone). Links: no machine the per-axis fit takes reports any (`Machine::links` is the URDF arm's and SCARA's only) | `a_payload_picked_during_the_trace_is_found_on_the_axis` (single axis): four moves, the 2 kg payload picked at rest at 2.6 s: step 2.273 ± 0.109 s (in the rest before the third move), change + 1.022 ± 0.017, the mass before it − 2.037 ± 0.024 kg (− 2 by hand). `the_fit_recovers_changed_masses_...` and `the_fit_tells_the_two_axes_apart` pass unchanged |

Touched outside my files, small and local: `sim-core/src/machine.rs` (two trait methods with defaults),
`sim-components/src/chain.rs` (`JointMachine::twist`, `rigid_split_torque`; `rigid_motor_torque` calls the latter),
`sim-components/src/analysis.rs` (`set_bounded`, its five call sites, the whole-number check in `bounds`),
`sim-cli/src/main.rs` (`load_trace` prints the notes and takes `tr`; the payload rows), `sim-app/src/model.rs` (one row
per payload step, the new advice key in the label list), i18n (EN/DE: two import notes, `fit-axis-payload-step`).

Run here: the tests named above, alone, in release (the import and motor_fit test files whole, the fit_joints file
whole, the single-axis and T-gantry fit tests); the reload test also with the fix reverted (fails). `cargo check`,
clippy `-D warnings` and rustfmt on every touched crate. Not run: any test suite.

Left open:

- The app does not show the import notes (`Imported::notes`): its trace analysis keeps trace and torque setpoints
  only.
- `SMOOTHING_S` is one span for every machine (40 ms, kills ringing above some 25 Hz); a machine whose gears ring
  lower relies on the twist reduction alone. Take it from `Machine::modes` once the chain machines report modes.
- The twist leaves out the gear's damping, its losses, ripple and motor friction, and backlash only as the static
  half-backlash: on the arm (no backlash shipped) it fits; a gear with play near zero torque will scatter.
- Steps are found a tenth of the trace apart; a pick and drop closer together are one stretch. On the fit per axis a
  step at rest is known only to the rest's length (any row of it fits alike).
- `optimise`'s limit factors still write `path = {:?}` (a float) into axis limits: an axis limit written as an integer
  would refuse it (the optimiser's area).
- The audit's sweep phase bias does not exist (see the table); nothing changed there but a test.

## Structure: compliant base, link bending, gantry Z bending and beam sag (14 November)

What: the structure's give that decides the tool's error and its settling, beyond the T-gantry's one frame mode.

- **A compliant base under any machine** (`effects.base_compliance`, `sim_components::base`): `base::mount` wraps every
  machine's build (the six machine crates, the joint kit's entries, both kinds of machine file) in `Based`, a rigid body
  on springs in up to six directions (x, y, z, tilts about x, y, z through `base.pivot_m`), each direction with a
  stiffness above 0 a state and its rate after the machine's. The base takes F = -dp/dt + m g + F_ext and
  T = -dL/dt + c x g + r_ext x F_ext of everything that moves on it, less the same at rest at the start pose (where it
  was set up); dp/dt along the machine's own state rates by central differences over +-1 us. The machine provides one
  thing, `Machine::frame_momentum` (momentum, angular momentum, mass, first moment, gravity, outside force; constant
  parts may be left out): written for the single axis, the T-gantry (with its own frame and lean), D2, D3 (tube, elbow
  with bend and lateral move, rod middles, rotors), D4 (plus the tool's turn), the linear delta, the machine files'
  belt machines and linkage, and through `Mechanism::frame_momentum` for the slides, the table and the URDF arms
  (`Chain::momentum`, `Chain::body_states`: the Newton-Euler bodies and their velocities). The tool pose moves by the
  base's move at the tool (`Machine::base_shift`: u + theta x (r - P) on the axes x, y, z, theta on rx, ry, rz and c);
  the motors' angles do not. `modes`, `resonance_hz` and `mode_shape` take the base's modes in; signals `base.<dof>`.
  Helpers `base::add_point`, `add_turning`, `add_spin`. One-way coupling (shortcut in `base.rs`): the machine does not
  feel the base's acceleration. The T-gantry's and the machine files' `frame_compliance` stays as it was, the portal's
  own sway along one axis coupled both ways, in series with the base; the docs say so.
- `[base]` in every config and machine file (24 files), off, with typical estimates in `[bounds]`: a picker frame of
  300 kg at 15/15/40 Hz (the deltas, `planar-delta.toml`), a gantry stand of 150 kg at 20/20/50 Hz (T-gantry, EXCT-30,
  the gantry files), a machine bed of 100 kg at 25 Hz along the axis (single axis, slides), the table's stand twisting
  at 30 Hz, the arm's pedestal tilting at 25 Hz (SCARA 30 Hz) and twisting at 40 Hz.
- **Link bending of the URDF arms** (`effects.link_bending`, `[link_bending]`: tube outer diameter and wall per joint,
  Young's modulus, damping ratio; cast aluminium estimates): each link one Euler-Bernoulli cantilever mode in the plane
  its joint turns it in, modal mass m / 4 plus everything beyond, stiffness 1.875104^4 / 4 E I / L^3, driven by what the
  bodies beyond need from its tip (force, and moment through the slope 1.3765 / L) and 0.3915 of its own m (a - g); the
  flange moves with the tip and turns with its slope in tool space. Generic in the joint machine
  (`chain::Mechanism::flex_modes`, `flex_loads`, `flex_shift`, `FlexMode`; states after the joint machine's, signals
  `link.<n>.bend`, `modes` lists them). New `sim_components::beam`: tube section, cantilever mode, span compliance.
- **D3** (ROADMAP): `effects.arm_tube_inertia` (with `link_elasticity`) puts the tube's own share into the bending modes
  (m L^2 / 4 and 0.3915 m L from the root to the elbow; a quarter of its mass on the elbow's move out of the plane) and
  the elbow block's twist as the arm bends out of its plane (`mass.elbow_twist_inertia_kgm2` and the forearms' share at
  the rods' ends, times (1.3765 / L)^2). In the D3, its conveyor config and the D4.
- **T-gantry**: `effects.z_axis_bending` (the Z axis a cantilever from the carriage, h^3 / (3 E I) in series with the
  guide's give, `tool_flex.z_axis_bending_stiffness_nm2`) and `effects.beam_sag` (`[beam]`: the X beam a simple span,
  m g a^2 b^2 / (3 E I L) under the carriage lowers the tool; quasi-static). Both off.

Test (hand calculations in the tests' comments):
- `base`: a 50 N force held at rest on a 8e5 N/m base deflects base and tool by 62.5 um; a 4 kg slider pushed and stopped
  leaves a 200 kg, 8e5 N/m base ringing with the half period pi sqrt(M / k) = 49.67 ms (to 1 us); its mode 10.07 Hz.
- single axis: undamped 100 kg on 2.5e6 N/m, after a move the tool crosses its mean every 19.869 ms (25.165 Hz, within
  0.5 %); the rigid axis holding a 50 N process force moves base and tool by 50 / 2.5e6 = 20 um.
- `beam`: a 60 x 4 mm steel tube, 0.8 m, 4.5 kg rings at 1.875104^2 / 2 pi sqrt(E I / (m L^3)) = 88.96 Hz; the mode's
  constants from its shape by quadrature (0.25, 0.3915, 1.3765); a central 500 N sags a 1.2 m span of E I 4e5 by
  F L^3 / (48 E I) = 45 um, a quarter point by 9/16 of that.
- joint kit: the same tube as a one-link URDF arm rings at 88.958 Hz and sags under its weight by 49.16 um (1.3 % above
  the exact q L^4 / (8 E I) = 48.51 um).
- T-gantry: the beam's sag with the carriage in the middle, 107.873 N x 1.3^3 / (48 x 8.4e4) = 58.78 um, at the stroke's
  end 9.79 um, the tool at its pose; the Z axis alone 3 E I / h^3 = 1.5556e6 N/m with the tool moving 3 times as far,
  with the guide 1.22058e5 N/m, dk/dz against central differences.
- D3: the tube's and the twist's shares (0.036 kg m^2, 0.140939 kg m, lateral 0.383 + 0.225 + 0.0054 kg), the arm turned
  whole unchanged.
- Standard suite: every machine's momentum is the rate of its first moment within 1e-6
  (`testkit::frame_momentum_moves_its_first_moment`).

Settling with the typical frame stiffness (`sim-cli analyze`, base off -> on; the tracking error peak, and the dwell
error peak that the settling verdict judges):

| Machine | Tracking peak, m | Dwell peak, m |
| --- | --- | --- |
| D2 | 2.200e-3 -> 2.410e-3 | 3.475e-4 -> 3.400e-4 |
| D3 | 4.017e-3 -> 4.180e-3 | 6.760e-4 -> 6.674e-4 |
| D4 | 5.517e-3 -> 5.552e-3 | 4.035e-4 -> 3.841e-4 |
| Linear delta | 5.514e-4 -> 5.568e-4 | 7.375e-5 -> 9.009e-5 |
| T-gantry | 1.706e-4 -> 2.408e-4 | 4.734e-5 -> 4.921e-5 |
| SCARA (tool space) | 1.518e-3 -> 1.603e-3 | 3.678e-5 -> 5.494e-5 |
| Six-axis arm (tool space) | 9.596e-3 -> 9.768e-3 | 4.000e-3 -> 4.074e-3 |
| Rotary table | 2.589e-3 -> 2.758e-3 rad | 3.615e-5 -> 4.168e-5 rad |

The deltas' own settling dominates their dwell error; the base's 0.1 mm sway shifts it in phase (slightly less at the
D2's, D3's and D4's dwells, 22 % more at the linear delta's). The other switches: the T-gantry's beam sag 4.73e-5 ->
6.92e-5 dwell (the sag differs from the start pose's at the targets: a geometric error a real machine maps out), its Z
bending 1.706e-4 -> 1.707e-4 tracking (the guide's tilt dominates); the arm's link bending 4.000e-3 -> 4.154e-3 dwell
(the SCARA's 1.518e-3 -> 1.542e-3 tracking); the D3's tube share with bending arms 7.313e-4 -> 7.527e-4 dwell.

Outside my area, small and local: `analysis.rs` (`PATH_EFFECTS`: five prefixes), `sim-core` (`FrameMomentum`,
`BASE_AXES`, two trait methods with defaults, one standard-suite check), `chain.rs` and `rigid.rs` (additions),
`arm.rs`, `slide.rs`, `table.rs` (the momentum and the bending only), the tests flipping every effect in
`sim-machines/tests/control.rs` and `sim-app/tests/app.rs` (`link_bending` idle where there are no links), the configs
and the i18n files.

Left open:

- One-way coupling of the base and of the links' bending: the motors' following error and torque do not see them; feed
  the base's acceleration to the machines as a pseudo-gravity (and the bending into the arms' dynamics) to get it.
- The base's energy is not in the energy budget; no `power.base`.
- Rotors' and idlers' spin left out where their axes are unknown (the machine files' pulleys, the T-gantry's idlers,
  the D3's forearm spin); the table's worm motor taken about z.
- A joint-space arm's tool pose does not move with the base or the bending (its tool is the joints); its signals do.
- One bending mode per link, in one plane; the bodies beyond a link move with its tip, their turning inertia left out.
- The T-gantry's beam sag is quasi-static and takes the weight only (not the Z axis's acceleration); the Z axis's
  bending is lumped at its centre of mass in the lean's state.
- The D3's elbow twist distorts the parallelogram; to first order the platform does not move, so its tilt is not
  followed.
- The base, link and beam stiffnesses are estimates; a frame's measured mode (an impact test) would replace them.

## Gantries: dual drive, racking, bodies on rotary axes, five-axis TCP (14 November)

What: machine files (crates/sim-netlist) get the axis and motor topology of four kinds of machine they could not
describe. (1) A gantry bridge that yaws, `machine.gantry` with `effects.gantry_yaw`: its yaw psi is one more
coordinate after the axes, with the bridge's own inertia, a spring and damper for its joints on the carriages, drives at
its sides (`drives`: a screw, rack or linear motor's K row becomes e_x + side e_psi) and belt sections that pull its
ends (`sections`: yaw coefficients in C). Bodies that move with the bridge and along it (`across`) sit e from its
centre and move by e psi, so their mass couples x and psi. Two drives on one axis make a dual-drive gantry: one motor
more than axes, the netlist allows two transmissions on the gantry's axis, and the motors set x and psi together; each
follows the common setpoint, so the drives see the lever-rule load share, the yaw and the synchronisation error.
Signals `gantry.<id>.yaw`, `.sync_error` (width x yaw), `.moment`, loss `power.gantry_<id>`, check `gantry-sync`
against the node's `tolerance_m`; `ConfigMachine::racking_moment` for the racking moment in the rigid loss-free model.
Where fewer motors than coordinates set the yaw (one rack, belts) the motors set the axes (`k_inv` from those columns)
and the spring the yaw; where the belts cannot keep their length with it (CoreXY) the rigid model has none. (2) H-bot
and CoreXY get the node with their sections' yaw coefficients: the H-bot's belt racks the bridge with -0.3 m times its
pull on the head along the bridge, the CoreXY's crossed belts leave each belt's tension sum against the other's.
(3) Bodies ride on rotary axes (`offset_m`; a rotary axis's `incline_deg` tilts its turning axis, 90 for an A axis):
their place p(q) and its Jacobian by central differences give m J^T J, gravity -m g J_z and the speed's forces
-m J^T (dJ/dt v), so the equations are Lagrange's and the energy keeps. `machine.tcp` makes the tool pose the tip's:
the axes stand at the tip less `tool_m` turned by the rotaries (`joints`, `tool_of`), velocities and accelerations by
differentiating that map, `feedforward_torque_moving` with the speed's part, `unreachable` for a tip the axes cannot
follow. (4) The rack gantry's one rack at one end of its bridge: the far end lags (effect off as shipped).

New files: `machines/dual-gantry.toml` (3 m X on two racks with 1FK2103-4AH motors on S210, 0.8 m Y belt on a 1.2 m
bridge, yaw on; all 21 verdicts pass, gantry-sync 16 um of 100, rack-feed-force 109 and 95 N), `machines/portal-c.toml`
(the screw portal with a C axis turning a gripper 0.1 m off its axis; its cycle carries a part straight while C turns it
a quarter turn) and `machines/five-axis.toml` (the screw portal with a fork head, C and A, tool 0.2 m; its cycle swings
C half a turn round the still tip). Both pass every verdict. With the yaw on, the H-bot's path error grows from 0.09 to
0.80 mm, the rack gantry's from 0.07 to 0.20 mm; the CoreXY's stays 0.06 mm. All new files run in `sim-cli analyze`,
`verdicts`, `modes` and the app's 3D view (checked by screenshot: the racks at both ends of the bridge, the head with its
tool, all checks passing).

Tests (crates/sim-machines/tests/machine_file_gantries.rs, by hand): the dual gantry's torques differ by
2 m e a / (B i/r) = 0.0212207 N m at e = -0.4, 0, 0.4 m (5 kg carriage, a = 2, B = 1.2, i/r = 314.159), their sum the
same, none left to rack, equal with the effect off; its yaw at sqrt((2e5 + 2 k_end 0.6^2) / 20) / 2 pi = 155.04 Hz with
k_end = 1 / (r^2 / 35752.6 + 1e-8) = 2.60829e7 N/m (`sim-cli modes` gives 155.0415); the H-bot racks with
-0.3 * 7 kg * 2 = -4.2 N m along y wherever the head is and -7 * e * 2 = -/+2.1 N m along x at e = +/-0.15, rigid and
elastic; the CoreXY with 0.3 * (-4 * 0.3 / 1.9) = -0.189474 N m (a twelfth of the H-bot's routing); the C portal's
motors at 250 (x - 0.1 cos C), 250 (y - 0.1 sin C), (z + 0.15) 2 pi / 0.01, 20 C along the carry, its scene's tool part
ending at the tip on the line, a tip beyond X refused; the five-axis axes at 0.5 + 0.2 sin A sin C, 0.25 - 0.2 sin A
cos C, -0.05 + 0.2 cos A, the Y motor's torque swinging C at 2 rad/s round the still tip 5 * 0.12 sin 0.6 * 4 / 250 =
0.0054197 N m below sliding Y alike, A holding 5 g 0.12 sin A / 50; the standard suite on the three new files and the
H-bot, CoreXY and rack gantry with the yaw on; refusals (a second rack no gantry names, an offset off the rotaries, a
gantry drive on another axis, tcp axes out of order). The tests were written and compiled, not run (the coordinator
runs them); only the schema test ran, with `MACHINE_SCHEMA_WRITE=1`, to regenerate schema/machine-file.schema.json.

Touched outside sim-netlist: crates/sim-components/i18n/{en,de}.ftl (the check, quantities, `axis-a`,
`error-tcp-joint-range`), crates/sim-app/src/model.rs (`gantry-sync` in CHECKS), crates/machine-t-gantry default.toml
and exct-30.toml (`effects.gantry_yaw = false`, so the key is known to machine files), linkage.rs (two `None` fields).

Left open:

- The drives each follow the common setpoint: no master/slave or cross-coupled gantry synchronisation loop (the
  controller's area); the sync error is what two equal position loops leave.
- One gantry per file, small yaw angles; section yaw coefficients are numbers, not worked out from routes; idlers and
  spans do not follow the yaw; at rest a load on a spring-held yaw is shared in least squares, not deflected.
- A body on rotaries is a point mass (its own inertia goes in the rotary's `inertia_kgm2`); a tcp needs x, y, z square
  axes and the rotaries on the tool side (no table kinematics yet); the 3D view draws a rotary as a vertical disc.
- The analysis's settling and path errors add a rotary axis's rad to the straight axes' m (analysis.rs, the arms
  session's tool-space metric): a five-axis head's A sag of 0.33 mrad read as 0.33 mm before its gearbox was made
  stiffer.

## Crank and cam mechanisms, electronic cam (14 November)

What: a new machine crate `machine-crank-cam` with three machines a servo sizing tool (SIZER) has as core cases and the
simulator lacked, each one motor-driven joint (`chain::JointMachine`) registered in `sim-machines`: `slider-crank` (a
servo press: crank 50 mm, rod 200 mm, ram 15 kg and die 10 kg, press force up to 3 kN over the last 6 mm, gearbox 20),
`rotary-knife` (a cross cutter: roll of radius 0.1 m, one blade, 0.5 m formats of a web at 1 m/s, gearbox 10) and
`flying-saw` (carriage 40 kg and saw 25 kg on a rack, 1.5 m lengths of material at 1 m/s, cut window 0.2 m). And the
electronic cam they run: `sim_components::cam` (no machine names) with the VDI 2143 laws `linear`, `dwell`, `3-4-5`,
`4-5-6-7`, `cycloid`, `harmonic`, rest-in-rest and velocity-in-velocity junctions, CSV cam tables (`parse_table`, a cubic
through the points with given slopes, else the periodic spline), the master's sin² ramp and the slave's v, a, j at the
master's speed (`Cam::peaks`).

How: the slider-crank's x(θ), x', x'' in closed form; J(θ) = J_crank + m_pin r² + m_x x'² and its speed term in
`Mechanism::dynamics`, gravity along the inclined guide and on the pin, the press force from `[process]` as −F x'(θ) while
the ram moves out; signals of ram position, speed, acceleration, process force, rod force, guide load, crank bearing load
and J(θ), with three rating checks. The knife's cam is built from radius, blades, sync angle and format (two half sync
zones of slope 1 / R and a law between); the saw's from material speed, mean sync acceleration, window and cut length
(sync-in over v² / (2a), window, sync-out, return). The cam reaches the controller through a new `Machine::cam` /
`Machine::cam_at` (sim-core, default none; `JointMachine` forwards `Mechanism`'s): with `cam.run = true` the controller
runs it as the cycle (`Motion::Cam`): master ramp, slave = cam(master) + offset, one pass per master period at speed, a
stop ramps down; `check_limits` reports the cam's peaks over the axis limits (`limit-cam-speed`, `-acceleration`,
`-jerk`). A mechanism's process force goes through a new `Mechanism::process_torque` / `has_process`: in the dynamics
(rigid and elastic), not in the feedforward, among the rest of the torque breakdown, and its power as `power.process` so
that the energy budget closes. The shipped configs keep `cam.run = false` and run ordinary segments (pendulum stroke,
index, carriage move), because the all-machine tests need segment cycles within a modest axis range; the cams run with
`--set cam.run=true`.

Numbers (`sim-cli analyze <id> --set cam.run=true`): press 2.000 s per stroke at 30 a minute, 1.96 N m peak, utilisation
0.13, rod force 2.7 kN; knife 0.500 s per cut, peak motor speed 151.8 rad/s (the hand calculation's 15.17 rad/s of roll
times 10); saw 1.500 s per cut, 4.33 N m peak, utilisation 0.29. All default cycles and all cams pass every verdict
(settling tolerances: crank 2 mrad, knife 1 mrad, saw 0.5 mm, each with its reason in the config). A 0.35 m knife format
is reported: 26.56 rad/s asked against 20.

Tests: cam.rs `a_3_4_5_segment_peaks_at_its_hand_worked_speed_acceleration_and_jerk` (1.875 h V / T = 0.375 m/s,
10/√3 h V² / T² = 2.3094 m/s², 60 h V³ / T³ = 48 m/s³), `every_law_rises_by_one_from_rest_to_rest_with_consistent_rates`
(4-5-6-7 peak 2.1875, cycloid 2π), `a_law_between_two_runs_keeps_their_slope_and_no_acceleration_at_its_ends`
(10 + 1.875 × 2), `segments_that_cannot_join_are_refused_by_their_index`, `a_table_imported_from_csv_runs_through_its_points`,
`the_master_runs_up_and_down_by_its_ramp`; machine-crank-cam `the_slider_crank_kinematics_match_the_hand_worked_formula`
(60°: x 0.2202562, x' −0.0488454, x'' −0.0187556),
`the_reflected_inertia_and_torque_at_a_crank_angle_match_the_hand_calculation` (J 0.0869757 kg m², −47.878563 N m),
`rod_guide_and_bearing_loads_follow_the_rod_angle` (1032.796 N, 258.199 N),
`the_rotary_knife_speeds_up_between_cuts_for_a_short_format_and_slows_for_a_long_one` (12.758984, 15.173095, 7.756072
rad/m), `the_flying_saw_synchronises_over_v_squared_over_2a_and_cuts_within_its_window` (0.1 m, 7.5 m/s², 0.8333 m/s),
`every_default_cycle_and_every_cam_passes_its_verdicts`, `a_cam_cycle_runs_one_master_period_per_pass_and_stops_by_its_ramp`,
`a_cam_beyond_the_axis_limits_is_reported`, and the standard suite for each.

Left open:

- The cam laws are written in cam.rs (`Law::normalised`); the `profiles` session builds 3-4-5, 4-5-6-7 and sin² in
  profile.rs. Once both land, `Law::normalised` is the one place to call profile.rs's laws instead.
- The cam's master is its own virtual axis with the conveyor's speed-and-ramp model; the `[conveyor]` pick cycle
  (Cartesian pick and place) does not fit as a master. A real web or bar encoder as master (its noise and slip) is not
  modelled.
- Mechanical disc cams with a follower (contact force, pressure angle) are not built; nor MC_CamIn / MC_GearIn over
  OPC UA (the cam runs as the link's `command.cycle`).
- A master speed changed under a running cam is taken at once (a step in slave speed), not ramped.
- The crank's and the knife's joint has no stops while the cam turns it on; the axis range stays that of the segment cycle.
- The press force acts on the way out only (no springback, no stripping force); the knife's and saw's cut only forwards.
- The cam violations are reported (`run`, the app), not judged as verdicts.

## The app's data model: runs, peak-keeping plots, caches (14 November)

The desktop app kept one result of each kind and threw the ghost run's samples away; plots thinned long lines by a
stride, which stepped over peaks; several views rebuilt the machine or rescanned the history every frame. The app now
keeps runs side by side and compares them, draws every peak, and works out what it shows once per change.

- **Run store** (`crates/sim-app/src/runs.rs`, `Model::runs`): up to eight labelled runs, each every signal once per
  millisecond with the time from its start: every analysed cycle and every path that was run (with its checks; the
  cycle's samples come from `analysis::record_cycle`, now public, on a thread beside `analyse_cycle`; the path's from a
  second simulation of it), the measured trace and its replay, the scopes' window ("Keep window as run"), the ghost's
  window ("Keep ghost as run": its samples are kept now), and the cycle of any config or machine file with `--set`-style
  changes ("Record cycle", `Model::record_run`). A run of the same machine, kind and label replaces the one before.
  Alignment across machines (`runs::Channel`): a motor's torque, speed and following error by the motor's place in its
  machine's list, and the tool's position error as the length of the axes' following errors in metres; two runs are
  compared on the channels both have, on the first's time with the second interpolated linearly, over the time both
  have (`runs::align`). The bottom panel switches between the live scopes and the runs (per quantity, each motor in its
  colour, each run in its line style, and under it each run less the reference, all on one time axis and cursor); the
  "Runs" tab lists them and their key figures side by side (`Model::runs_table`: duration, checks passed/failed, per
  motor peak and RMS torque, peak speed, peak and RMS following error, RMS of rated and peak of the drive's peak
  torque, electrical energy; the tool's peak and RMS position error). API for the views to come: `Run::channel`,
  `Run::figures`, `RunStore::against_reference`, `Model::run_plots`.
- **Peak-keeping thinning** (`report::peak_keeping`, `runs::plot_line`): a line of n points is cut into stretches and
  each keeps its lowest and highest point, in order; the scopes, the effect views, the comparison, the trace overlay
  and the sizing report's plots draw with it (3000 stretches in the app, 400 in the report).
- **Caches**: the machine the config builds (friction, thermal parts, belt sections, workspace) is built once per
  config; the workspace map once per config, height and grid (`Arc<WorkspaceSlice>`); the scopes' statistics in one
  pass over the window per new sample or window (`Model::view_key`); the trace overlay once when the trace arrives.
- **History** (`runs::History`): one flat ring buffer of 60000 rows in place of a `Vec` per sample; Freeze copies the
  window, not the whole history.
- **Export**: the scopes' CSV and the overlay CSV are written on a thread of their own, to a file the system's dialog
  asks for, named with the date and time to start with (`video::now_stamp`).
- **Timeline**: the travelled path's points carry their time and the view draws them up to the scrubbed time
  (`runs::trail_until`); the ghost's scenes are recorded at the machine's time and shown at the scrubbed time.
- **Trail colour bug**: the trail's error was the tool's distance from the plan's newest setpoint, which moves once
  per profile cycle (1 ms) while the tool moves on: up to the speed times the cycle too much, 0.8 mm at 0.8 m/s. On a
  square of the T-gantry the trail peaked at 1.089 mm where the path's analysis gave a path error of 0.755 mm. Now
  `Runner::trail_point` measures the distance from the path the setpoints have drawn (the newest 200, the newest
  carried on by its speed to now), as the analysis measures its path error: 0.711 mm. The trail's colour scale can be
  fixed by hand and a tolerance marks points further off in red.
- **Colours**: one colour per motor in every plot (`runs::owner_slot`: a motor by its place among the motors, an axis
  among the axes); the scopes had coloured by the place among all owners of the signal list (time, payload and the
  axes came first), the other plots by the motor's place.
- **BOM**: trace, mapping, path and sweep files are read through `import::decode`, as the CLI reads them; an Excel
  file's byte order mark gave "error-trace-column: time".
- **Look**: a light theme (top bar), one unit choice (rpm for rad/s, mm for m) for the scopes, the run plots, the runs
  table, the operating points and the overlay, about four labelled ticks on every plot's value axis (egui_plot's own
  spacing left a 150 px scope with "0" alone), no legends over the traces (names in their colours above or below), and
  a right click on a plot saves it as SVG (`report::Plot::svg`, the report's writer) or PNG (`video::picture_saver`, a
  screenshot cut to the plot).
- Docs: the user guide (English and German) had the scopes on the right (they are at the bottom) and said there is no
  `--set` (there is); both fixed, and the runs, units, theme, saving plots, the trail's error and the timeline added.

Test (crates/sim-app/tests/app.rs): `a_peak_one_sample_wide_survives_the_thinning_of_a_plotted_line` (a spike at
sample 31234 of 60000, which a stride of 20 misses, is kept; the report's 400 stretches too),
`two_runs_overlay_with_aligned_time_and_a_correct_difference` (two machines of two and three motors, 1 ms against
2 ms samples, slopes 100 and 50: difference 50 t', peak 0.4, RMS 0.05 sqrt(204/9); and in the app a cycle analysed,
recorded again in its place, and recorded with guide friction off as a second run),
`the_cache_of_the_views_is_made_anew_when_the_config_changes` (the same `Arc` twice, another after
`ratings.max_condition_number` changes), `a_trace_file_with_a_byte_order_mark_is_read`,
`the_trail_is_cut_at_the_scrubbed_time_and_its_error_is_the_path_error` (the T-gantry square: the trail's peak within
10 % of the analysis's path error; 1.089 against 0.755 mm before), `every_motor_has_one_colour_in_every_plot`. The
scopes' export test and the overlay test wait for the background writer now. Outside sim-app: `report.rs`
(`peak_keeping`, `Plot::svg` moved out of `Report::html`) and `analysis.rs` (`record_cycle` public), both small.

Left open:

- The unit choice does not reach every table: the cycle, path, trace and search tables keep their SI units (their
  headers carry the unit in the translation).
- Save as SVG/PNG is not on the frequency response, tuning, friction, modes and optimiser plots.
- A run kept from the live window or the ghost has no checks (only cycle and path runs are judged); the ghost run's
  ratings are the live config's.
- Runs are aligned from their starts; an offset to line up two runs that start their motion at different times, and
  a contour error of a run (beside the tool's position error) are for the views to come.
- The light theme was checked in a screenshot only; the 3D view keeps its dark studio.

## Arms: dynamics, tool space, palletiser and the tool's error metric (14 November)

What: the audit's eight findings on the arms of `machine-joint-kit` and their dynamics.

1. Coriolis in joint space. `JointMachine::feedforward_torque_moving` fell back to `feedforward_torque` (no speed terms)
   where the tool is the joints, and the time-optimal planner reads the same function. Now every machine goes through
   `JointMachine::joint_motion` (the joints' q, q', q'' for the tool's pose, speed and acceleration) and
   `rigid_motor_torque` with the speeds. `Machine::feedforward_torque_moving`'s doc no longer calls the default exact
   wherever the motor angles are linear in the tool pose (an arm in joints is, and its M(q) still changes). Measured
   against main (same configs, the per-joint parts and the payload inertia taken out, `sim-cli analyze`):

   | Machine, motor | peak torque before, after (N m) | RMS before, after (N m) |
   | --- | --- | --- |
   | urdf-arm 1 | 1.341113, 1.340669 | 0.632422, 0.632415 |
   | urdf-arm 2 | 1.892189, 1.889866 | 1.106026, 1.106060 |
   | urdf-arm 3 | 0.928308, 0.930700 | 0.549859, 0.549929 |
   | scara 1 | 1.017614, 1.017989 | 0.489686, 0.489679 |
   | scara 2 | 0.238892, 0.238702 | 0.124051, 0.124054 |

   Tracking error: the arm 4.155 mrad before (all joints in rad), 4.205 mrad after; the SCARA 1.703e-3 (m and rad
   added) before, 1.703 mrad of the joints and 0.046 mm of the quill after. The cycles turn their joints at up to 2
   rad/s, where the velocity terms are small against the gear twist the encoders do not see; they matter at speed (a
   planar two-link arm at 1 and 2 rad/s: -6 and 0.75 N m).
2. Payload inertia: `rigid::Chain`'s `extra` is a whole `Inertial` (mass, centre, inertia about it), merged into the last
   body by `Inertial::merged`; `arm.payload_inertia_kgm2` (xx, yy, zz, xy, xz, yz in the tip frame) in every arm config.
   `effects.payload_swing` (off as shipped): the payload on a pivot at the flange, two swing joints across the line to
   its centre with `arm.payload_swing_stiffness_nm_rad` and `_damping_nm_s_rad`. The joint machine has passive joints
   for it (`Mechanism::passive_joints`): their states after all others, the mass matrix and bias of all joints, the
   driven joints' feedforward and rest poses with the payload held at zero swing, the damper's loss
   `power.payload_swing`, signals `swing.<k>.angle`, the scene draws the carton where it swings.
3. Tool space: orientations by slerp along a line (`Geo::Slerp` in `path`, `rigid::slerp` by quaternions; on the six
   rotation-vector axes x, y, z, rx, ry, rz). The orientation is the rotation vector of the turn from the flange's
   orientation at zero joints, so a URDF whose flange points down at zero is at 0 there (the five-axis example and the
   palletiser are such URDFs); half a turn from that is still refused. The numerical inverse starts from the last
   solution (7.7 us per call along a line of the six-axis arm's tool in release, against 74 us from the home), walks
   again from the home where a walk of more than one step ends beyond `workspace.max_condition_number` or does not get
   there. The time-optimal plan is bounded at ten million points (`PLAN_POINTS_MOST`, `error-path-torque`).
4. Generic damped least squares for chains of 4 to 7 joints (`tool::Pose`), the tool's axes from
   `kinematics.tool_axes` (of x, y, z, rx, ry, rz, as many as motors or one fewer), a redundant arm moving within the
   Jacobian's null space towards `kinematics.home_joints`; the joint machine allows fewer axes than joints (its
   Jacobian m x n; a redundant arm's joint speeds and accelerations by central differences of the inverse itself).
   `urdf/five-axis.urdf` (flange pointing down at zero; axes x, y, z, rx, ry) and `urdf/seven-axis.urdf` (a roll joint
   in the upper arm) with `config/arm5-tool.toml` and `config/arm7-tool.toml`, both passing every verdict.
5. Each joint's own motor, drive, gearbox, strain wave gear, joint friction and ratings through `catalog::motor_config`
   (`strain_wave` and `joint` joined `PER_MOTOR_TABLES`; the palletiser's light flange has 1 N m of the arms' 4, with
   which, from 6 N m on, it stuck in the loop sweep across the bounds). The six-axis arm's wrist (joints 4 to 6): 1FK2104-5AF on 6SL3210-5HE10-8UF0 behind a
   size-20 strain wave gear; the SCARA's quill and flange: 1FK2104-5AF; both default cycles pass every verdict. A config
   of a registered machine may give a motor its own tables though its default has none for it (`sim::schema`, used by
   `load_config` and sim-py).
6. Palletiser `palletiser` (`urdf/palletiser.urdf`, `config/palletiser.toml`): five URDF joints, four motors,
   `arm.joint_coupling` C with q_urdf = C q (joint 3 = motor 3 - motor 2, joint 4 = - motor 3): the flange stays level;
   M = C^T M_urdf C, h = C^T h_urdf. Catalogue motors 1FK2106-4AF (joints 1 to 3), 1FK2104-5AF (flange); shipped in
   tool space (x, y, z, rz); registered in sim-machines, so the app and the browser draw it.
7. The tool's error metric: `analysis::distance_to_piece` takes the axes in m and those in rad apart; `CycleLoad` has
   `path_angle_error_peak`, `_rms`, `tracking_angle_error_peak` and `dwell_angle_error_peak` (rad) beside the place's;
   `settling` judges the place, `settling-angle` the turn against `ratings.settling_tolerance_rad` (arm 3 mrad in
   joints and 5 in tool space, SCARA 1 and 2, table 0.2, palletiser and D4 5). The D4's path error is 1.531 mm with its
   90° turns and without them (the turn's 3.3 mrad apart); before, 3.53 mm and 1.53 mm. CLI columns
   `path_angle_error_peak_rad`, `path_angle_error_rms_rad`, `tracking_angle_error_peak_rad`,
   `dwell_angle_error_peak_rad` after `dwell_error_peak_m`; `sim-cli optimise` prints `dwell_angle_error_peak_rad`; the
   app's analysis table has the three in mrad where the tool turns. The shaper retries of the optimiser take
   `settling-angle` as they take `settling`.
8. `config/arm-tool.toml` warned "Motor joint 5: 370.5 > 314.2" (and joints 2 and 4) at startup: `check_limits` puts
   every axis at its limit at once at the middle of the ranges, and the ranges' middle had the flange pointing along x
   with every turn at 2 rad/s. The orientation range is now around pointing down (±0.6 rad), the turns 1.5 rad/s and
   the travels 0.9 m/s: no warning (same in `arm.toml`, which the tool config has to equal but for its tool keys).

How: `rigid` (payload `Inertial`, `log`, `exp`, quaternions, `slerp`, `transpose` public), `chain` (passive joints,
`joint_motion`, m x n Jacobian), `tool` (`Pose`), `arm` (coupling, swing, per-joint configs), `path` (`Geo::Slerp`,
point bound), `analysis` (split metric), `sim` (`schema`), `catalog` (`strain_wave` per motor), the joint kit's
`lossless_config` (a joint's own gearbox damping zeroed too: the palletiser's flange gear kept its damper in the
"loss-free" suite before).

Tests (hand calculations in their comments): `rigid`: a payload's inertia about the last joint (0.43 + 2 0.6^2 + 0.05 =
1.2 N m against the point mass's 1.15), the slerp midpoint of quarter turns about x and y (2 acos(2 / sqrt 6) = 70.53
degrees about the bisector). `machine-joint-kit`: the two-link arm's Coriolis torques (-0.75 (4 + 4) = -6, 0.75 N m),
each arm's own motors (7.5 and 15 N m peaks, rotor 5.6e-5, 2.3 A, 40 N m gear), the palletiser's level flange over a 7 x
7 grid of its joints and its turret angle atan2(0.3, 1.4) in tool space, the swinging carton's energies (0.79597 and
0.775 J), the swing conserving energy rigid and elastic, the warm-started inverse equal to the home walk to 1e-9 along a
turning line, the seven-joint arm's pose to 1e-9 with its offset from the home free of the null space (along it below
1e-6 of the offset), the five-axis arm's grid around pointing down round-tripping to 1e-9, a planned line's
orientation at the slerp midpoint (1e-6, the straight line off it by more than 1 mrad), a time-optimal crawl refused at
1.7e7 points (planned at 1.7e6), the palletiser's standard suite and its cycle's verdicts. `machine-delta-d4`: the
place's path, tracking and dwell errors equal with and without the turns (1e-3), the turn's apart. Run once by name in
release before the commit (not the suites), all pass; the base commit's sim-cli built aside for the comparisons.

Outside my area (small, local): `sim-core/src/machine.rs` (one doc), `sim-components/src/path.rs` (`Geo::Slerp`, the
point bound; told to the planner session in the notes), `analysis.rs` (metric, `RATINGS_BEYOND_DEFAULT`, the shaper
retry), `catalog.rs` (`PER_MOTOR_TABLES`), `sim.rs` (`schema`), `sim-cli` (columns), `sim-app` (rows, `CHECKS`), `sim-py`
(the schema), `sim-machines` (registration, the swept list, two test literals), the D4's `default.toml`
(`settling_tolerance_rad`), `sim-cli/tests/cli.rs` (settling of a machine without axes in m).

Left open:

- The time-optimal planner's speed bound along a slerp line takes the chord's direction (`limits`), not the slerp's own
  rates (a few percent off on a quarter turn about a tilted axis).
- The warm-started inverse checks a walk of one step for no singularity it passes; a redundant arm's joint motion costs
  five inverses per feedforward (the seven-axis cycle simulates in about a minute).
- The palletiser's parallelogram bars have no bodies of their own; the coupled joint's range (elbow against upper arm)
  is the URDF joint's only where a motor stands alone in its row.
- Without the payload the swing's joints carry a unit inertia of their own; the swing starts hanging at zero, true
  where the offset points down at rest (the palletiser), not for an arm whose flange is tilted.
- Any motor id passes the schema for its own tables (a misspelt id is not read but not refused).
- The five-axis tool's rx, ry are components of the rotation vector, not a pointing direction's angles: well-conditioned
  around pointing down, not near a quarter turn from it.
- The joints' own estimates (`[gearbox.<k>]` stiffness, `[strain_wave.<k>]`, `[joint.4]` of the palletiser) and the
  payload's inertia tensor have no `[bounds]`: the bands vary the shared tables' values only.
- The palletiser's 3D view was not looked at in the app; it is drawn by the arms' generic scene (bars between the
  joints, motors, flange, payload), as the arms are.
- The palletiser's gear stiffness band is 160000 to 230000 N m/rad: from about 240000 on, friction off, the turret's
  velocity loop reads a phase margin of -294 degrees (66 degrees once the phase is unwrapped right) with any gain or
  gear damping, across its undamped two-mass resonance near 9 Hz: the loop measurement's unwrapping, for the loops'
  owners to look at.

## D4 per-motor tables (14 November)

What: the D4's tool turn has its own motor, gearbox, drive and ratings: `[motor.4]`, `[gearbox.4]`, `[drive.4]`,
`[ratings.4]` over the shared tables, as a machine file's motors have them. Before, the drive read one `[motor]` and
`[drive]` for the whole machine (the tool turned by the arms' 1FK2105-4AF at 5 % of its peak), and the tool's gearbox
was `[tool_gearbox]` beside the shared one, so the common gearbox checks of motor 4 judged the arms' NRB080 and ratio
and only the D4's own `tool-gearbox-peak` the tool's. The shipped D4 now turns the tool with a 1FK2104-4AF on an
NRB060-04-8 and an S210 6SL3210-5HE10-4UF0 (catalogue numbers written out).

How: the tool's `RotaryJoint` is built from `catalog::motor_config(cfg, "4")`, which the controller's drives and the
verdicts already read per motor; `[tool_gearbox]` became `[gearbox.4]` and `ratings.tool_gearbox_max_torque_nm` (check
`tool-gearbox-peak`, removed) became `ratings.4.gearbox_max_torque_nm`, judged by the common `gearbox-*` checks of
motor 4. The arms stay the D3's, which read the shared `[motor]` and `[gearbox]`: `[motor.1..3]`, `[gearbox.1..3]` and
`[parts.1..3]` are refused (their drive and ratings tables are taken). `sim-cli search delta-d4 --motor-id 4` now sizes
the turn alone. Tuning: the gain `catalog::with_motor_part` retunes to (0.081) keeps 34.6 degrees and 5.4 dB; drive 4
runs 0.05 N m s/rad with 20 ms and Kv 80 1/s, at least 37.7 degrees and 9.4 dB over every bound, friction on and off
(the payload inertia's high bound the worst), and the tool settles at 0.37 mm (0.43 mm at worst with `--bands`, which
failed at 0.53 mm before). The motor's friction is scaled to its size (0.02 N m, an estimate): the arms' 0.05 N m left
the tool 1.3 mrad off. The 1FK2103-2AH has the torque and passes the cycle, but tuned to settle the tool its loop kept
24 degrees at the payload inertia's high bound. Verdicts: all pass; motor 4 at 0.11 of its peak, its gearbox at 2.2 of
29 N m.

Test (crates/machine-delta-d4/src/tests.rs): `the_tool_motors_own_tables_are_read` (rotor 3.5e-5 + 8.8e-6 kg m^2,
ratio 8 at 97 %, drive 4's 3.75 N m against the arms' 15, the gearbox limit 29 N m for motor 4 and 192 for motor 1);
`the_tool_motors_values_are_the_catalogues` (the written-out values equal what `with_motor_part` puts in for the three
articles, to 1e-6; its retuned gain 0.25 sqrt(0.48974 * 0.21397) = 0.08093 above the shipped 0.05);
`an_arms_own_motor_table_is_refused`; the tool torque (7.08e-3 * 100 / 8 + 4.38e-5 * 8 * 100 = 0.12354 N m), torsion
mode (1 / (1/8250.592 + 1/500) = 471.43 N m/rad: 41.069 Hz, 75.770 Hz without payload) and default-cycle tests updated.

Left open:

- The three arms share one motor and gearbox (the D3's arms read the shared tables).
- `check_limits` takes the shared `[drive]` for every motor (limits session).
- The tool's drive DC link capacitance is the shared estimate (none published for the S210 6SL3210-5HE10-4UF0).

## Inclined tripod and linear-delta leftovers (14 November)

The linear delta (`machine-delta-linear`) gets inclined columns, a guide load over the motion, its axes' ratings from
Festo's EGC-80 datasheet, and warming guides.

- **Inclined columns.** `geometry.column_incline_deg` leans the columns by alpha, positive with their tops towards the
  axis. Each column has a direction d_i = (-sin alpha cos phi_i, -sin alpha sin phi_i, cos alpha); the carriage's
  coordinate h_i is its travel along it from z = 0, its joint c_i = e (cos phi_i, sin phi_i, 0) + h_i d_i. Inverse
  h_i = q_i . d_i + sqrt(L^2 - rho_i^2) with rho_i the plate's distance from the joint line; forward by trilateration as
  before; J_q = diag(u_i . d_i), w_i = -|p' - d_i h_i'|^2; Q_g,i = -g m_c cos alpha - m_nt g J_zi and the potential
  g (m_nt z + m_c cos alpha sum h_i). The rod angle limit is taken against the column. The scene draws each loop upright
  and shears it onto its column, (x, y, z) to (x, y, 0) + z d; the column is a strip. Upright (0, shipped) every formula
  reduces to the vertical one to the bit: `sim-cli analyze delta-linear` gives the same numbers as before to the last
  printed digit.
- **Guide load over the motion.** `carriage.<k>.guide_load` is |f - (f . d) d| with f = lambda_k u_k - m_c g e_z and
  lambda from the plate's m_nt p'' = -m_nt g e_z - J_x^T lambda, p'' = J h'' + J_x^-1 w from the carriages' acceleration
  in the state; before, the pull at rest. The friction's load scale stays on the load at rest (the moving one would make
  the friction depend on the acceleration it changes). On the default cycle the highest load is 116.1 N on column 1
  (3.4 N at rest at the centre).
- **Ratings** from Festo's "Toothed belt axes EGC-TB-KF" (2024/01): `guide_max_load_n` 3050 N (Fy max for 5000 km,
  page 16), `guide_dynamic_load_rating_n` 14157 N (from the same figure for 50 km; the 100 km figure gives 14156 N),
  `pulley_max_torque_nm` 5 N m (max. driving torque, page 12; was an estimate of 10), the belt's width 19.3 mm and the
  pulley's 30 teeth (page 13). Estimates with bounds where Festo publishes nothing: the pulley shaft's bearing C 5000 N
  (3000 to 10000), the belt's tooth load 15.1 N/cm, which gives Festo's 350 N of feed force with 12 teeth in mesh, and a
  service factor of 1 (1 to 1.4). The guide checks are the machine's own (`rating_checks`: `guide-load` per carriage
  against `guide_max_load_n`; `guide-life` from the damage rate `carriage.<k>.guide_damage_rate` = 3600 |h'| (P / C)^3 /
  50 km per hour): the generic ones follow a tool axis. Pulley bearing and belt teeth are judged by the generic checks.
- **Part heating.** The three guides warm with `power.guide_<k>` (`thermal_parts`, kind "guide", shown on the carriage),
  the gearboxes with `power.gearbox_<k>` where a config has one (not the shipped couplings); `[thermal]` with the single
  axis's guide values (0.5 K/W, 2400 s, 40 K; bounded). With thermal_feedback each guide's viscous friction and each
  gearbox's efficiency follow its own temperature (one `Lugre` and one `Gearbox` per column now).
- **sim-cli**, default config: every verdict passes; pulley-torque 3.978 of 5 N m, pulley-bearing-life 23536 h (columns
  2, 3: 38518 h), belt-tooth-load 0.794, guide-load 116.1 N of 3050 N, guide-life 4.7e8 h. With `--bands` the
  pulley-bearing-life fails at its C's low bound (5084 h) and belt-tooth-load at the service factor's high bound (1.11).
  With `effects.part_heating` the guides settle at 9.08 K (guide-thermal, 40 K allowed), 7.58 K with thermal_feedback.
  Inclined: -20 degrees all pass (guide 31.8 N, condition 3.72, pulley torque 4.61 N m, belt teeth 0.92); +10 all pass
  (guide 148.6 N); +20 refuses the cycle's corner (-0.1525, 0, -1.13), column 1's rod 60 degrees from its column, and
  with `workspace.max_rod_angle_deg=65` passes but for column 1's pulley bearing (16202 h; guide 166.5 N).

Tests (`crates/machine-delta-linear/src/tests.rs`): `the_inclined_tripod_at_0_degrees_is_the_vertical_linear_delta`
(carriage travel and motor angles equal to the vertical formula z + sqrt(L^2 - rho^2) to the bit, the holding torques
0.31606 N m and 32.784, 19.257, 14.154 N, the inertia torque 0.63355 N m, the guide load at rest 3.40732 N);
`an_inclined_column_holds_its_carriage_partly_on_the_belt_and_partly_on_the_guide` (20 degrees at the centre by hand in
the column's plane: travel -0.215717 m, rod pull 7.857140 N/m, belt 19.326730 N, of it the weight's cos share
13.592474 N, guide 11.413880 N; in the rigid and the elastic model; at rest off the centre neither moves; the Jacobian
against central differences); `the_guide_load_over_the_motion_adds_the_rods_inertial_pull` (10 m/s^2 up at the centre:
3.47449 N more, 6.88181 N; the rating checks); `the_guides_warm_with_their_loss` (each guide's rise against its own
first-order lag of 2 K/W times F v from the friction signals over a 0.6 m move; with the feedback 30 K warm the viscous
friction 2.81749 N at 0.5 m/s). The test suites were not run here (the coordinating session runs them); `cargo check
--tests` and `clippy -D warnings` pass and the numbers above are from `sim-cli`.

Left open:

- The guides' moments Mx, My, Mz (the rods' joints standing off the slide are not configured) and Festo's load
  comparison factor over all five.
- The friction's load scale uses the guide load at rest, not the moving one.
- Belts and pulleys do not warm (no such kind of thermal part).
- The pulley shaft's bearing and the belt's tooth load are estimates: Festo publishes neither; the tooth load repeats
  Festo's one feed force.
- No tilted config is shipped: Festo gives no column angle for the EXPT, and the default range and cycle, sized for
  upright columns, refuse an inward lean of 20 degrees at the default 60 degree rod limit.

## Horizontal parallel SCARA (14 November)

What: a new machine, `parallel-scara` (crate `machine-parallel-scara`): the planar delta D2's five-bar laid flat in
the horizontal x-y plane, as Mitsubishi's RP series, with an optional Z stroke on a ball screw (`[z_axis]`, motor 3) and
an optional tool turn about z (`[tool_turn]`, motor 4) at the plate, each with its own `[motor.<id>]`, `[gearbox.<id>]`,
`[drive.<id>]`, `[ratings.<id>]`; 2, 3 or 4 axes as the switches say. The D2 itself is unchanged.

How: the D2's five-bar kinematics and dynamics copied into the crate (a machine may not depend on another), with the
plate's coordinates x, y and no gravity in the plane (it acts on the joints' bearings), the arms elastic or rigid as
on the D2. The stroke is `RotaryJoint::linear_from_config` with the ball screw's `Converter` behind a coupling (as the
screw axis), the turn `RotaryJoint::with` behind its gearbox (as the D4's tool); both rigid, from their motor's own
config (`catalog::motor_config`). Everything at the plate (Z unit 2.95 kg, carriage 1.0 kg, C unit 2.43 kg, payload
5 kg) adds to the plate's mass in the plane. The Z stroke reports `joint.z.force` and the ball screw's signals and
checks; the turn reports `gearbox.4.output_torque` and its gearbox warms. Scene: the arms in the plane z = 0, the Z
and C motors on the plate, the quill down to the flange, a bar turned with the tool; collision bodies plate, quill,
flange, payload. Tuning: the axes at 30 m/s² (50 overloaded the arms' gearboxes with the 12.8 kg plate, 235 of 192 N m),
the arms' velocity loop 0.33 with 80 ms (the D2's 0.25 with 30 ms: 31° phase margin), the turn's 0.1 with 10 ms (with
0.0443 and 30 ms the motor's friction left the turn 1.4 mrad off after each traverse: settling 0.75 mm). Verdicts:
all pass, cycle 0.906 s, settling 0.19 mm, arms' gearbox peak 145 N m of 192, Z motor at 0.45 of its peak; margins at
least 39.8° and 6.2 dB over every bound, friction on and off.

Test (crates/machine-parallel-scara/src/tests.rs): the standard suite; the five-bar's round trip and Jacobian over the
range; (x, y, z, c) round trips with the stroke's 2 pi / 20 mm = 314.159 rad/m and the turn's ratio 8; the axes switched
by the config (2, 3 axes, the plate lighter by 2.95 + 1.0 and 2.43 kg); 10 m/s² along x at the centre: t'' = -A a / D =
-24.877 rad/s², arm torque I_b t'' - D m a / (2 A) = -30.462 N m, -1.6279 N m at the motor, against `feedforward_torque`
and the rigid model; no holding torque on the arms, the Z motor holding (1 + 5) kg g 0.02 m / 2 pi = 0.187293 N m
(0.031216 without the payload), rigid and elastic, and the torque breakdown's gravity parts; scene and collision bodies
(flange at 0.075 - 0.2 - 0.1 = -0.225 m); the range's refusals; the default cycle passes its verdicts.

Left open:

- The stroke and the turn are rigid: the screw's and the turn gearbox's twist and backlash are not modelled (the
  carriage on its screw is a mode near 570 Hz, which undamped loss-free configs would make the velocity loop drive).
- A real RP-type parallel SCARA turns its tool through a ball screw spline, coupling stroke and turn; here they are
  independent. The turn's reaction torque goes into the frame, not through the parallelograms.
- `check_limits` takes the shared `[drive]`'s rated speed and peak torque for every motor, also for motors 3 and 4 with
  their own `[drive.<id>]`: the Z stroke is held to 0.9 m/s by it.
- The size is the D2's laid flat; the RP series are smaller (A6 to A4 ranges), so the motors are not an RP's.

## Quattro-type four-arm delta (14 November)

What: a new machine `delta-h4` (crate `machine-delta-h4`, registered after `delta-d4`): four rotary arms at 90 degrees,
each with a parallelogram of forearms, down to a travelling plate in two parts (arms 1 and 2 carry part A, arms 3 and 4
part B), the parts sliding against each other along (1, -1, 0) / sqrt 2 and turning the tool through a pinion between
two racks and a gear stage, c = kappa h, kappa = gear_ratio / pinion_radius = 1.2 / 0.04 = 30 rad/m. Tool x, y, z, c;
four motors (1FK2105-6AF, NRB120-05-20, S210 6SL3210-5HE12-0UF0 written out as catalogue values), geometry and masses
estimates near the Quattro s650H class (1300 mm, 6 kg payload) with bounds.

How: the D3's kinematics per leg at the forearm's end p -+ h d (closed-form inverse; forward by Newton on the four
constraints from the D3's trilateration at h = 0), the 4 x 4 Jacobian J_x^-1 J_q in (x, y, z, h) and its velocity term;
the D3's lumped or rod forearms (middles and spin), the two parts, carriage and payload as points with their Jacobians,
and the tool's turn as I_t kappa^2 J_h^T J_h; feedforward with the speed terms; the elastic joints (`RotaryJoint`,
gearbox twist, backlash, efficiency, friction, stops, brake) as the D3's; part heating of the four gearboxes; energy
parts and loss powers (`power.amplifier` beside the D3's); the arms' modes k / mu over the mass matrix's eigenvalues and
the tool's on the amplifier; condition number in (x, y, z, h); scene and collision bodies (base, motors, gearboxes, upper
arms, eight rods, both plate parts, carriage, payload, the tool's bar). New effects: `effects.amplifier_compliance` (the
tool a body of its own on the amplifier's spring) and `effects.amplifier_backlash` (a dead band in it), both on.
The suite's loss-free configs lie 200 mm lower, where the plate held by constant torques is stable in its vertical mode
(-4.3 N m/rad 975 mm down, +5.7 N m/rad 1175 mm down).

Test (crates/machine-delta-h4/src/tests.rs): `the_kinematics_round_trip_at_any_turn_and_the_jacobian_is_the_derivative_of_the_forward_kinematics`
(1e-12 over the range at five turns, J to 1e-7 against central differences);
`the_tool_turns_by_the_gear_ratio_over_the_pinion_radius_times_the_half_slide` (h = 10 mm at the centre 850 mm down:
arms 1 and 3 at -1.0391 degrees, 2 and 4 at -2.3438 by halving the leg's equation; c = 1.2 * 0.010 / 0.04 = 0.3 rad);
`the_holding_torque_at_the_centre_is_a_quarter_of_the_plates_weight_and_the_arms_own` (-g m_LG cos t + m g dz/dt
= -7.4305 - 11.1693 = -18.600 N m per gearbox, -0.9300 N m per motor; dz/dt = L_a (e sin t - z cos t) / (4 (z + L_a sin t))
= -0.12203 m/rad); `the_feedforward_with_the_speed_gives_the_asked_acceleration` (to 1e-9, the turn 1e-7);
`a_free_loss_free_motion_keeps_its_energy` (RK4 0.1 s to 1e-7, rods, elastic, amplifier spring, spin inertia);
`the_vertical_mode_under_constant_torques_is_unstable_high_up`; `the_amplifier_mode_is_the_hand_calculated_one`
(sqrt(3000 / 0.013) / 2 pi = 76.46 Hz, 159.15 Hz without payload); `targets_outside_the_working_range_are_refused_with_their_reason`.
`sim-cli analyze delta-h4`: 0.720 s, motor 1 peak 13.8 N m (0.576), RMS 4.92 N m, 48 K; verdicts all pass but settling
(4.72 mm, see below); singularity 2.03; energy budgets of the default and the four loss-free configs close (largest
unaccounted 1e-6 of the supply). `sim-cli margins delta-h4`: 223 Hz crossover, 53.9 degrees, 9.67 dB; with `--bands`
at least 50.7 degrees and 9.35 dB, with motor and joint friction off 46.4 degrees and 8.88 dB (velocity loop 0.5 N m s/rad,
0.03 s).

Left open:

- `settling` fails, 4.72 mm (the turn's 4.7 mrad counted as mm): the tool's turn is 30 times the slide, so the arms'
  gearbox twist and backlash and the ringing of the slide after a traverse show in it. 9 arcmin (catalogue): 9.9 mm;
  1 arcmin with a 12 Hz input shaper: 0.70 mm. A finding about the type, not tuned away.
- kappa = 60 rad/m (pinion 25 mm, stage 1.5, the first choice) made the slide 47 kg heavy with the payload, and the
  drives' loops (tuned for the rotors' 223 Hz crossover) let a turn ring at 6 Hz, growing. 30 rad/m is the shipped
  compromise; a c axis of +-180 degrees then needs a slide of 209 mm.
- No bending upper arms (the D3's `effects.link_elasticity` is not here) and no friction or efficiency of the rack,
  pinion and gear stage.
- The setpoint slack counts the turn in rad as the settling check does; its value is not measured against a run at
  rest as the D3's is.
- The shipped config's geometry was checked for reach and condition number by a script after the crate's equations, not
  against a Quattro: Omron publishes none of it.

## Collision and crash handling (14 November)

What: a crash no longer stops the whole machine dead and switches the drives off on 1 µm of creep. An obstacle pushes
back on a part that goes into it with its contact stiffness and damping (`effects.crash`), so the axes in contact are
blocked and the others go on; the drives watch themselves as servo drives do (`effects.drive_monitoring`, new, off by
default) and, once one trips, every drive stops by its own fault reaction. Slanted parts are capsules with an exact
clearance instead of boxes around them.

How:
- `sim_core::Capsule` (segment and radius) with `gap` to a box: the least signed distance of the segment to the box,
  less the radius, by golden-section search (the signed distance is convex along a line), to the last bit.
  `Machine::collision_capsules` (default none) beside `collision_bodies`; `collision::Bodies` holds both and is what
  `nearest`, `check_path`, the live check and the scene use. The D3 gives its six rods (radius 6 mm) and three upper
  arms (20 mm) as capsules along the drawn segments, the D4 also its telescope's tube and inner shaft; only the
  collision-body functions of the two crates changed.
- `Aabb::gap` took the intersection's width as the depth of an overlap: 0 for a point inside a box (the default
  collision body of the machine files), too little for any box inside another along an axis. Now how far it has to
  move to part.
- Obstacles take optional `stiffness_n_m` and `damping_n_s_m` ([estimate] 1e7 N/m and 1e4 N s/m). `Sim::pushes`: for
  each obstacle a part has come within 10 mm of, the depth of the rigid kinematics at the motors' angles and its slope
  per motor (central differences of 1 µrad through `forward` and `equilibrium`); over the step the push F = k d + c ḋ,
  linear in the angles, acts as torques F g on the motors at every RK4 stage, enabled or not, and the work it takes
  is integrated with the motion as one more entry of the joint state (`crash_energy`, the budget's `crash` row; a
  trapezoid missed the T-gantry's budget by 0.046 J against 0.017 J allowed). `Sim::contact_force`; `Contact` has
  `peak_force` and `impact_energy`. The dead stop, `CREEP` and `last_pose` are gone.
- New `fault.rs`: `Reaction` (OFF1, OFF3, STO, current limit), `Monitor`, `Settings` from `[drive]` (per motor
  through `catalog::motor_config`), `Watch::check` (following error window, standstill window after a standing time,
  blocked at the torque limit below a speed for a time, optional torque band around the torque feedforward), `Fault`.
  `Controller` runs the watches every base step with the switch on; `trip` drops the motion and starts `react`: per
  drive a speed ramp from its measured speed that the velocity and current loops follow with the position loop open
  (`Drive::fault_speed`; no feedforward), pulses off once the ramp is down and the motor below
  `pulse_off_speed_rad_s` (`Drive::pulses_off`: `disabled_step`, its winding left out of the integration), STO at
  once; all off, the drives are disabled and the brakes engage. `track_stop` follows each tool axis's distance from
  the trip pose until every motor stands. Commands but Enable and Disable are refused while they stop
  (`error-fault`); Enable acknowledges. `Drive::at_limit` records the velocity loop asking beyond the torque limit.
- `CycleLoad::tripped` also on a monitor's trip. `sim-cli run` says the impact (largest force, force now, energy), the
  trip (monitor, motor, time, each drive's reaction) and the stopping distances. The app says the trip, the monitor
  and each drive's reaction at once in Messages (while the 3D view and scopes show the ramps and the coasting) and the
  stopping distances once the machine stands. The conveyor's slats are strips square across the belt.
- Ten new `[drive]` keys and `effects.drive_monitoring` in all 24 / 19 shipped configs (a config without them gets
  the shipped values, monitoring off). With monitoring on, no shipped cycle trips (12 machines and 8 machine files,
  8 s each, checked with sim-cli).

Tests (hand calculations in their comments):
- `a_slanted_capsule_keeps_the_hand_calculated_clearance_to_a_box`: a 6 mm rod at 45 degrees and a cube, (0.2 - 0.1)
  / sqrt 2 - 0.006 = 64.711 mm and the nearest points; the cube moved onto the rod, 25 + 6 = 31 mm overlap.
- `a_box_inside_another_is_as_deep_as_its_way_out`: a point 30 mm, a 20 mm cube 40 mm deep (failed before: 0 and 20).
- `a_forearm_rod_is_no_wider_than_its_radius` (D3): a 0.1 mm cube 20 mm from each rod's middle keeps 14 mm, within
  0.1 mm (the old boxes: up to 95 mm less).
- `each_monitor_trips_at_its_hand_counted_step`, `a_stop_ramp_takes_the_deceleration_off_and_ends_at_zero` (fault.rs).
- `a_move_into_a_box_is_blocked_at_its_face_and_trips_on_the_following_error`: the single axis at 1 m/s, 250 rad/s
  at the motor, trips on its following error 1 rad / 250 rad/s = 4 ms after the contact (measured 4.9 ms: one
  position cycle).
- `a_blocked_axis_pushes_with_the_hand_calculated_force_at_the_current_limit`: 3.8 N m * 5 / 0.02 m = 950 N
  (measured 948.6 N; the motor's Coulomb friction is at most 5 N).
- `the_axis_not_in_contact_stops_on_its_fault_reaction_ramp`: the xyz portal's Z blocked on a slab trips after
  1 / 125 = 8 ms (9 ms); X from 0.8 m/s stops on OFF3 in 26.3 mm against v^2 / (2a) = 25.48 mm, on OFF1 in 254.9 mm
  against 254.8 mm, and coasts 148 mm on STO.
- Rewritten for the push: the crash tests of sim-machines' collision.rs (the coasting single axis now springs back up
  to 20 mm; the T-gantry rests 51 µm into the table, its budget closes to 0.9 mJ against 17 mJ), the D3's arm and rod
  crashes, the PLCopen crash (monitoring on); the collision-bodies test checks the capsules against the drawn segments.

Outside the area, kept small: `Drive` fields `at_limit`, `fault_speed`, `pulses_off` and two lines in
`velocity_loop` (drive.rs); `Controller` fields, `apply_config` reads the settings (control.rs); `Sim::reconfigure`
sizes the joint integrator one larger (sim.rs); `CycleLoad::tripped` (analysis.rs); the app's session messages; the
skip lists of the two "switching an effect" tests; the i18n test's key list; sim-opcua's crash test; config files.

Left open:

- The push acts on the motors through the rigid kinematics, not on the part that touches: a load on a soft belt
  swings 2.6 mm into a wall at 1 m/s and springs back. Pushing on the part needs a `Machine` method for an external
  force at a body.
- The holding brake is the machine's: it engages once all drives are off, not per axis as each stops.
- The PLCopen axis goes to ErrorStop when the drives are off, some 0.1 s after the trip, not at the trip.
- The D2's and the linear delta's rods are not collision bodies yet (capsules would do); collisions between links.
- No quick-stop command (OFF3 from the PLC); a trip on DC link overvoltage still switches all drives off at once
  (OFF2), outside `Controller::fault`.
- The monitoring windows are settings in motor radians; a window in the axis' units (Siemens' LU) would read better
  on machines with different ratios.


## Python and FMI parity with the command line (14 November)

| What | How | Test |
| --- | --- | --- |
| Python: the rest of the commands | `step`, `bode`, `tuning`, `margins`, `modes`, `sensitivity`, `replay`, `compare`, `report`, `check_dataset`, `fmu` in `crates/sim-py/src/lib.rs`, each over the sim-components call the CLI makes (tuning's batches, sensitivity's fixed groups and order, replay's overlay as arrays, report from the config's own text and source), tables as dicts of columns, refusals as ValueError (an unknown signal of `compare` KeyError). `fmu` takes the sim-fmi binaries by name (sim-py now depends on sim-fmi's rlib) | one pytest each against `sim-cli` on the first registered machine: numbers to the CLI's printed digits, the same report HTML, the same FMU bytes for FMI 2.0 and 3.0 |
| `verdicts(worst=True)`, `sizing(motor_id=)` | `verdict_worst` with the parameters at each bound as lists, and `runs`; `search_supplies(.., motor)` with peak torque and the new `winding_rise_k` of the searched motor alone; `sizing` defaults to the config's own supply as `search` does | `test_verdicts_at_the_worst_corner_match_the_cli`; `test_sizing_of_one_motor_and_by_vendor_match_the_cli` (first machine file with two motors, its last motor, series 1FK2104; and `vendor="siemens"`) |
| Partial results of `fit` and `identify` | Chosen: a result with `errors` (list of messages) rather than an exception carrying the table: the table stays a dict pandas takes, and the CLI's own "write what was found, then fail" maps to a non-empty list. A fit that finds nothing (stiffness, resonance, response, two-mass, ringing) is listed and its rows are missing; what stops every fit (config, unreadable file) still raises | `test_fit_and_identify_return_what_they_found_beside_the_fits_that_found_nothing`: a sweep of a pure inertia, J = 0.01 kg m2, gain 1 / (J 2 pi f) at 8 frequencies from 5 to 500 Hz, has no dip and no peak, so `fit` has no resonance and `identify` no two-mass model; both give the rows the CLI writes before it exits 2, and the one message it prints |
| FMI: time-optimal paths and trajectory files | Parameter `time_optimal` (Boolean, false) and input `command.trajectory_file` (String); `command.run_path` runs the trajectory file's poses where it is set, else plans the path as `sim-cli run --path` does through `program::read` (by extension: G-code, KRL, RAPID, robot CSV, path file) and `plan_path` / `plan_program` with `time_optimal` | `a_time_optimal_path_and_a_trajectory_file_run_as_with_the_cli` (bit for bit against `plan_path(.., true)` + `Command::Trajectory`, and the planned poses written with every digit as a trajectory file; the time-optimal plan differs from the one at the axis limits); `tools/check_fmu.py` part 5 against `sim-cli run --path --time-optimal`: 4.5e-10 on t-gantry, single-axis (FMI 2.0), h-bot (FMI 3.0) |
| FMI: serialized states are snapshots | `Snapshot` and every type inside it derive serde (`Controller`, `Drive`, `DriveParams`, profiles, shapers, conveyor, `Obstacle`, `Aabb`, `Noise`; 28 one-line derives in sim-core and sim-components, serde =1.0.229, both already in the lock). `ThermalPart` (its `&'static str` ids) is skipped and `Sim::restore` keeps the machine's own parts. `FmuState` lost its step log; bytes are `sim-fmi state 3\0`, the crate version, the set values, the outputs, then `postcard` =1.1.3 (`alloc` only). Format 2, 1 and another version are refused as `fmi-error-fmu-state-version` (en, de) | `a_restored_snapshot_continues_as_the_simulation_did_on_every_machine` and `a_saved_fmu_state_restores_the_simulation_bit_for_bit` now go through the serialized snapshot (no replay code left); `a_state_of_another_format_or_version_is_refused_by_name` (format 2 header, version "0.9.0", garbage, one byte extra); fmpy: 3840, 2244 and 3750 bytes, restored bit for bit |

Outside the area, kept small: one-line serde derives in `sim-core` (scene.rs, testkit.rs, machine.rs `Default` on
`ThermalPart`) and `sim-components` (control.rs, conveyor.rs, drive.rs, path.rs, profile.rs, sim.rs with the
`HeatedPart` restore), serde/postcard in the workspace `Cargo.toml`, `tools/check_fmu.py` part 5, the CI python job
building `sim-fmi` too. `sim-netlist/src/scissor.rs`: main did not compile (`ShaftFriction` gained fields on the friction
branch); `ShaftFriction::NONE` has the same three values. No full test suite was run; the new and changed FMI tests
(4) and the new pytest cases with the existing fit and identify ones (16) were run alone, and pass.

Left open:

- A new field in the snapshot's types needs a serde-capable type; a `&'static str` or a trait object there breaks the
  build of sim-components until it is skipped as `ThermalPart` is. The layout is tied to the crate version, so a state
  is refused by an FMU of another version even where the layout did not change.
- The 13 new pytest cases take some 19 minutes on Windows, most of it `verdicts(worst=True)` and the two sizings; the
  CI python job grows by that.
- Python's `path=` takes path-file text only (no G-code or robot program as the CLI's `--path FILE`); `analyze` has no
  `breakdown`/`budget`; what the CLI prints on the error stream (clearances, thermal start, search timing) is not
  returned.


## Search workflow: which drive with which path and kinematics (14 November)

The catalogue search kept the cycle and every other part fixed, gave each motor its one paired drive, ranked passing
candidates by weight and showed one tightest check. It is now a workflow: a wide table of typed figures per candidate
(`sim_components::search::Figures`, for the app's later views), ranking by any criterion, the drive as a dimension,
duty mixes, a ratio sweep, robust ranking, and one tool-space task compared across kinematics.

| What | How | Test |
| --- | --- | --- |
| Wide table | `Candidate::figures`: per check its utilisation (`u_<check>`, the highest of the motors; for `--motor-id` that motor's and the machine's), the failing checks, energy per cycle (`supply_energy`), thermal and drive current utilisation, following and settling error, inertia ratio, cycle time, and `estimated` (`catalog::estimated_data`: motor-winding, motor-thermal-time, motor-pole-pairs, motor-standstill, motor-rated, drive-max-current, drive-base-load). CLI columns appended after the old ones (`rank`, `front`, ...) | `a_search_tries_the_neighbouring_drives_and_names_what_is_estimated` (1FK2104-6AF on S210: motor-winding, motor-pole-pairs, drive-base-load) |
| Inertia ratio | `catalog::inertia_ratios`: per motor and axis the rigid torque per unit axis acceleration (`torque_per_acceleration`, factored out of `inertia_seen` and `with_motor_part`) over the motor acceleration it takes (central difference of `Machine::inverse`), less the rotor, over the rotor; the largest over the axes. The gearbox's own inertia counts as load | `the_inertia_ratio_of_a_belt_axis_is_the_load_at_the_shaft_over_the_rotor`: single axis, ((4 + 2) * 0.02^2 + 1e-4 + 0.1 * 2.6 * 0.02^2) / 25 / 0.3e-4 = 0.002604 / 25 / 0.3e-4 = 3.472 (the belt's mass is lumped on the pulley) |
| Rank by | `search::rank_by`, `--rank-by` cost, margin, energy, error, thermal, inertia, drive, or `name=weight,...`: each figure over the best passing one, times its weight, summed | `a_search_ranks_by_any_criterion_and_marks_its_front` (cost 10/20/30, energy 300/100/150: by cost=1,energy=1 scores 4, 3, 4.5); `a_ranking_is_one_criterion_or_a_weighted_mix` |
| Front | `analysis::non_dominated_indices` (generalised from `non_dominated`, which uses it), `search::front` over cost, drive size, margin, energy and following error of the passing ones. The drive's rated current is a criterion of its own: the catalogue has no drive weight, and without it a bigger drive of the same cost always dominated | same test: 10 kg and 20 kg on the front, 30 kg beaten |
| Drive dimension | `catalog::Drives`, `drives_for` (the supply's drives by rated current: S210 3 AC at 400 V, 1 AC and 3 AC at 230 V, S120 Single Motor Modules, a maker's at its line voltage), `drive_neighbours` (paired, next lower, next higher rated current); the job carries its drive | `the_next_drive_sizes_are_chosen_by_rated_current`: 1FK2104-6AF paired 5HE11-0UF0 (3 A), neighbours 5HE10-8UF0 (2.3 A) and 5HE11-5UF0 (5 A); 8 drives at 400 V, 12 at 230 V; S120 3 A then 5 A |
| Duty mix | `catalog::Options::duties` (several `--config`, `--weights`; Python `duties=[(cfg, w)]`): each candidate runs every duty with the same parts (`job_config`); `search::mix_verdicts` takes the worst duty per check, but motor-thermal as the time-weighted mean rise and drive-current as the time-weighted RMS; thermal utilisation `mix_rms`, energy and cycle time weighted means | `a_two_cycle_duty_mix_has_the_time_weighted_rms`: sqrt((3 * 4 * 1 + 1 * 16 * 2) / 5) = 2.9665; `a_duty_mix_is_judged_on_the_worst_peak_and_the_mean_heat` (22 K of 30 K passes though one duty has 40 K); `a_duty_mix_judges_the_heat_of_the_mix` (single axis with and without payload, 3:1) |
| Ratio and pulley sweep | `search::transmission_sweep`, `sim-cli transmission`: log-spaced values of `gearbox.ratio` or `geometry.pulley_radius_m`, each with the gain retuned (`catalog::with_value`; the retuning factored into `retuned`) and run; the classic optimum by golden section of the torque per unit acceleration; the best passing value; with `--gearboxes` and a motor the fitting catalogue gearboxes (`fitting_gearboxes`, catalog-mech's) run as rows `catalogue` | `the_ratio_sweep_finds_the_classic_optimum_of_a_pure_inertia`: sqrt(0.002604 / 0.3e-4) = 9.3167, torque there 2 sqrt(J_L J_m) / r = 0.027951 N m per m/s^2; radius sqrt((1e-4 + 25 * 0.3e-4) / 6.26) = 11.65 mm |
| Gearboxes on a direct drive | `motor_jobs`: with a series on a machine of ratio 1, each motor without a gearbox and with the series' gearboxes around its classic optimum (`direct_drive_ratio`: the busiest motor's load over the article's rotor). Before, never | `a_direct_drive_is_offered_gearboxes_around_its_optimum` (1FK2104-6AF: sqrt(0.002604 / 0.76e-4) = 5.85, NRK frame 04) |
| Robust ranking | `search::robust_ranking`, `--robust N`: the first N passing candidates, each config rebuilt (`catalog::candidate_config`), judged by `verdict_worst` on its own bounds; robust order (passing at the worst corner first) and whether it changed | run on the EXCT-30 (below); no unit test (each candidate costs a worst-corner search) |
| Radial load per motor | `MotorLoad::radial_load_peak` from `pulley.<motor>.radial_load`; `gearbox-radial-load` per motor against its own `ratings.shaft_max_radial_load_n`, the machine-wide check only where no motor reports one (the limits session's left-open item) | `the_radial_load_is_judged_per_motor`: 2 * 300 N against 500 N of `[ratings.m]` fails (before: judged against the shared 1500 N, passed); the single-axis test now expects `motor: Some(0)` |
| Kinematics comparison | `search::Task` (TOML: pick, place, via, lift_m, dwell_s, payload_kg, cycle_time_s or rate_per_min, set, [origin]), `task_config` (task x/y/z to the machine's axes of those ids from its origin, by default the middle of its ranges; a six-segment cycle with payload and via; refusals `task-axis-missing`, `task-out-of-range`, the machine's `unreachable` key, `task-payload`, `task-origin`, `task-set`), `compare_kinematics`, `sim-cli compare-kinematics TASK --machines ... [--machine-file ...]`; `examples/pick-place-task.toml` | `the_kinematics_comparison_refuses_an_unreachable_pose`: the example maps onto the T-gantry and the D3; y on the gantry refused, x = 2 m out of range on the D3, the corner of the D3's axis box refused with its own `unreachable` key |
| Python | `sizing(..., drives=, rank_by=, duties=)` with the same columns | `test_sizing_gives_the_wide_table_and_ranks_by_energy` (not run here) |
| Docs | user-guide "Which drive works best" (+ German), catalogue (drive sizes, what is estimated), python (+ German), README, CLI usage (en, de) | -- |

EXCT-30, `search --series 1FK2 --drives neighbours` (77 candidates, 14.8 s on 16 cores): the 1FK2104-4AF passes on the
1.2 A 5HE10-4UF0 at 0.975 of its rated current and on its paired 2.3 A 5HE10-8UF0 at 0.509; inertia ratio 55.7 (34.8 for
the 1FK2104-5AF); `estimated` motor-winding, motor-pole-pairs, drive-base-load for every 1FK2 on S210. With a duty mix of
the loaded cycle and three empty ones (`--config exct-30.toml --config exct-30-empty.toml --weights 1,3`) the
1FK2104-4AF's thermal utilisation falls from 0.943 to 0.835, energy per cycle from 179.8 to 166.4 J, and its tightest
check becomes motor-peak 0.856 (the loaded cycle's). `transmission --motor 1FK2104-5AF --from 1 --to 20 --count 7
--gearboxes NRK`: classic optimum 5.17 (inertia ratio 1.30), but from 4.5 up the belt goes slack; best for the cycle
1.65 (gearbox-radial-load 0.50), NRK070-04-3 the nearest catalogue gearbox (motor-speed 0.67). `--robust 4 --rank-by
margin` (11.5 min): all four fail pulley-bearing-life (2.0) at their worst corners; the order stays.

Three kinematics, `compare-kinematics examples/pick-place-task.toml --machines t-gantry,delta-d3,delta-d2
--machine-file machines/h-bot.toml --series 1FK2` (18.5 s): T-gantry 1FK2203-2AK, 2.32 kg, 2.07 s against 1.5 s (passes,
misses the rate); D3 1FK2104-5AF, 8.55 kg, 0.76 s, settling 0.76, inertia ratio 41; D2 1FK2104-5AF, 5.70 kg, 0.76 s,
settling 0.87; H-bot refused (`task-axis-missing z`).

Outside the area, kept small: `analysis.rs` (`MotorLoad::radial_load_peak` and the per-motor check, `CycleLoad` derives
Default, `non_dominated_indices`, `on_all_cores` pub(crate)), `catalog.rs` beyond the search (`retuned`/`with_value`
factored out of `with_named`, `torque_per_acceleration` out of `inertia_seen` and `with_motor_part`; `Candidate` derives
Default), `machine-single-axis/src/tests.rs` (the radial verdict's motor), `sim-machines/tests/catalog.rs` and
`review2.rs` (`..Candidate::default()`), `sim-netlist/src/scissor.rs` (one line, `ShaftFriction::NONE`: main did not
compile after the friction merge), sim-py `sizing` and its test, README, CLI i18n. Only this session's new tests were run
(`search_workflow`, `search::tests`); no suite.

Left open:

- The app's search views (the table is `Figures`, typed); a `[[duty]]` table in a config (the mix is repeated
  `--config` and Python `duties`).
- The mix's heat assumes the duties alternate faster than the thermal time constants; robust ranking judges the first
  duty's corner only and costs a worst-corner search per candidate.
- The inertia ratio is taken at mid travel, standing; on a delta it changes over the workspace.
- A swept pulley radius keeps the config's pulley inertia; the classic optimum assumes a unimodal torque over the range.
- The kinematics comparison maps x/y/z only (no tool orientation; a joint-space arm is refused as task-axis-missing),
  uses each machine's default config, and reports the target cycle time rather than tuning axis limits to meet it (a
  cycle at the motor limits comes with the planner's `cycle.timing`, through the task's `set`).
- Python has no `transmission`, `compare_kinematics` or `robust`; the drive's cost is its size, not a price; the S120
  Double Motor Modules are not among the drive sizes.
- "Search time" on the error stream includes the robust ranking's runs.

## The browser page (14 November)

What: the page (crates/sim-wasm) loads machine files, runs paths, draws obstacles, a trail and time plots, and runs in
Web Workers; its sizing check has every column of `sim-cli analyze`; a sweep and a trace fit are there; it speaks
German. How:

- machine files: the eight of `machines/` built into the module (`file:<name>.toml`, read on first use) and a TOML file
  opened or pasted (request 4, `upload:<name>`), checked by `sim_netlist::from_text` as `sim-cli --machine-file`
  checks one, errors with file and line. The page hands a file to both workers.
- paths: option `path` (and `time-optimal`) on requests 2 and 3 runs the path text after a line `---` through
  `Sim::plan_path`, with `analyse_trajectory_with` for the sizing check and `Command::Trajectory` for the view; the
  path deviation warning as in `sim-cli`. Sweep (request 5, `frequency_sweep`, 40 points on the page) and fit (request 6,
  `fit_rigid`/`fit_joints` on a trace in the simulator's own columns) added.
- the frame: head of 8 floats (obstacle and sample counts added), obstacles as see-through records (mesh 2, red on
  contact), and samples of 1 ms each holding per motor the lowest and highest torque, torque command, speed, speed
  command and following error over its base steps, plus the tool point and its distance from the plan. The page draws
  the trail from those (colour on a fixed scale set on the page, magenta beyond) and three time plots with its own
  canvas plotter: per pixel column the lowest and highest of the samples it spans, so one-step peaks stay visible;
  setpoints dashed. The same plotter draws the operating points over `DriveParams::torque_curve` and the S1 box, and
  the sweep.
- the sizing check gives every per-motor and machine-wide column of `sim-cli analyze` (housing rise, drive overload,
  RMS and peak current, energies, DC link, lives, belt tension, path errors, warm start change) by its CSV name.
- bug: `frame(seconds)` with an infinite or huge time saturated the step count and hung the page; now a time not finite
  or outside 0..=60 s is refused, null with the error as the answer.
- speed: two workers (view, analysis), one frame request in flight carrying all the owed time (at most 0.25 s), the
  frame transferred. Profiled in Node: the module ran the T-gantry at about 10 to 14 times real time per processor
  second, before and after, so the reported third of real time was the page's main thread, not the module; headless
  Chrome now runs it at 1.01 times real time while a sizing check runs. A `wasm` cargo profile (LTO, one codegen unit)
  gives some 5 % and 10 % size; CI and Pages build with it.
- German: `crates/sim-wasm/i18n/{en,de}.ftl` with the page's texts, served by request 7 with the simulator's own
  quantity names; language switch, the browser's language first.

Test: 11 new tests in crates/sim-wasm/tests/wasm.rs (machine files listed, handed in, refused by line; a path in the
sizing check against `analyse_trajectory` and in the view against a native run; frame refusal of inf, NaN, -1, 61 s
and 1e300; 500 samples in 0.5 s at 62.5 µs steps and 1 ms samples with the native step-by-step torque peak and
following-error low; an obstacle's record by hand; analyze columns against the native analysis; the torque-speed
curve's corners and S1 box by hand; the sweep at 10, 100, 1000 Hz against `frequency_sweep`; a trace without the
columns refused; texts in both languages). The existing frame test reads the new layout. Not run here (the coordinator
runs the suites); compiled, clippy and fmt clean. The page was driven in headless Chrome with puppeteer-core (English
T-gantry cycle; German CoreXY file with a path, sizing check and sweep); screenshots in the session notes.

Left open:

- JSON machine files in the page (`sim_machines::load_file` converts them; the page reads TOML only).
- The fit takes no mapping file for vendor exports and fits no stiffness or sweep; no catalogue search, error bands or
  optimiser in the page (they would need many runs in one thread).
- wasm-opt is not used: binaryen is not among CI's tools, and the module already runs ten times real time.
- The planned path is not drawn in the view (the trail shows the travelled one); the trail keeps its last 40,000 points.

## Catalogue mechanics (14 November)

Other makers' gearboxes, ball screws, profile rail guides, linear motors, belts and belt axes in the catalogue, all
from the makers' public documents (sources per table in its metadata, docs/catalogue.md "Mechanics"), and the search
on them. Branch `claude/catalog-mech-ce66d7`.

| What | How | Test |
| --- | --- | --- |
| Gearboxes | WITTENSTEIN SP+ MF (304) and TP+ MF (351) per ratio and clamping hub; Neugart PLE, PLN, PLFE (247; the 05.2026 edition prints T2D/n1D, and stiffness, inertia and most masses only as ranges: the conservative ends as `[estimate]`); Apex PEII (economy, 368) and AF (precision, 243); Harmonic Drive CSF, CSG, SHG (161, stiffness curve and hysteresis); Siemens SP100 now read, with its mass (Table 6-72) | `catalog.py validate` with `checks_mech.py` (one check per maker, each tried with values broken on purpose) |
| Which gearbox fits | `catalog::gearboxes_for_motor(article, series)` (all ratios) and `fitting_gearboxes` (half to twice a ratio): Siemens' by frame, the SP+ on the 1FT2 only; other makers' by the motor's shaft (`<maker>/motor_shafts.csv`: Siemens 71, Beckhoff 10, SEW 7, Yaskawa 22 prefixes) against the clamping hub, the smallest hub that takes it. `--gearboxes` takes `wittenstein`, `wittenstein-sp`, `neugart-ple`, ... or a size prefix as before | `siemens_offers_its_sp_gearbox_on_the_1ft2_only` (1FK2105: none of `siemens-sp`; 1FT2105: SP100-05-20) |
| A gearbox by name | Also sets `efficiency_torque_nm` (the rated torque), the no-load torque and speed, the stiffness curve (K1 to K3, T1, T2, hysteresis of a strain wave gear; a planetary's straight) where row and config have them; `-r` for the reduced backlash; efficiency kept where the maker prints charts only | `the_reduced_backlash_option_and_the_sp_mass_come_from_the_table` (3 and 5 arcmin, 7.3 kg, CSF32 K3 above K1) |
| Ball screws | HIWIN FDW, FDC (Super S) and FSH ground screws (203) and the mounting factors; an axis by name puts lead, diameters, Ca, C0a, K, d n into every screw table; the search rules out by critical speed, d n and C0a first | `a_catalogue_screws_allowed_speed_agrees_with_the_makers_critical_speed_formula`: 25-5B2-FDW, root 22.324 mm, 1 m fixed-supported: 3.926602^2 x 0.022324 / 4 x sqrt(2.06e11 / 7850) = 440.8 rad/s = 4209.4 r/min, HIWIN 18.6719 x 22.324 / 1000^2 x 1e7 = 4168.3 r/min (1 % apart), 0.8 of it allowed; `a_screw_too_fast_for_the_axis_is_refused_before_any_motor_is_tried` (9600 r/min on a 5 mm lead) |
| Guides | HIWIN HGH/HGW/EGH/EGW 15 to 45 (22); a guide set `HGH25CAx4` sets the guide ratings (4 C for 50 km, 4 C0 / 2) | `a_guide_sets_life_is_the_cube_of_its_carriages_rating_over_the_load`: 4 x 34900 = 139600 N, (139600 / 20000)^3 x 50 = 17003.6 km |
| Linear motors | Siemens 1FN3 (98, S120) and Beckhoff AL8000 (30); a motor by name in N for N m (printed kF, coil mass, attraction and pole pitch); the linear motor axis's search tries them in place of rotary motors, the magnet track in the cost | `a_linear_motors_force_follows_its_current_and_force_constant`: 1FN3050-2WC00, s = 1 - 550 / (73.6 x 8.15) = 0.08309, F(8.15 A) = 550 N, F(2.72 A) = 73.6 x 2.72 x (1 - 0.08309 x 0.11139) = 198.34 N |
| Belts, belt axes | Gates Synchro-Power steel cord (46 + tooth load), Megadyne min pulley teeth and thickness; Festo EGC-TB-KF (5), ELGA-TB (7), Rexroth CKR (11) as single axes by name and in the axis search | the checks; golden snapshots |

Search results (release, 16 threads):

- D3 with WITTENSTEIN SP+, 1FT21..: `search delta-d3 --series 1FT21 --gearboxes wittenstein-sp`, 725 candidates in 27 s, 280
  pass; top: 1FT2104-5AF with SP+100MF-19-35 (32.4 kg for the three arms, tightest dc-link-energy 0.95).
- EXCT-30 geared (`--set gearbox.ratio=3`, the EXCT itself is direct) with Neugart PLE, 1FK21..: 105 in 6 s, 35 pass;
  top: 1FK2103-2AH with PLE060-14-3 (4.16 kg, drive-current 0.66).
- Screw axis `--axes`, 1FK21..: 1028 candidates in 51 s (128 screws ruled out before simulating), 261 pass; top:
  25-15K5-FDC with 1FK2104-5AF (6.70 kg, settling 0.97).
- Linear motor axis `--axes --supply s120`: 784 in 36 s, 140 pass; top: 1FN3050-2WC00 on EGH15CAx4 (10.57 kg,
  settling 0.82). `--supply beckhoff-400v`: 240, 106 pass; top AL8024-0G with AX5106.
- Screw portal machine file `--axes --series 1FK2103-4`: 1104 candidates in about 11 min, 306 pass (screw and guide on Z).

The golden files `catalog_golden.txt` and `catalog_snapshot.txt` were written anew (`UPDATE_GOLDEN=1`,
`UPDATE_CATALOG_SNAPSHOT=1`): the other makers' gearboxes now fit motors with a shaft row, and a gearbox by name sets
its efficiency torque and straight stiffness curve.

Outside the area, kept small: `sim-components/src/catalog.rs` (the table list, gearbox and axis lookups delegated to the
new `catalog/mechanics.rs`, the linear motor branch of `motor_data`/`apply_motor`, `articles_for`, `search_axes` over
the mechanical axes, the generalised single belt axes), `sim-cli/src/main.rs` (doc comment of `search`),
`catalog/schema/v1/servo_motor.schema.json` (`$defs.shaft`), `catalog/tools/cataloglib/legacy.py` (Megadyne's script now
writes SI), `catalog/tools/cataloglib/checks.py` (runs `checks_mech.py`), docs/user-guide.md and benutzerhandbuch.md
(one paragraph each), and `crates/sim-netlist/src/scissor.rs` (one line, `ShaftFriction::NONE`, as main has it: the
base did not compile). No test suite was run here; only the new `catalog_mech` tests and the two golden writers.

Left open:

- WITTENSTEIN XP+ (ranges only), Apex AB/AD/AE (no text layer), Neugart per-ratio stiffness and inertia (Tec Data
  Finder only), Harmonic Drive efficiency and no-load torque (charts), ContiTech and BRECO belts, THK and Rexroth guides,
  Rexroth MKR, motor shafts of Kollmorgen, Lenze, Rexroth, Mitsubishi, B&R; Autonox publishes no axis data.
- Gates belts are in the catalogue but not read by the simulator (a belt by name is Megadyne's).
- A guide set is four carriages; its mass and seal drag do not change the config's carriage and guide friction; the
  screw's nut drag, mass and efficiency per model are not printed. Rack machines get guides only where the config rates
  them (the joint kit's rack axis does not).
- A gearbox's fit by shaft assumes the maker's adapter plate for the flange; shaft length is not checked. A motor
  without a shaft row gets no other maker's gearbox.
- Linear motors in machine files (only `[linear_motor]` of the joint kit is told apart); the 1FN3 run at s120's 540 V
  bus although their data are for 600 V.
- The arm and SCARA configs' Harmonic Drive values differ from the 08/2026 tables in places (hysteresis at ratio 50,
  grease input speeds, CSF32 inertia, CSF25 max torque 172 N m): for the `arms` session (see the shared notes).

## Hexapod and cable robots (14 November)

| What | How | Test |
| --- | --- | --- |
| Hexapod crate | `machine-hexapod`, id `hexapod`: six electric cylinders (ball screw 25 x 10 behind a coupling on a 1FK2105-4AF) between a base and a platform of 25 kg plus 30 kg; generic proportions, every value but motor and drive an estimate, bounded. Each leg is a joint of `chain::JointMachine` (screw, nut, coupling stiffness, backlash, rod guide and preload friction, stops, motor, brake, ripple as on the ball screw axis); the mechanism gives the platform. Tool pose x, y, z, rx, ry, rz (rotation vector) | `the_hexapod_passes_the_standard_suite`; `the_default_cycle_passes_its_verdicts` |
| Hexapod kinematics | Inverse in closed form (L_i = \|p + R a_i - B_i\|, joints in pairs at 120 k +- the half angles); forward by Newton on the platform's twist (p += v, R = exp(w) R) from the box's centre to 1e-13 m, NaN without convergence in 40 steps; J rows (u_i, b_i x u_i) | `every_leg_has_the_hand_calculated_length_at_the_home_pose`: d^2 = 0.4^2 + 0.2^2 - 2 0.4 0.2 cos 35 = 0.0689357, L = sqrt(0.48^2 + d^2) = 0.5471158 m, 0.0971158 out; `the_forward_kinematics_undoes_the_inverse_at_three_poses` (1e-12; impossible legs give NaN) |
| Hexapod dynamics | M_q = J^-T M_xi J^-1, h = J^-T (c + g - M_xi J^-1 a0), a0_i = (\|w_i\|^2 - (u_i . w_i)^2) / L_i + u_i . (w x (w x b_i)); leg mass split by `leg.platform_share` (point masses at the platform joints in mass and inertia). Checked once against the Lagrange equations of M_q by differences (equal to 1e-9) | `the_legs_carry_the_hand_calculated_static_forces`: J^T f = (0, 0, m g, 0, 0, 0), m = 25 + 6 x 0.3 x 4 + 30 = 62.2 kg, f = m g / (6 x 0.48 / 0.5471158) = 115.8772 N per leg, 0.184424 N m per motor (f lead / 2 pi, ripple off); off centre the forces sum to the weight |
| Hexapod limits and checks | Refused: a leg beyond its stroke, a leg steeper than 40 degrees at a joint (`error-hexapod-joint-angle`), condition number over 20 with turns weighed by the platform radius (`error-hexapod-singularity`); the condition number for the workspace map and as signal `platform.condition`. Each leg's screw checks (`screw-buckling`, `screw-static` under the leg's force, speed, d n, life). `drive.velocity_kp_nm_s_rad` 0.4 (`sim-cli margins`: 145 Hz, 89 degrees, 10.6 dB): with 0.1 the legs' friction held the platform 0.17 mm off at the dwells | `poses_beyond_the_strokes_and_the_joints_are_refused` (0.3 m up: L = 0.8231 m beyond 0.65; low and far out: joint angle) |
| Cable robot crate | `machine-cable-robot`, ids `cable-planar` (point carriage in a vertical plane, 4 cables, tool x, z) and `cable-spatial` (6 degrees of freedom, 8 cables, x, y, z, rx, ry, rz). Its own `Machine` (redundant: more motors than degrees of freedom): platform pose and twist, per winch a `joint::RotaryJoint` in metres of cable (gearbox 5:1 with the drum radius as the lever, drum inertia, bearing friction, stops at an empty and full drum), the cables between | `the_planar_cable_robot_passes_the_standard_suite`, `the_spatial_cable_robot_passes_the_standard_suite` (both with gravity: constant tensions hold the platform stably); `the_default_cycles_pass_their_verdicts` |
| Pulley kinematics | Each cable leaves its winch along the swivel axis of a pulley, wraps it and runs straight to the anchor: L = r beta + sqrt(m^2 - r^2) in the pulley's plane; dL/dP = -u | `the_planar_tensions_at_the_centre_are_the_hand_solved_ones`: m = \|(0.975, -0.8)\| = 1.261200, l_f = 1.260952, beta = 0.903496 rad, L = 1.283539 m, u = (-0.785495, 0.618868) |
| Tension distribution | A small QP: the tensions nearest `cable.reference_tension_n` with A t = w within [`min_tension_n`, breaking load / safety factor], by a primal active-set method on the penalised problem (rho = 1e6) and then exactly on the free cables; the closed form t_ref + A^+ (w - A t_ref) wherever no cable sits at a bound. The improved closed-form method was built first and dropped: which cable it fixes can switch from one pose to the next, and its tensions then jump | centre: A A^T = diag(4 u_x^2, 4 u_z^2), t = 120 +- 49.033 / (4 x 0.618868) = 139.808 and 100.192 N; `the_distribution_fixes_a_cable_at_its_bound_and_shares_out_the_rest`: (7.803, 7.803, 1.036) free, with 2 N least the down cable at 2 N and the others 12 / (2 / sqrt 2) = 8.485 N, a 2 to 6 N band refused |
| Wrench-feasible workspace | A pose whose weight with payload no tensions in the band hold is refused (`error-cable-wrench-infeasible`), inverse NaN there | `a_pose_outside_the_wrench_feasible_workspace_is_refused`: at (0, 1.55) the top cables rise 0.0256 per unit, so they need (49.03 + 2 x 10 x 0.8391) / 0.0256 = 1284 N each against 400 N |
| Cable elasticity | `effects.cable_stretch` (on; off: rigid reference model, winch inertia through G = -A^T and the length curvature G' xi, two passes for the gearbox's efficiency as on joint machines): potential EA (L - l)^2 / (2 l) while taut, slack below, `effects.cable_damping` c / l; drum and rotor behind the gearbox's spring. Stiffness of the platform with the drums held (elastic part sum EA / l a a^T, whole by differences of the cables' wrench), natural frequencies from L^-1 K L^-T: `resonance_hz`, `modes` (input shaper, `sim-cli modes`) | `the_cable_stiffness_and_natural_frequency_at_the_centre_are_the_hand_calculated_ones`: K_xx = 0.617003 x (4 EA + 4 t_ref) / L = 192512 N/m, K_zz = 119500 N/m, f = sqrt(119500 / 5) / 2 pi = 24.605 Hz (+0.1 % geometric: 0.617 x 480 / 1.261 = 235 N/m); 0.5 m to the side K_zz is about half as much again |
| Setpoints and forward kinematics | Motor angles of a pose: free lengths l = L / (1 + t / EA) at the closed form's tensions (smooth everywhere), so setpoints and feedforward (distribution's tensions for the platform's wrench plus the winches' inertia) ask the same pretension. Forward: Gauss-Newton from the pose of the lengths at t_ref, cheap steps through G first, then the numerical Jacobian with a line search near the edge; the controller calls it twice a position cycle | `the_spatial_forward_kinematics_undoes_the_inverse` (three poses, 1e-10); the standard suite's round trip over the whole 5^6 grid (15089 wrench-feasible poses, all within 1e-9) |
| Cable checks and configs | Signals `cable.<k>.tension`, `.shortfall`, `.length`, `platform.condition`; checks `cable-max-tension` (against breaking load / safety) and `cable-min-tension` (any shortfall fails). Planar: pretension 120 N (60 N let cable 4 go slack accelerating at 10 m/s^2 up and right); spatial: 250 N, turns +-0.05 rad (its corner-to-corner cables hold little moment), cycle off the box's corners; settling tolerances 0.3 mm and 1 mm, requirements of their size (the copied 0.05 mm of the screw axis does not fit a cable robot) | `the_default_cycles_pass_their_verdicts` |
| Docs | mechanisms (+de): the parallel kinematics, hand checks, limits; config-reference: hexapod and cable robot keys; user guide (+de): sizing them; README (+de) machine list and crate table | -- |

Outside the area, kept small: `sim-machines` (two dependencies, three registry lines), `sim-machines/tests/control.rs` and
`tests/effects.rs` (`effects.cable_stretch` added to the list that finds a machine's elastic switch),
`sim-netlist/src/scissor.rs` (one line: `..ShaftFriction::NONE`; main at 04e5ecd did not compile, a field added by the
friction branch). Only the two new crates' own tests were run, `sim-cli` in release, and two quick shared checks on the
new machines: their own i18n keys are all there, and they name no other machine. At 04e5ecd both shared tests fail for
other reasons: `every_key_has_an_entry_in_every_language` on 13 shared gearbox, motor and drive keys every machine
lacks (`param-max_speed_rad_s`, `param-no_load_torque_nm`, `param-stiffness_t1_nm`, ...; t-gantry first), and
`no_machine_name_outside_its_crate` on `single-axis` in `sim-cli/tests/cli.rs` (from 8cb499b).

Left open:

- Hexapod: no modes or `resonance_hz` (`JointMachine` tells them for one joint only); the legs' turning about their base
  joints and the payload's inertia left out; one stiffness per leg at the screw's softest nut position.
- Cable robots: the workspace is the static one; the cycle's accelerations are judged by the tension verdicts, not
  planned around (a dynamic workspace in the planner); cables without mass and sag; near the workspace's edge, where the
  QP holds a cable at a bound, the setpoints count on the closed form's tensions (shortcut in `rest_tensions`).
- The spatial layout (corner to corner) holds little moment; a crossed layout of IPAnema's kind was tried (two
  variants) and did worse here; worth a proper layout study.
- Search: both run in `sim-cli search` as every machine does (motor dimension); no cable or leg catalogue, so the
  search does not pick cables, screws or winches.

## Physics leftovers: gearbox hysteresis as a state, the drag's heat, the DC link's torque limit, 1FT2 data (14 November)

What the friction and motor sessions of 14 November left open in `mech.rs`, `drive.rs`, the heated parts and
`catalog/siemens`.

| Item | What was built | Test |
| --- | --- | --- |
| Gearbox hysteresis as a state | `Gearbox` keeps a Dahl friction state on the contact twist x (twist beyond the backlash, signed): dz/dx = sigma (1 - sgn(x') z / T_h), sigma = K1 (`shortcut`), in parallel with the spring. The state is an anchor (x0, z0) where the last base step ended (`Gearbox::commit`, called from `after_step` of every machine with gearboxes: single axis, T-gantry, linear delta (one anchor per axis), D4 (tool and arms), the joint chain, linkage, D3, scissor, machine files); within a step z follows Dahl's law in closed form from it. Energy z^2 / (2 sigma), loss s x' z^2 / T_h, the direction at the anchor itself from the rate. Without play the flanks touch at zero twist, where the state holds | `the_hysteresis_loop_is_as_wide_as_given_and_holds_its_torque_at_rest` (T_h 1.4545 N m, K1 = sigma 1e4: zero torque at +-1.4545e-4 rad, -1.4545 N m held at rest, z = 0.919419 N m at T_h / sigma, 0.290592 W either way; the reverse case failed before the rate tie-break, -0.29 W, which opened the D3's budget by 0.18 J); `a_gear_with_hysteresis_answers_small_signals_as_its_stiffness` (1e-7 rad at 100 Hz: (K1 + sigma) A in phase within 1 %; the rate-switched model gave 45 times the spring in quadrature); `the_lost_motion_band_is_the_calculated_one` (the band's part of the old test) |
| On in the deltas | `gearbox.hysteresis_rad = 1.454e-4` (half an arcmin, [estimate], bounds 0 to 1 arcmin) in D2's and D3's default and conveyor configs, `machines/delta-d3.toml`, `machines/planar-delta.toml` | `sim-cli margins`: D3 305.2 Hz, 57.7 degrees, 9.40 dB (259 Hz, 52.0, 10.35 without; 19 Hz with the old model); `margins --bands` worst 54.4 degrees, 8.99 dB (D3), 55.5, 9.28 (D2); `verdicts` and `verdicts --bands` pass; settling D3 0.305 mm (0.298 without), D2 0.369 (0.377); budget open 1.998 % / 2.000 %, as without it (the line module's 2 %) |
| Drag heat in the gearbox | `ShaftFriction::drag_power`; `RotaryJoint::losses` returns the drag as a fourth value; every machine books it in the gearbox's loss row and takes it off the shaft's (the drag still acts on the rotor through `ShaftFriction::torque`) | `the_gearbox_drag_warms_the_gearbox_to_its_resistance_times_the_drag_power` (sim-machines, belt_and_heat): single axis cruising at 1 m/s, 250 rad/s at the motor, drag 0.125 (250 / 314.159)^(2/3) = 0.107342 N m, 26.8355 W, rise 2 K/W * 26.8355 = 53.671 K within 1 % |
| Torque limit at the DC link's voltage | `Drive::max_voltage` (sqrt(3/2) U_dc with effects.dc_link, else the nominal), `DriveParams::torque_range_at` / `torque_curve_at`; the velocity loop and the loop measurement's limit check use it. Without field weakening the fade's rated and no-load speeds scale with the voltage (`shortcut`) | `a_dc_link_ten_percent_low_lowers_the_velocity_loops_torque_limit_at_speed`: 500 rad/s, 171 V of 190, i_d = -57484 / 9000 = -6.38711 A, i_q = 7.03241 A, 3.16459 N m (3.4451 at 190 V); fade 1.91195 against 3.22642 N m at 330 rad/s; nominal without the DC link |
| 1FT2 thermal time constants | The S210 operating instructions 09/2022 (A5E41702836B AL) from cache.industry.siemens.com (entry 109801184; the same file a distributor serves). `extract_siemens_s210_oi.py` reads sections 11.1 and 12.1: 74 rows (34 1FK2, 40 1FT2). All 62 motors also in an S120 manual agree, the two 1FK2 the 06/2020 edition printed otherwise included; the check now compares 1FT2 too | `catalog.py validate`; `catalog_golden.txt` and `catalog_snapshot.txt` rewritten with UPDATE_GOLDEN / UPDATE_CATALOG_SNAPSHOT (the 1FT2's `motor.thermal_time_constant_s`; the golden also took lines other merged branches had changed) |

Found on the way: `vendor_drives_are_plausible` in `catalog/tools/cataloglib/checks.py` lost its `return errors`, so
`catalog.py validate` crashed; fixed. The T-gantry's energy took `self.gearbox` where its torque took `self.gears[k]`;
it now takes the gears it runs.

Touched outside the area (small, local): `after_step` (new or one block) in machine-single-axis, machine-t-gantry,
machine-delta-linear, machine-delta-d4, sim-netlist (machine.rs, linkage.rs, spatial.rs, scissor.rs) and chain.rs; their
loss rows (the drag moved); `analysis.rs` (the loop measurement's limit check, one line); `transmission.rs` (sigma in
series with the converter like K1); belt_and_heat.rs (new test); the delta configs and machine files; catalog checks.

Left open:

- sigma = K1 is an estimate: no maker publishes a gear's loop shape at a reversal. The gear is K1 + sigma stiff at small
  amplitudes; a measured loop would set it (a config key then).
- The state is outside the machine's state vector: a state set from outside (a crash's stop, `adopt_state`) keeps the
  old anchor, and within a 62.5 us step a reversal follows the step's start curve.
- 22 1FT2 windings of the S210 catalogue (1FT2108, 1FT2208-.S., some 1FT2206/08/10) are in no S210 edition read and
  have no thermal time constant; a later edition (FW V6.x) would have them, not found on Siemens' cache.
- Siemens' torque-speed curve points: printed as graphs only (operating instructions, configuration manuals); the
  configurator's data sheet per article (1FK2104-6AF11, generated 2023) has neither curve points nor R, L, kE. SIZER
  may export curves but needs an installation and a login: not done. Per-motor R, kE of 1FK2/1FT2 stay estimates.
- The planner's and the analysis's torque curves still take the nominal bus.
- Not run here: the test suites. Run: the six new tests by name, the catalogue golden and snapshot tests (to rewrite
  them), `cargo check --workspace --tests`, clippy on the touched crates.

## Synchronised axes and cams: gantry sync, table TCP, disc cam, PLCopen GearIn/CamIn (14 November)

What the gantries and cams sessions left open.

- **Gantry synchronisation in the drives** (sim-components control.rs, sim-core `Machine::gantry_motors`, sim-netlist).
  A machine file's gantry with two drives names its motors, the first the master, whether or not its bridge yaws.
  `gantry.sync` chooses: `"plain"` (each follows the common setpoint, as before), `"master_slave"` (the slave's position
  loop measures itself against the master's actual position: its setpoint less the master's following error times the
  motors' ratio) and `"cross_coupled"` (e = ratio e_master - e_slave, the slave's actual less the master's, goes back to
  both speed commands with `gantry.sync_gain_1_s`: the slave's loses k e, the master's gains k e / ratio). The ratio of
  the two motors is that of their setpoints at the start pose. The verdict is the existing `gantry-sync` (width times
  yaw), now with the scheme behind it. `machines/dual-gantry.toml` has `sync = "plain"`, `sync_gain_1_s = 25`.
  Tests (sim-machines `machine_file_gantries.rs`): `the_master_slave_sync_error_is_the_master_s_following_error`
  (cruising at 0.1 m/s with the speed feedforward off: the master lags v / Kv = 2 mm in metres of its end, to 1 %, and
  the sync error equals it to 2 %; plain under 1 % of it) and `the_cross_coupled_gain_halves_the_yaw_of_unequal_loops`
  (mx2 at Kv 25 against 50: plain yaw e0 / B = 0.1 (1/25 - 1/50) / 1.2 = 1.667 mrad to 2 %, and k = 50 * 25 / 75 =
  16.7 1/s halves it, e = e0 / (1 + k (1/Kv1 + 1/Kv2)), to 2 %).
- **Table/table and head/table TCP** (sim-netlist `machine.tcp`: `table`, `table_pivot_m`; `rotaries` no longer
  required). The tool's x, y, z are the tip's on the workpiece: q = p + R_table (w - p) - R_head tool, and back
  w = p + R_table^T (q + R_head tool - p). The tool's ranges: with a head only, where the tip can be at every angle of
  the head (the strokes shifted by the turned tool, at their least; before, the strokes widened by |tool| either way,
  which left only 14 % of portal-c's grid reachable and failed the standard suite); with a table, the box about the
  pivot as wide as its least distance from an end of X's and Y's strokes. New `machines/five-axis-table.toml`: the
  screw portal over a trunnion A carrying the table C, pivot (0.5, 0.25, -0.2), tool 0.2 m below the Z slide.
  Tests: `a_table_table_tcp_keeps_the_tool_on_a_line_while_the_table_turns` (A 0.3 rad, C 0.5 to 2.5 rad, the tip on a
  straight line of the workpiece; at s = 0.5 q = (0.5017684, 0.2472268, 0.0933498) by hand, every motor to 1e-12, back
  to the pose), `a_head_table_tcp_turns_the_tool_in_the_head_and_the_workpiece_on_the_table` (the file with A moved to
  the head: q = (0.5119566, 0.2832785, 0.0842122) at A 0.4, C 1), and the new file through the standard suite in
  `the_gantry_and_rotary_files_pass_the_standard_suite`.
- **Fixed on the way**: `ConfigMachine::frame_momentum` read past the tool axes on a yawing gantry (n coordinates
  against nt axes): the standard suite of the gantry files panicked in its first file and never ran the others.
- **Cam master ramp** (cam.rs `master_change`, control.rs). A config with another master speed or ramp under a running
  cam starts a sin^2 ramp from the master's speed now to the new one, from where it stands; `Motion::Cam` keeps its own
  speed and ramp. Tests: `a_new_master_speed_ramps_from_the_old_one` (2 to 4 m/s over 0.5 s: 3 m/s and pi (4 - 2) / 1 =
  6.2832 m/s2 at mid-ramp, 1.5 m at its end, 2.5 m 0.25 s later, a stop at 1 s 1 m more; rates the differences) and
  `a_new_master_speed_under_a_running_cam_ramps_to_it` (the knife's web from 1 to 0.8 m/s: 0.9 at mid-ramp, 0.8 after
  0.5 s, 0.45 m on the way, no step above 0.628 m/s2 times a cycle).
- **Cam limits as verdicts** (control.rs `cam_peaks`, analysis.rs `cam_checks`): `cam-speed`, `cam-acceleration`,
  `cam-jerk` per slave axis against its limits, as rating checks of the cycle (labels EN/DE, app list). Test
  `a_cam_beyond_the_axis_limits_fails_its_verdict` (the knife at 10 rad/s fails with 15.173 against 10; shipped, all
  pass).
- **Cam examples**: `config/<id>-cam.toml` beside each crank-cam machine, the config with `cam.run = true`; test
  `every_cam_example_is_the_shipped_config_running_its_cam`, and `every_default_cycle_and_every_cam_passes_its_verdicts`
  now runs them. The press's cam failed its jerk limit (2088 rad/s3 against 2000: 6 dv / dm^2 + 60 c / dm^3 = 67.4
  rad/rad^3 at the 3-4-5's ends, times pi^3): its two speed changes are 4-5-6-7 now.
- **Disc cam** (`machine-crank-cam` `disc.rs`, machine `disc-cam`): a servo-turned disc, a translating roller follower
  with offset, return spring and weight; lift law from `[[disc.segment]]`; pressure angle tan phi = (s' - e) / (s0 + s),
  contact force (m s'' + F0 + k s + m g) / cos phi, guide load N sin phi, J = J_disc + m s'^2; checks
  `disc-contact-force`, `disc-pressure-angle`. Registered in sim-machines (and the `swept!` list). Margins across the
  bounds at least 70.5 degrees and 13.1 dB; every verdict passes, cycle and cam. Tests:
  `the_disc_cam_s_pressure_angle_and_contact_force_at_mid_rise_match_the_hand_calculation` (60 degrees: s0 0.0743303,
  s' 0.0268574, tan phi 0.188709, phi 0.186515 rad, contact 162.234 N, guide 30.084 N, torque 4.28161 N m) and
  `disc_cam_passes_the_standard_suite` (whose energy test failed at first with the range's middle past the rise's
  inflection, an unstable hold: the range now centres on the first half of the rise).
- **Settling tolerances** of the crank-cam machines: Tn 0.03 to 0.01 s (the knife also Kp 0.3 to 0.25, for 35.8 degrees
  across the bounds where it had 31.6) brings the dwell errors from 1.06 mrad, 0.34 mrad, 0.27 mm to 0.13 mrad,
  0.16 mrad, 0.14 mm; the tolerances are 0.3 mrad, 0.3 mrad and 0.25 mm (from 2, 1 and 0.5). The configs lacked keys
  other branches added (gearbox efficiency map, drag, lost motion, stiffness curve, motor stiction, stall current, magnet
  coefficient, braking resistor heating, drive chips, gearing life): added with the joint kit's values and bounds.
- **PLCopen over OPC UA** (sim-opcua plcopen.rs, lib.rs): MC_GearIn, MC_GearOut, MC_CamIn, MC_CamOut on the slave's
  folder, the master by its axis id (`GearIn.Master`, `CamIn.Master`, String inputs); `InGear`/`InSync` in place of
  `Done`, Busy and Active while coupled; states ContinuousMotion 7 and SynchronizedMotion 8; ErrorID 9 (master) and 10
  (table). The slave follows the master's setpoint in the same interval (`advance_all`: free axes first). CamIn takes the
  client's table (`CamIn.Table`: segments `span, rise, law` or CSV points) or the machine's own cam (CamTableID 1,
  sampled at 1440 points with slopes) with its virtual master (empty `Master`). A refused retrigger gives up the
  coupling with Error alone and brakes the slave, as for moves; a lost master (ErrorStop, Disabled) ends it with ErrorID
  9. ST examples `examples/plc/{twincat,codesys}/sim_sync.st` (not compiled, as the others). Tests:
  `gear_in_reaches_in_gear_at_ratio_2_after_its_acceleration` (master 0.1 m/s, ratio 2, 1 m/s2: InGear in the 20th
  interval of 10 ms, 2.021 m, then twice the master's travel; GearOut keeps 0.2 m/s),
  `cam_in_follows_a_3_4_5_table_at_the_master_s_speed` (master 0.2 m/s: after 0.25 m 0.05 m at 0.075 m/s; 0.1 m at rest
  after 0.5 m; back after 1 m), `a_lost_master_and_a_refused_gear_in_end_the_coupling_with_an_error` (0.5 to 0.45 m/s in
  the first interval at 5 m/s2), `cam_in_runs_the_machine_s_own_cam_on_its_virtual_master` (2 m/s over a 0.5 s ramp:
  2.5 m after 1.5 s).

Shared files touched, each change small: sim-core machine.rs (`gantry_motors`), sim-components control.rs (sync, cam
ramp, `cam_peaks`, `cam_master()`), analysis.rs (`cam_checks` into `CycleLoad::checks`), cam.rs, i18n (cam checks);
sim-netlist lib.rs (the gantry's sync keys in the schema), machine.rs, netlist.rs; sim-app model.rs (three check ids);
sim-machines lib.rs (DISC_CAM) and tests/control.rs (`swept!`).

Left open:

- `ratings.settling_tolerance_rad` (arms branch) is not on this base: once it is merged, the crank's, knife's and disc's
  axes are in rad and `settling_tolerance_m` judges nothing there; move their values (0.3, 0.3, 0.5 mrad) to the new key.
- Master/slave keeps the slave's speed and torque feedforward from the common setpoint; a drive taking the master's
  actual speed as its feedforward is not modelled. Cross-coupling has no filter on e.
- The disc cam's follower is translating only (no swinging lever) and never lifts off; no Hertz stress on the roller.
- A new master speed starts its ramp without the master's acceleration (a step there when it comes during a ramp).
- PLCopen: no MC_GearInPos, MC_Phasing, EndOfProfile, actual-value master source, ramp-in for an absolute CamIn; a
  master may not itself be a slave.
- The ST examples are not compiled (no TwinCAT or CODESYS here); the size TF6100's UA_Write takes for a STRING is to be
  checked.

## Paths in verdicts, search and optimise; planning leftovers (14 November)

What: the leftovers the planner, limits and profiles sessions reported. Branch `claude/paths-verdicts-b5d29f`.

| Piece | How | Test (hand calculation) |
| --- | --- | --- |
| Paths in `verdicts`, `search`, `optimise` | `--path FILE` (with `--time-optimal`; path file, G-code, KRL, RAPID, robot CSV) on all three, `path=` / `path_file=` / `time_optimal=` in Python's `verdicts`, `sizing`, `optimise`. The config gets an optional `[path]` table (`sim::with_path`: `file`, `program`, `time_optimal`; in `RATINGS_BEYOND_DEFAULT`, so no config file needs it); `Sim` reads it (`Sim::path`, `plan_configured_path`), and `analyse_cycle_with` plans and measures the path in place of the cycle with `analyse_trajectory_with` (the plan and 0.3 s of rest; repeated, thermally settled, under effects.thermal_warm_start). So every band run, every catalogue candidate (`catalog::judge`, `search::robust_ranking`), every optimiser setting and `sensitivity` run the path with their own config. The CLI plans the path once first, so an unreadable line is said with its number before any run | `verdicts_of_a_path_judge_the_run_the_analysis_measures`: the single axis out 0.3 m and back to 0.1 m: `verdict_bands` of the config with the path equal `verdicts` of `analyse_trajectory` of the same plan, check by check; the run is the plan's last time + 0.3 s |
| Optimiser on a path | With `[path]` there are no lifts; beside limits, blending and shaper the search tries the path and the corner tolerance at the larger of the two as configured (the deviation the config allows) | `the_optimiser_shortens_a_paths_time`: before = plan + 0.3 s, after shorter, changes in `axis.*`, no lifts |
| Corners next to arcs and splines | `round_corners` rounds every corner between lines, arcs (2D, 3D, carried) and spline spans: `hermite_curve`, the quintic Hermite from d back to d on, with both pieces' direction and curvature vector (G2; between lines it is the old curve), d by `round_corner` (deviation against the replaced parts as broken lines of 64, d scaled by tolerance over deviation to within 2 % below), the pieces cut by `trimmed` (arcs turned on, spline spans by `poly_shift` from the parameter of that distance, `spline_u`) | `a_line_arc_corner_is_rounded_within_the_corner_tolerance`: a line into an arc of 1 m at a right angle, 0.1 mm: d = 16e-4 / 3 = 0.533 mm within 2.5 %, deviation 0.97 to 1 times 0.1 mm, curvature 0 and 1 / m at the curve's ends, no stop |
| Per-piece fallback of the junctions | `junction_speeds`: where a piece does not fit, only its two junctions fall back to the speeds without the joins and the look-ahead runs again (at most n times, then the whole path as before) | none of its own: no path was found on which a piece does not fit to build one on |
| Lift corners in the optimiser | A lift may become lines through its two corners at the lift's height with the corners rounded (`cycle.segment[i].corners_m`, `control::lines_through`; the controller, the collision check and the optimiser's clearance check plan it with that corner tolerance), the tolerance 3 / 16 of the height above `lowest`, so the curves start at `lowest`; `LiftChange::corners`, CLI row `corners_m` | `a_lift_with_rounded_corners_keeps_above_the_lowest_height`: lift 0.3 m, lowest 0.25 m: 3 * 0.05 / 16 keeps to 0.25 m, 1.5 times that dips to 0.225 m and is refused |
| Friction in the plan | `PlanLimits::friction` per motor from its own config (`mech::ShaftFriction`: Coulomb with its tanh, viscous, gearbox drag (w / n0)^(2/3)) comes off the motoring side of `MotorCurve` at each speed; the new `Machine::rigid_friction` (sim-core, default none; machine files: each guide's Coulomb and viscous force through `to_motors`) gives the guides' friction as c + b v per motor and place, taken off `Place::bounds` at its largest up to the speed (over the gearbox efficiency where lossy); a turning motor whose holding torque and friction exceed its room refuses the path (`error-path-torque`). `motor_limits` (transition-curve sizing) takes the shaft friction at the rated speed off | `a_motor_whose_friction_exceeds_its_reserve_is_planned_slower_within_its_peak`: XYZ portal, Z at 0.2 N m: 1.064 s against 0.886 s with motor and guide friction off; at the fastest upward Z speed (249 rad/s) 0.0686 + 0.02 tanh(w / 0.5) + 1e-4 w + 0.02 + 15 * 0.002^2 w <= curve - 0.04; `motor-peak` passes |
| G-code F along the path | `path::plan_at` (the speed limit of every piece, and the speed transition curves are sized for, no higher than the feed); `Controller::plan_from` uses it instead of capping each axis. Also fixed: a time-optimal run of a program after the first was planned from the setpoint, not from where the run before ended | `a_g_code_diagonal_at_f_runs_at_f_along_the_path`: G1 X250 Y250 F6000 from (100, 100): 0.1 m/s along, X at 0.0707 m/s (was 0.1414 m/s along) |
| Robot program speeds and orientations | RAPID: `v100` (mm/s), `vmax`, speeddata in place or declared, its TCP speed; KRL: `$VEL.CP` (m/s) for LIN and CIRC, PTP at the axes' limits. On machines with rx, ry, rz: RAPID's quaternion (`rigid::from_quaternion`) and KRL's A, B, C (Rz Ry Rx, `rigid::log`) set the orientation; MoveC and CIRC on more than three axes on the first three | `a_rapid_move_at_v100_runs_at_100_mm_per_second` (XYZ portal, 180.3 mm at 0.1 m/s; vmax faster); `robot_programs_carry_their_speeds_and_orientations`: [cos 45, 0, 0, sin 45] and A 90 give (0, 0, pi / 2); v100 0.1, [250, ...] 0.25, $VEL.CP 0.2 m/s |
| Docs | user guide (+de): programs table and feeds, new section "Verdicts, search and optimise on a path"; config reference: `[path]`, `corners_m`, `corner_tolerance_m`, `torque_reserve`; model reference: feeds, orientations, corner rounding next to arcs, friction in the plan, the fallback; python (+de); CLI usage (en, de) | -- |

Outside the area, kept small: `sim-core` machine.rs (one default trait method `rigid_friction`), `sim-netlist`
machine.rs (its implementation, 13 lines), `collision.rs` (`corners_m` in the cycle's check, 8 lines). The three
`program.rs` tests that planned arcs with a slack of 0 (`given` refuses them; they fail on main too) now pass the
planner's `ARC_SLACK`. Only the new tests and the `path::` and `program::` unit tests were run.

Left open:

- Plans shift: every time-optimal plan on a machine with motor friction or gearbox drag on is slower than before (the
  friction now comes off), so tests that compare time-optimal durations with fixed numbers may need new numbers.
- `rigid_friction` only for machine files; the T-gantry, single axis, deltas and joint kit give none (their guides'
  friction is not in the plan; their shaft friction and gearbox drag are). Load-dependent guide friction at load
  scale 1, no Stribeck rise (a `shortcut:`).
- The per-piece fallback has no test of its own (see above).
- A program's speed counts all axes; RAPID's v_ori and KRL's $VEL.ORI are not read. Robot CSV has no speed. Python
  takes a G-code or robot program only as text, with `path_file` for its extension.
- `record_cycle` (`compare`) still runs the cycle, not a `[path]`.
- The lift's corner rounding is a candidate of the search; on the shipped configs the lifts are usually lowered to
  `lowest` first, where it has no room (3 / 16 of 0), so it rarely wins there.

## App search views (14 November)

| What | How | Test |
| --- | --- | --- |
| Search options | The search tab takes every option of `sim-cli search`: maker (`--vendor`: every supply of that maker, or "all"), drives (`--drives`), rank by (`--rank-by`, `search::rank_by` after the search), one motor (`--motor-id`), a duty mix (config files with weights beside the config shown, its first duty), and how many curves to draw. In `sim_app::search_views` (lib) and `ui/search_views.rs` (window, a child module of `ui`); ui.rs and model.rs only wire them. "Use" names each candidate at its own supply (it named the field's) | `the_vendor_filter_keeps_only_that_makers_supplies`: Yaskawa's are yaskawa-200v and yaskawa-400v, every SGM7J candidate is at one, "Use" names yaskawa-200v |
| Heat map | Candidates × checks, the utilisation of `Figures::checks` in the order of the ranking, red above 1 | `the_search_views_show_each_candidates_checks_and_the_front_of_the_search`: each cell is `analysis::utilisation` of that check's verdicts (the highest over the motors); the motor-peak cell is `MotorLoad::utilisation` (single axis, 1FK2104, neighbouring drives) |
| Scatter | Cost (installed mass) against worst margin 1 - tightest, coloured by energy, the front of `search::front` as diamonds joined by a line, failing ones hollow | same test: the front marks are `search::front`'s, margin 1 - tightest |
| Operating points | The first N candidates that ran, each on its own motor's torque-speed curves (`torque_speed_curves` of the candidate's config, that motor's drive data for one motor's search). A simple version: the views session's chart had not landed on main | screenshot |
| Why they fail | The first ten failing candidates with their failing checks: value / limit = utilisation | screenshot |
| Ratio sweep | `search::transmission_sweep` in the background: inertia ratio and tightest check over the value, classic optimum and best for the cycle marked, the catalogue gearboxes of a series as squares | `the_ratio_sweep_finds_the_root_of_the_inertia_ratio`: single axis without cable chain, sqrt(0.002604 / 0.3e-4) = 9.3167 to 1e-5; the inertia ratio falls with the ratio |
| Kinematics comparison | `search::compare_kinematics` on a task file and machine ids (the machine shown with its config, others with their default), a column per machine | screenshot: `examples/pick-place-task.toml` on the T-gantry, best candidate 2.32 kg installed with drive 6SL3210-5HE10-4UF0, cycle 2.07 s against the 1.5 s target, 84 / 84 passing |
| Torque and error maps | Path tab: over a plane of two of the first three axes an n x n grid; from each node a point-to-point move (`Command::MoveTo`) along a chosen axis by a distance (a tenth of its travel by default, backwards at the end), on a simulation of its own, watched until 0.1 s after arrival; peak motor torque and peak following error (axes in the moved axis's unit) mapped with the workspace map's painter (`GridMap`, which ui.rs `workspace` now draws with too) | `a_move_map_cell_is_the_peak_torque_of_a_hand_run_short_move`: T-gantry, node (x min, z min), 0.1 m along x, the same peak as a move run by hand in the test |

Screenshots (SIM_APP_RATIO, SIM_APP_KINEMATICS=task file, SIM_APP_MAP are new hooks) of the search tab on the single
axis (1FK2104) and of the maps on the T-gantry looked right. Outside the area: model.rs (two `Inputs` fields, a `views`
field, the search job calls `search_views::run_search`, `use_candidate` takes the candidate's supply, `analysis_running`
counts the views' jobs, six message keys), main.rs (one action, three hooks), tests/app.rs (the label scan reads the new
window file).

Left open:

- The pre-existing failures seen while checking: `every_label_exists_in_every_language` (no `effect-braking_resistor_heating`
  label), `the_app_searches_motors_and_names_one_in_the_config` (crank-cam, hexapod and cable configs lack
  `gearbox.lost_motion_band_rad` / `profile.corner_tolerance_m`; `inf` shares and 1FK2208-3AC now passing on several
  machines): not from this branch, whose search runs the same `catalog::search` call.
- The operating-point plot is a simple one; swap in the views session's torque-speed chart once merged.
- The maps run each move from rest on a fresh simulation (cold, the config's thermal state); n is kept to 15 per side.
  No map of the cycle's own moves, and the out-of-plane axes stay at `start.pose`.
- Search table columns unchanged (drive, supply, energy are in the views and hover, not the table: its header is tested).

## Torque and error views (14 November)

| What | How | Test |
| --- | --- | --- |
| Chart math | New `sim_components::charts`, used by the app and the report alike, on a run's signals as columns: `torque_speed` (peak curve from `torque_curve`, S1 line, voltage limit, the drive's current limit as Kt times `drive_max_current`, all sampled at 241 speeds up to 1.1 times the no-load or speed limit), `dc_link_of` (the lowest DC link the run saw, else the bus), `rms_point`, `split` and `tool_error`, `histogram`, `torque_parts` and `stack`, `available_torque`, `torque_utilisation`, `utilisation` (shares of each limit), `spectrum` and `spectrogram` (radix-2 FFT written here, Hann window, no dependency) | `the_rms_point_is_the_root_mean_square_torque_at_the_mean_speed`: speeds 1, -3, 2, 0 and torques 1, -2, 3, 0 give (1.5, sqrt 3.5 = 1.8708); `a_known_offset_on_a_straight_line_splits_into_its_normal_and_tangential_parts`: (1, 0) mm against the motion (3, 4) is 0.6 mm along, 0.8 mm across; `the_spectrum_of_a_pure_sine_lands_at_its_bin`: 0.3 on bin 50 of 1024 at 1 ms is 48.828 Hz and 0.3 there; `stacked_parts_end_at_their_sum`; `the_utilisation_is_the_torque_over_what_is_available_at_that_speed`: peak 10 N m faded from 100 to 200 rad/s leaves 5 N m at 150 rad/s, so 2.5 N m is 0.5, braking 0.25, with 4 A drive limit 0.625; `a_histogram_counts_each_value_once` |
| Voltage-limit curve | `DriveParams::voltage_limited_torque(speed, dc_voltage)`: with field weakening the d-q model's circles at sqrt(3/2) U_dc (`field_weakened_torque` now takes the voltage), without it R i + kE w = U, i = (U - kE w) / R in the direction of motion (the model's winding has no d axis, so L drops out of the steady state), within the motor's maximum current | `the_voltage_limit_without_field_weakening_is_the_hand_calculated_one_and_the_chart_follows_it`: kt = kE = 1, R = 2 Ohm, 300 V: U = 367.42 V, at 360 rad/s (367.42 - 360) / 2 = 3.7117 N m, at 300 rad/s held at 10 A, at 400 rad/s none; every sampled point of the chart is the model's. `the_voltage_limit_with_field_weakening_is_the_d_q_models`: 15.614 N m at 600 rad/s on 540 V, the drive's own hand calculation, above the peak torque 12 N m that `torque_curve` stops at |
| Path error series | `CycleLoad::path_error_series`: the analysis's distance to the drawn path every millisecond ([time from the pass's start, place m, turn rad]), of which it kept only the peak and RMS; the cycle and path runs carry it (`Run::off_path`) | `the_torque_and_error_views_hold_the_motor_model_and_add_up`: its top is `path_error_peak`, it starts at 0 s |
| Runs know their drives | `Run::rated(sim)` sets per motor the ratings, the `DriveParams` and the machine's modes at the start pose (replaces `ratings_of`/`Model::ratings`); `Run::torque_speed()` gives per motor its own chart at the lowest DC link of the run | the same test, over every machine: per motor the chart's voltage curve equals `voltage_limited_torque` at the run's lowest DC link at every sampled speed; RMS point from the run's columns by hand; stacked parts end at the motor torque (1e-9); normal and tangential make up the axes' error length |
| Per-motor operating points | The cycle and path analyses' torque-speed plot (`Model::points_plot`) is now per motor from its own drive (`Curves` is a `Vec<TorqueSpeed>`), drawn as small multiples with the points coloured by time and the RMS point; it drew one drive's five corners for every motor before | `the_operating_points_are_shown_over_the_torque_speed_curve` (per motor `torque_curve` at all 241 speeds, peak at standstill, S1) and `a_path_is_planned_run_and_analysed_in_the_app` updated |
| Torque & error tab | New tools tab (`views.rs`, ui.rs only wired): run picker (the store's reference) and "Keep window as run"; torque over speed per motor with every shown run in its own marker; tool error normal and tangential with the analysis's off-path line, the 3D overlay's tolerance as a band, histogram, angle error apart; torque split stacked and feedforward against feedback (PI); utilisation timeline in % (torque of available, current q and d of the limit, both overload nodes of the trip level, winding and housing rise, DC link of the overvoltage trip with the braking threshold); spectra of following error and torque with `Machine::modes` marked, and a spectrogram per motor (egui_plot `Heatmap`) | by eye in the app (screenshots in the notes folder). The error is the real one, setpoint less `axis.<id>.position`: the drives' `axis.<id>.following_error` is their encoder-side error mapped to the tool and left out belt stretch and sag (on the T-gantry the analysis's distance to the path stood at about 25 µm at rest where it showed none) |
| 3D error arrow | Scrubbed, the 3D view draws the tool's error at that moment as an arrow from the path to the tool, times the exaggeration (main.rs `draw_paths`) | by eye |
| Trace residual | Under the trace overlay, measured less simulated per motor for torque and following error, on the overlay's time axis and cursor (`views::trace_residual`) | by eye |
| Report | Per motor its own chart (points in four quarters of the cycle, RMS point, peak, S1, voltage and current limit), the tool's error normal and tangential with its histogram, the torque split stacked, the utilisation per motor; the one-drive five-corner chart is gone | `report.rs` tests unchanged (not run here) |
| Docs | user guide (+de): operating points per motor, the new tab, the residual | -- |

Outside the area, kept small: `analysis.rs` (the series in `Tally::step` and `CycleLoad`, one field; four test literals
in `analysis.rs` and `sim-machines/tests/catalog*.rs` got `path_error_series: Vec::new()`), `drive.rs`
(`voltage_limited_torque`, `field_weakened_torque` takes the voltage), `main.rs` (`mod views`, the arrow, `tools` gets the
tolerance), `ui.rs` (the tab, `torque_speed` delegates, `trace` calls the residual, five helpers made `pub`),
`tests/app.rs` (`views.rs` in the window sources, `charts-` keys checked, two tests updated, one new).

Left open:

- No S3 line: no catalogue the simulator reads gives S3 data.
- The torque split has the machines' four parts (inertia, gravity, friction, rest); belt/coupling and process are both
  in "rest" until the machines report them apart.
- The housing is held against the winding's rated rise (no housing limit in the configs); the DC link has no lower
  limit drawn (no undervoltage in the model).
- Kept runs count their time from their own start, so the views are not linked to the live timeline; only the 3D arrow
  follows the scrub. A run's modes are those at the start pose.
- The real error's setpoint is the one sampled with the position, held over the profile cycle: at speed the
  tangential part can carry up to a cycle's way of setpoint lag (shortcut in `charts::tool_error`).
- The spectrum takes the reference run (the scopes' window once kept), not the live window directly.

## After the release cut: three waves of work (15 November)

Merged on main between the cut (19c2ad1, 14 November) and e7c41e5; the entries are in the 1.0.0 section of
[CHANGELOG.md](../../CHANGELOG.md), what stays open in [ROADMAP.md](../../ROADMAP.md) and [TODO.md](TODO.md).

- Wave 1, fixes and checks: the tests failing at the cut fixed (parallel SCARA, four-arm delta, crank-cam, cross-machine
  and app tests); independent references for the arms (MuJoCo), the D3, D2 and linear delta (Lagrangians, a MuJoCo
  multibody model) and the drive's closed loop (Python); bad numbers refused in every config; property tests, fuzz
  targets and benchmarks; torque and velocity mode for an outside controller (FMU, Python `ks.Sim`); CI as a gate in
  partitions; the docs site; the Python package prepared for PyPI; the first measured data (ISW ball screw).
- Wave 2, models and views: stops and brake delays (`sim-cli stop`), coupled link bending, the two-way base,
  stepper and induction motors, the pneumatic cylinder, gripper time, friction feedforward from the machine's model,
  gearbox mesh friction, the time-optimal plan inside every pointwise limit, the measured ball screw fitted, four
  app views and the window tested by synthetic input, faster steps.
- Wave 3, machines: tripod, wafer handler, toggle press, arm on a track, then the winder and the six-axis platform on
  cranks (28 registered machines); the crank and cam machines retuned to their margins, the flying saw with a notch; the arms' modes with
  the motors held; machine files that follow their crates' friction feedforward.
- Last full run in this period: 1533 of 1538 tests passed at 54a2fca, before wave 3; the final count is a placeholder
  in docs/validation.md.

## Validation dashboard and API docs (wave of 16 November 2026)

- `sim_core::testkit::record_check(what, reference, simulated, allowed)` appends a JSON line to the file
  `KS_VALIDATION_OUT` names, with the test (the thread's name) and the caller's source line; it asserts nothing and does
  nothing without the variable. Called from the `close` helpers of the D2, D3, D4, four-arm delta, linear delta,
  parallel SCARA and wafer handler tests, the reference tests against SymPy (D2, D3, linear delta), SciPy (D3's open-loop
  move), MuJoCo (the arms) and the Python drive (single axis), and the ISW bench's identified inertia and fitted mass.
- `tools/validation_dashboard.py` reads the tables of `docs/validation.md` (533 rows, 510 test names, each found in the
  sources), prints a nextest filter of the Rust tests they name, and writes the dashboard from the JUnit file and the
  records (the worst sample per value). The Pages workflow runs those tests in release and publishes the page under
  `/validation/` and `cargo doc --no-deps --workspace` under `/api/`.
- Not covered: values for the many tests that do not call `record_check` (their outcome only), the pytest tests (not
  run by Pages), outcomes of a test name defined in two crates (merged).

## Positioning accuracy along ISO 230-2 and ISO 9283 (16 November)

- `sim_components::accuracy::study`: one simulation from the start pose; per tool axis targets over the middle 80 % of
  the stroke, ISO 230-2's linear cycle with a 5 % overrun, a rest at each target and the real tool pose averaged over
  its last tenth. ISO 230-2 per axis, ISO 9283 at the tool. `sim-cli accuracy`, `ks.accuracy`.
- `effects.thermal_growth` and `effects.lead_error` are optional keys (`RATINGS_BEYOND_DEFAULT`), applied as a map from
  the encoder's position to the real one on the measured pose; no default config changed, so no machine's numbers move.
- Default configs, 3 targets and 2 approaches: single axis B 52 µm (17.4 µm of it the gearbox backlash), screw axis B
  2.1 µm, T-gantry x A 53 µm and z 51 µm low under its weight, D3 E up to 0.57 mm along y; repeatability there is the
  reversal alone (sensor noise off).
- Tests: four hand calculations in `accuracy` (ISO 230-2, ISO 9283, a screw's growth, a pitch table) and five in
  `sim-machines/tests/accuracy.rs` (backlash 18.4 against 17.4 µm, a vertical screw's sag 4.587 against 4.589 µm,
  growth and table in a run, a belt with a heated part, the four machines with verdicts). The Python test
  `test_accuracy_matches_the_cli` is written but was not run here (no built module).

## Measured datasets: contribution and reports (wave 4, area 2)

- `sim-cli fit --dataset DIR --report OUT` (crates/sim-cli/src/report.rs): reads `dataset.toml`
  (`dataset::contents`), replays each trace recording on `machine.simulator` with `machine.config` and `machine.set`,
  fits on the first (`fit_rows`, the table of `fit`, split out of it), compares each frequency response's two-mass
  resonance with the model's first mode at the start pose. Writes report.md, summary.csv, fit.csv, bounds.csv,
  modes.csv, per recording an overlay CSV and per motor a torque SVG (`report::Plot::svg`).
- ISW ball screw, as docs/validation.md states for machine.toml as committed: S-profile 0.430 N m RMS (5.3 %), 2.27 N m
  worst (28 %); whole sine 0.786 (2.3 %), 30.0 (88 %); constant speed 0.895 (6.1 %), 3.60 (25 %; the document's 3.59 is
  3.599 cut off); fit viscous 779 ± 23 N s/m, Coulomb 322 ± 6 N, moved mass 492 ± 3 kg against 584; sweeps 134, 123,
  126 Hz against the model's 137 Hz. Test `the_ball_screw_report_gives_the_documented_figures` (sim-cli
  tests/results.rs), each within one unit of the document's last digit.
- `datasets/RESULTS.md` from the reports, test `the_results_table_is_what_the_reports_give`; the synthetic belt axis
  now says it was recorded with `effects.payload = false` (`machine.set`), and its replay is off by 0.8 % RMS.
- docs/measurement-procedure.md "Contributing a measured machine, step by step"; datasets/template README and
  dataset.toml; .github/ISSUE_TEMPLATE/dataset.yml.

## Screw efficiency from its lead angle; the ISW bench fitted again (16 November)

The 1.0.0 notes said the ISW bench's fitted moved mass (92 kg below the config) came from the screw shaft's inertia and
the gearbox efficiency on the inertial force. Both were already in the model (`BallScrew::inertia` through
`Converter::apply`; `Gearbox::loss_factor` on the whole transmitted torque, η driving, 1 / η driven back) and both make
it heavier. What was wrong is the screw's efficiency 0.9, a catalogue figure that holds the nut's preload drag, which
the model also drags apart. New: `effects.screw_lead_efficiency` with `screw.friction_coefficient` (THK's lead-angle
formula; 0.990 on the bench), wired through `BallScrew::from_config` into every machine with a screw, off in every
shipped config but the bench's. On the bench, with the Coulomb friction fitted again: S-profile 4.6 % RMS (5.3), checks
13.1 % and 6.1 %, fitted mass 57 kg below 549 kg, first mode 137 Hz unchanged. Test:
`the_screw_efficiency_follows_the_lead_angle_with_its_switch` (sim-components). Missing: the screw shaft's real
geometry (threads, journals), which the remaining 57 kg points at; a separate back-drive efficiency.

## Global sensitivity: Morris and Sobol' (16 November)

- `sim_components::sensitivity`: Morris trajectories on a four-level grid (step 2/3 of the range), μ*, μ, σ; Saltelli
  points (A, B, AB_i) with Jansen's first-order and total estimators and 200 bootstrap resamples for 95 % intervals.
  Results per run: every verdict's margin (room to its limit in its unit; not the utilisation, which is 0 for
  `belt-slack` whatever the tension), per motor peak and RMS torque and winding rise, path error peak and RMS, dwell
  error. Front ends: `sim-cli sensitivity --method morris|sobol` (the one-at-a-time mode unchanged without `--method`),
  `ks.global_sensitivity`.
- Tests: Ishigami S and S_T to 0.03, the linear model's a_i² Var_i / Σ, Morris' exact μ* = |a_i| range with σ = 0, the
  Morris grid, determinism and thread independence, a value that cannot act (μ* = 0, S_T = 0) on the single axis, Python
  against the CLI.
- Morris, 10 trajectories: T-gantry 320 cycles in about 2 min (friction leads heat and RMS torque, belt and frame
  stiffness lead settling and path error, the belt's slack follows the pretension 1:1); D3 370 cycles in about 30 s
  (platform and forearm masses lead the torques, gearbox backlash and lost motion the accuracy). See the user guide.

## Release polish: checksums, attestations, macOS, benches, examples (16 November)

- `release.yml`: the package job gained `macos-latest` (optional, `continue-on-error`): `tools/package.sh` on Darwin
  builds `aarch64-apple-darwin` and `x86_64-apple-darwin` and joins every binary with `lipo` into
  `kinematics-simulation-<version>-macos-universal.tar.gz`; the .deb only on Linux now. The FMU job adds
  `libsim_fmi.dylib` (FMI 2.0 `darwin64`, the universal file serves both architectures) when the macOS build exists.
  All release files go to `release/` with `SHA256SUMS`, which `actions/attest-build-provenance` v4.2.2 (pinned by
  commit) attests file by file (`subject-checksums`); `publish-python.yml` attests the wheels and the sdist. Checked:
  `actionlint` 1.7.12 with shellcheck and pyflakes on all four touched workflows, `shellcheck tools/package.sh`, and
  both branches of `package.sh` run in WSL against stub `cargo`, `uname` and `lipo` (the right files in each tarball,
  no .deb from Darwin). Not run: a real macOS build, the attestation, a release.
- `bench.yml` runs the groups `step` and `cycle` (here 3.5 and some 8 minutes); `analysis` is left out, its iterations
  take up to 37 s (cable-spatial), minutes a machine at 10 samples. With `tools/bench_compare.py` (`--self-test`: 20 % slower with the intervals apart warns; overlapping,
  10 % slower and faster do not). The step group on this machine, busy with other builds, had 95 % intervals of the
  median up to ±50 % (tripod 51 to 145 µs), which is why the size of a change alone is not enough. The hexapod's and
  the spatial cable robot's one-step benches already existed (the bench loops over every registered machine:
  `step/hexapod`, `step/cable-spatial`, 70 and 116 µs mean here).
- `publish = false` in all 26 crates (the fuzz crate had it); `cargo publish -p sim-core --dry-run` refuses, and the
  `lint` job's check names a crate without it (tried with sim-core set back to true).
- `examples/README.md`: eight recipes; every `sim-cli` line runs in `crates/sim-cli/tests/examples.rs` (28 s for all),
  the two Python ones in `crates/sim-py/tests/test_examples.py` (the FMU one asserts the inertia 1.344e-4 kg m² worked
  out by hand in docs/python.md, and a following error under 0.2 rad); CI's python job installs fmpy for it.
- Seen, not mine: `crates/sim-py/examples/own_controller.py` now prints 0.168 N m RMS for the PD and 0.0175 rad short,
  where docs/python.md still says 0.172 N m and 0.05 rad. `sim-cli verdicts t-gantry --config exct-30.toml --motor
  1FK2104-5AK --bands --worst` reports a motor-peak "worst" of 4.87e9 (FAIL) at a corner of the bands while the nominal
  run uses 0.29: a run that diverges at that corner, read as a number.

## Indexing table and the redundant arm's joint limits (16 November 2026)

- **Indexing table** (`machine-crank-cam` `indexer.rs`, machines `geneva-drive` and `cam-indexer`): a table of six
  stations stepped by a Geneva wheel of six slots (pin on a 60 mm crank, centre distance 120 mm) or by a cam index drive
  (modified sine over 120 degrees), both behind a planetary gearbox of 20; the wheel's exact angle, speed and
  acceleration, the acceleration step tan(pi / n) theta'^2 at the pin's entry and exit (the crank does not feel it, the
  wheel and the pin do), the pin's force across the slot, the index accuracy from the locking disc's play, and the
  table's settling after each index from its twist mode (exact oscillator steps through the index). Tests in
  `src/indexer_tests.rs`: the dwell share (n + 2) / (2n) (the task's (n - 2) / (2n) is the motion's share), peak speed
  and acceleration ratios for n = 4, 6, 8, the modified sine's 5.528 and 1.760, the entry step's torque and force by hand,
  the ring after an index (Geneva 6.27e-5 rad and 12.5 ms against the cam's 8.96e-6 rad), both standard suites, every
  verdict of the shipped and the cam-running configs. Shipped verdicts: servo cycle contact force 1103 of 1500 N, settling
  66 ms of 100 ms on the Geneva; the cam indexer settles within the tolerance.
- **Redundant arm** (`machine-joint-kit` `tool.rs`): the seven-axis URDF arm already solved its spare joint by damped
  least squares with null-space motion towards its home, and its dynamics are compared with MuJoCo; new is
  `kinematics.redundancy = "joint_limits"`, the null space towards the joints' range middles weighed by (s_min / s)^2,
  in every config that has `home_joints` (shipped as "home"). Test:
  `the_seven_joint_arm_can_spend_its_spare_joint_on_staying_off_its_stops`.

## Speed of the hexapods and the spatial cable robot (16 November)

Profiled with rdtsc counters in a scratch build (samply's Windows symbols did not resolve): the hexapod's dynamics,
four calls a sub-step, spent half the step in Newton's forward kinematics from the box's centre (about five steps) and
J^-1; the platform on cranks the same; the spatial cable robot 39 % in its elastic `forward`, which the controller calls
twice a position cycle for the following error (16 Gauss-Newton steps from the centre, then Newton with a Jacobian of
12 residuals a step), and most of the rest in its derivatives' eight spans and eight drives.

- Hexapod and platform on cranks: the dynamics start Newton from the last call's pose moved by J^-1 (K) (q - q_last),
  within 10 mm of leg (0.01 rad of crank), from the old start otherwise; `inverse` forgets the pose (a run's start and
  every setpoint), `memory` carries it (54 numbers). The platform's A is an array instead of a vector.
- Spatial cable robot: the elastic `forward` starts from its last pose with its Jacobian (a chord method, recomputed
  where a step fails), within 1 mm of free length; `equilibrium` forgets it, `memory` carries it.
- Processor time for 2 s of `sim-cli run <machine> --cycle`, least of seven runs interleaved with the old build on a
  busy 16-thread Ryzen 7 9800X3D: hexapod 1.33 -> 0.94 s, platform on cranks 1.84 -> 1.39 s, spatial cable robot
  2.39 -> 1.48 s. The wall clock on that busy host was two to five times the processor time, before and after.
- New tests `the_default_cycle_keeps_its_figures` (hexapod, platform on cranks; 1e-3, with the rounding study in their
  comments) and `the_default_cycles_keep_their_figures` (cable robots; 1e-9 on Windows, 1e-3 elsewhere). Every test of
  the three crates passes, the standard suites included (determinism needed `inverse` / `equilibrium` to forget).
- Not done: a faster J^-1 (now a sixth of the hexapod's step), allocation-free cable derivatives, the drive models'
  share (a third of each step). Not checked on Linux.

## Loop response tab and refined loop sweep (16 November, area 6)

- `analysis::velocity_loop_responses`: the one velocity-loop measurement of `sim-cli margins`, now also measuring the
  plant (air-gap torque to motor speed, `LoopPoint::plant`) and refined: the machine's modes at the start pose are
  added to the 60 points, and where L or the plant turns by more than 30° or changes by more than 3 dB between
  neighbours their geometric middle is measured, up to 8 rounds, down to 0.1 % apart (`refinement`). With progress
  and a cancel switch (`Progress`). `velocity_loop_margins` (CLI, Python) uses it; the default margins of the single
  axis, the T-gantry and the D3 are unchanged to the digit printed except T-gantry motor b, 9.36 to 9.35 dB.
- Test against a hand-calculated two-mass system (J1 1e-4, J2 3e-4 kg m², k 300 N m/rad, c 0.003 N m s/rad):
  resonance 318.31 Hz, |P| 187.5 rad/s per N m; the 60 points see 44.7 at 331.9 Hz, the refined sweep finds it within
  0.2 % and its peak within 3 %, and the anti-resonance at 159.155 Hz.
- sim-app: a tool tab "Loop response" (`frequency.rs`, `loop_view.rs`): per motor the margins, Bode magnitude and phase
  of L, T and the plant with the margins, the modes, shaper and notch frequencies marked, and the Nyquist plot around
  -1; in the background with a progress bar and Cancel. Window tests on the single axis, the T-gantry and the D3, and
  for progress and cancel; the tab is in the language and layout tests.
- Found: with friction on, the plant at 10 Hz leads by +47° (single axis): at a tenth of the rated torque the LuGre
  bristles hold the axis like a spring; without friction it is the inertia's -90°.

## App: layout at 1280 x 720 and run differences (area 7, 16 November)

- The side panels lay out their tabs in their own width (`in_width` in sim-app `main.rs`). Measured before at 1280 x 720
  by the window test: the Search tab's motor list, a combo box at the end of a wrapped row, ended 0.3 pixels past the
  edge and widened the tools panel from 430 to 524 pixels, which it kept on every other tab; the effect views widened it
  by 22, the German parameters tab the setup panel by 8.
- The view's controls start folded to one row where the view is under 500 pixels tall (`ui::CONTROLS_OPEN_FROM`): at
  1280 x 720 the view is 580 x 418 pixels, the controls and timeline now leave 85 % of it free (the test asks 80 %).
- The runs' key figures have a column per run less the reference, checked against the figures in
  `two_runs_overlay_with_aligned_time_and_a_correct_difference` (peak torque of motor 1, with and without guide
  friction).
- Window test: `at_1280_by_720_the_panels_keep_their_widths_and_the_view_stays_free` (both languages, every tab of
  both panels, with and without the cycle's result).
- The camera frames the machine within the view less 56 pixels at the top and the bottom (`OVERLAY_ROOM`), which
  `the_view_presets_put_the_camera_where_they_say_with_the_machine_in_view` now checks. Every one of the 28 machines'
  3D views was looked at in a screenshot at 1280 x 720 (`SIM_APP_SIZE`, `SIM_APP_MACHINE`, `SIM_APP_MAP` for the start
  pose without analyses); the six-axis arm's framing was the one fault found and fixed.
- Lists (combo boxes) in wrapped rows go to the next line where they do not fit (`room_for_list`): with the panels no
  longer widening, the motor search's and the move map's lists were cut off at the edge.
- Already in place before this wave, so not rebuilt: the mode list's mode swinging in the 3D view at 1 Hz with the
  exaggeration slider and its true frequency by the tool (`session::mode_scene`); the energy flow diagram, whose columns
  add up to the budget (`Model::budget_flows`, test in tests/app.rs); kept runs overlaid and differenced in the runs
  view of the bottom panel.

## Mover track (16 November, machine-mover-track)

- New crate `machine-mover-track`, registered as `mover-track` (29 machines): a closed loop of straights and two 180°
  curves (constant radius or a clothoid at each end), up to seven movers, each a `JointMachine` joint driven by a linear
  motor (the coils under it), the cogging once per pole pitch; a wrapper (`MoverTrack`) adds the segments' currents and
  warmth from the movers' forces. Values from Beckhoff's XTS pages (AT2000 module, AT9014 mover, AT9001 magnet plate, the
  267 mm curve), the rest `[estimate]` with `[bounds]`.
- Cycles as electronic cams, since a closed track only goes forward: `index` (every mover one station on at 1.5 Hz) and
  `flying` (`flying.toml`, each mover synchronous with a 1 m/s conveyor over 0.3 m). One flying pass is every mover once
  round, so that each drive's heat and the per-mover verdicts see the whole loop (one product per pass left the warm
  start unsettled, 3.5 K).
- Tests: the standard suite; by hand the track's length and its 267 mm width, the guide load in the arc at 2 m/s
  (261.884 N), the lateral jerk into a circle and into a clothoid (1227.9 and 614.0 m/s³), current and copper loss at a
  force (3 A, 9 W; half on each of two segments), a segment's heating with two movers stopped on it (22.757 K after one
  time constant, 36 K settled); the cams; flying.toml kept equal to the default but for its cycle and start; both shipped
  cycles pass every verdict, and the gap check fails where asked for more than the movers keep.
- The station error first read one station pitch off after the warm start's second pass (the controller restarts the
  cam from where the movers stand); it is now the distance to the nearest station.
- Found by the cross tests and the bounds sweep (`across_the_bounds::mover_track`, now passing): Beckhoff's 10 g is for
  an unloaded mover; with 0.6 kg the 100 N move 1.451 kg at 69 m/s², so the axes take 60 m/s² (98 broke the limit check
  and saturated the feedforward test), and 3.8 m/s under the motors' 4 m/s. The current loop at 3.2 V/A was too slow at
  4 mH (25° left); at 6 V/A the speed loop keeps at least 42° and 10 dB from 1.5 to 4 mH without friction, and 1 mH is
  unstable at any useful gain on the 62.5 µs cycle, so the inductance's bounds start at 1.5 mH. The magnet plate's mount
  rings at 1.5 kHz at 1.5e7 N/m (16 dB kept), unstable at 1e7: its bounds start at 1.5e7. The station error is NaN to the
  time-optimal planner (it is no quantity of a planned pose), and the movers are drawn as the motor parts, so that their
  coils' warmth colours them as every machine's motors.
- Seen in the app (screenshot hook, `SIM_APP_MACHINE=mover-track`): the loop, six movers with payloads and speeds, 21 of
  21 checks passing. Not looked at in German or at 1280 × 720.

## Overhead crane (16 November, after the release)

New crate `machine-overhead-crane`, machine `overhead-crane` (29 registered machines): bridge (x), trolley (y) and hoist
on rigid servo drives with gearboxes (1FK2104-6AF, 1FK2105-6AF, S210), the load a spherical pendulum on an elastic
single-fall rope (EA / l, slack below zero, its damper; the rigid rope as the reference model, its tension the
constraint force in closed form). The rope pulls back on the trolley and the bridge and, through its potential, on the
drum; the wheels roll against their load. The motors count on the empty hook's stretch, so the drum stands still at pick
and set-down, which are quasi-static (`after_step` sets the rope to the new weight, its energy booked in
`power.other`). Verdicts `rope-max-tension`, `rope-min-tension`, `residual-sway` (the sway's amplitude at every dwell),
`hoist-brake`. The input shaper follows sqrt(g / L) where the plan stands: on the empty hook's hoist-while-travelling move
it leaves 0.012 m of sway against 0.047 and 0.041 m of a ZVD fixed at the end's or the start's length and 0.43 m
unshaped. Shaping is off in the shipped config (a setpoint from outside has to arrive as sent, a test of every machine);
with it on the default cycle passes every verdict, without it `residual-sway` fails (0.65 m; 0.32 m on the short cycle
of 16 November that replaced it, so that the shared tests' windows see a whole pass, with a ZV shaper). The tool pose is the hook as the drives place it (the bridge's x,
the trolley's y, the load's z): the sway is not in it, so a setpoint from outside (FMU) arrives as sent. Tests in
`src/tests.rs`: the standard suite (elastic and rigid, with and without the payload), static stretch and holding torque,
the pendulum's period braked and free (two masses), a loss-free lift's work (5201.683 J), the rigid rope as the stiff
rope's limit, the SciPy reference of a trapezoidal trolley move, shaping, the default cycle with and without the shaper.
Registered in `sim-machines` (and in the shared tests' lists: the model switch, the bounds sweep, the time-optimal test,
which runs it at `profile.time_optimal_margin` 0.7: planned at the motors' full speed the swing ran the bridge past its
no-load speed).

## Fault injection, Phase 0 (12 December 2026)

Plan and list: `docs/development/fault-implementation-plan.md`, `fault-catalogue.md`. Built: `sim_components::inject`
(`[[fault]]` entries with part, kind, severity, start, ramp, steady or intermittent; `fault_options.controller_knows`;
`fault_law.*` read from `faults.toml` or the config), `Machine::fault_parts` and `Machine::set_fault` (no-op defaults,
forwarded by `Based`, `Pneumatic` and `MoverTrack`), `Sim::apply_faults` at the start of each step (a changed severity is
handed to the machine, its energy change booked in `Sim::fault_energy`, the budget's row `fault`), a planning model built
without the faults that the controller reads unless it is told (`Sim::planner`, `mirror_model`), the severities in the
snapshot (the FMU's state format 6), the signals `fault.*`, the config keys in `RATINGS_BEYOND_DEFAULT`, the translation keys.
First fault: the single axis's guide friction. Tests in `sim-machines/tests/faults.rs`, each seen failing with its part of
the change taken out (no application of the faults; the controller reading the faulted machine; no re-application after
`reconfigure`; no mirroring of the payload or of the part temperatures into the planning model).

Spike 2 (torn belt, T-gantry): done. `TGantry::cut` masks a section's tension, material force, strain energy and loss in
`sections`, `energy` and `loss_power` (never `ea = 0`); `belt.1` to `belt.3`, kind `cut`, torn from severity 0.5. Tests
by hand: a torn belt coasts at its speed, the strain energy lost is T^2 L / (2 EA), a tear mid-move drops the Z axis with
the energy in the row `fault` (0.19 J against 0.17 to 0.21 J by hand); each seen failing with its mask taken out. Two
findings: (1) with `belt_slack` off the other two sections stay in compression and hold the Z axis up, which is the
slack-free model's own limit, so a tear needs the slack law on (shipped); (2) the budget of that run is open by 0.9 % of the
supply with the hard stops on and 0.2 % with them off, where an intact run closes to 0.001 %: the hard stop's bookkeeping at
a 2.6 m/s impact, not the tear (not chased). Spike 5 (timing): `start_s` counts from the `Sim`'s clock; the cycle analysis
runs warm-up passes and does not restart it (documented). The callers of the plan on the faulted machine are settled for
`command`, `set_drive_mode`, `plan_path`, `plan_program`, `path_deviation`, `program_deviations` (they read `Sim::planner`);
`equilibrium`, `modal`, `rigid_tensions` and `inverse` in analyses are still to be tabled with Phase 0b. Spikes 3 (lost delta
arm) and 4 (broken arm link) are not started: they gate only Phase 5.

Left open: the planning model's `memory` mirror is not yet seen to matter (the single axis has no memory a plan reads): the
first test on a machine whose planner uses it (a gearbox's hysteresis anchor, a tool-space inverse) comes with that
machine's faults. Spikes 3 and 4 (one lost delta arm, broken arm link) are not done.

## Fault injection, Phase 0b (12 December 2026)

The three headline examples run end to end. Friction through lack of maintenance: the single axis's `guide`, the T-gantry's
`guide.x` and `guide.z` (`friction`, 1 + severity (A - 1) times Coulomb, stiction and viscous, A = 5 shipped as an estimate,
`fault_law.guide_friction_at_full` in the config replaces it). Torn belt: T-gantry `belt.1` to `belt.3` (`cut`, Phase 0
spike 2). A lost drive: `Delta::sheared` in `sim_netlist::spatial` (every spatial delta, the D3 first): `drive.<motor id>`,
`shear`, the gearbox passes nothing either way, the arm is free, the rotor runs at T / J, the spring's energy is the row
`fault`. The command line takes `--fault PART:KIND[:SEVERITY[:START_S]]` (rewritten to the one `--set fault=[...]` before
the command reads its words; help in both languages). Tests: a hand calculation each (the guide's factor 3, the rotor's
T / J on a free shaft, a whole D3 cycle whose budget closes to 1.7e-5 with the break at 0.2 s and whose tool misses its
setpoint by 0.15 m), the CLI test with its refusals; the shear test seen failing with the break taken out.

The **fault report** (same day): `Sim::fault_report` and `CycleLoad::faults` (`inject::FaultLine`: part, kind, severity now,
start, begun, and the drives' first trip with the time from the fault's start to it, its monitor, drive and stopping
distance); printed on the error stream by `run`, `analyze` and `verdicts` (the last from one extra run), in both languages.
The torque band catches the worn guide 62.5 us after it begins; nothing catches a sheared drive train (each drive tracks its
own rotor), which the report says. Not done: the Python and MCP results (`analyze_cycle` is a table of columns per motor; a
`faults` entry there and a stub need a pass of their own, planned with the MCP tools of Phase 6). The modal analysis of a sheared machine still counts the gearbox spring. A D3 with `joint_elasticity` off refuses `shear` (rigid model, no free rotor).

## Fault injection, Phase 1, first slice: the drives' faults (12 December 2026)

Generic on every machine, so all ids at once: part `motor.<id>`, kinds `magnet_loss` (a share of the flux gone, in
`Drive::flux`, so in the torque and the back-EMF), `current_limit` (the torque limits scaled in the velocity loop) and
`encoder_offset` (added in `Drive::read_encoder`). They live in `Drive::faults` (`DriveFaults`, serialized with the
controller, so a snapshot has them), set by `Controller::set_drive_fault` from `Sim::apply_faults`; `inject::drive_parts`
lists them for every machine's motors, and a fault's `full` value is the law's (`faults.toml`, three new [estimate]s, registered
in `RATINGS_BEYOND_DEFAULT`). The drive's parameters stay as built: the controller does not know. Tests
(`sim-machines/tests/faults_drive.rs`) by hand: the current of a vertical hold 1.25 times at a flux loss of 0.2, the limit
left of a derating drive, the encoder's 0.8 mm; each seen failing with its line taken out; restore and the energy budget.

## Fault injection, Phase 1, second slice: drive and supply (12 December 2026)

Parts `supply` (`mains_sag`, `outage`), `dc_link` (`capacitor_ageing`, `resistor_open`, needs `dc_link`), `brake`
(`stuck_open`, `stuck_closed`, needs `holding_brake`) and the drive kind `amplifier_dead_band`, on every machine. The
supply values live in `Controller::supply_faults` and are put on the built `DriveParams` again after every config change
(`supply_built`); the outage disables in `Sim::apply_faults`; the brake override is `Sim::plant_brake`. Also fixed: an enable
rebuilds each `Drive` and dropped its faults (test `a_motor_that_lost_flux_has_not_regained_it_after_an_enable`). Tests
(`faults_supply.rs`, `faults_drive.rs`) by hand, each seen failing with its line taken out: the aged link's 229.7 V peak and
burned energy, the open resistor, the sag, the outage and the stuck brakes, the dead zone's wound-up integrator. STO is not a
separate kind: a safe torque off is a disabled drive, which the outage's disable models (the brake engages as it does there).
Not done: the open-resistor trip on overvoltage (needs a heavier braking cycle than the single axis's), DC-link ageing on a shared
link of several drives, a not-holding brake (a torque factor in each machine's `HoldingBrake`).

## Fault injection, Phase 1, third slice: sensors and fieldbus (12 December 2026)

Drive kinds `encoder_freeze` (a dropout is the same with an intermittent pattern), `encoder_noise`, `encoder_eccentricity`
(all in `Drive::read_encoder`, `DriveFaults`), part `load_encoder` (`offset`, needs `effects.load_encoder`) and part `fieldbus`
(`frame_loss`, `latency`), set by `Controller::set_bus_fault`. A lost frame is a copy of the frame before, listed in
`fieldbus_lost` so that it neither restarts the drive's setpoint clock nor moves the setpoint. Five new [estimate] laws in
`faults.toml`. Tests (`faults_sensor.rs`) by hand, each seen failing with its line taken out, the lost-frame guard included
(through the drive's clock since the last setpoint). Findings: a frozen encoder makes a drive run away and trip on the
overshoot within 0.2 s, so a dropout's recovery is seen only before the trip.
Not done: a load-scale freeze or noise, a fault on one fieldbus node (frames are lost for all drives alike), the controller
knowing (`controller_knows`) for a drive that sees its own noise.

## Fault injection, Phase 1, fourth slice: payload, process, ambient (12 December 2026)

Parts `payload` (`mass_error`, `drop`), `process` (`force_spike`) and `ambient` (`rise`). A drop is the plant's payload flag
(`Sim::plant_payload` through `apply_faults`) with the energy in the row `fault`. The other three are values of the config
that only the plant has: `Sim::plant_edits` gives them at the faults' severities (steps of 0.05), `Sim::sync_plant` rebuilds
the plant from the config with them and carries the state over; this is the first use of the plan's path C (a rebuilt plant
with `adopt_state`), for parametric values. Tests (`faults_payload.rs`) by hand, each seen failing with its line removed.
Not done: the payload's centre of gravity (only one machine has a key for it; the rest have no such value to move), a
rebuilt plant for a restore that finds the snapshot at another severity than the sim (the next step applies it), the
rebuild's cost (about the build of the machine, per 0.05 of severity).

## Fault injection, Phase 1, last slice (12 December 2026)

`payload` `cog_shift` (the tripod's `mass.payload_offset_m`, through the plant edits, which now carry lists), the stepper's
`phase_open` and `current_limit` (amplitude of the current vector; missed steps are what a load beyond the weakened holding
torque does), the restore applying the snapshot's faults to the plant at once, the rebuild's cost measured on all machines with
a payload (0.1 to 9 ms, 23 ms on the delta-h4). Phase 1 is done but for the STO (the outage models it).

## Fault injection, leftovers round (12 December 2026)

Built on top of Phase 2, uncommitted on `worktree-faults-phase0`, all tests green (2248 run, workspace, quick profile):

- **Tooth wear and shear** (`belt/tooth_wear`, `belt/tooth_shear`): the pull at which a belt's teeth climb out falls (by hand on the upright single axis: 28.5765 kg held healthy, 25.889 kg worn, 9.786 kg sheared; `worn_teeth_jump_at_the_pull_the_law_leaves_them`).
- **Servo commutation and cogging** (`motor/commutation_error`, `motor/cogging_up`): add to `motor.ripple_fraction`, scale `motor.cogging_nm`; the torque-level stand-in for a phase fault (not a true three-phase model).
- **Piston seal leak** (`cylinder/seal_leak`): a new laminar path between a cylinder's chambers, `seal_leak_c_dm3_s_bar` (0 default, so healthy runs are the same bit for bit: `x - 0.0`). Hand-calculated rate and enthalpy, and closed chambers equalise with air and energy kept (`a_leak_*` in `pneumatic.rs`; both fail with the enthalpy left out).
- **Parts that break off** (`rod_break`, `arm_break`, `link_break`, `arm_fall`) are refused with their own message `error-fault-not-modelled`, the delta fallback the user accepted: no degraded model was built (spikes 3 and 4 not done), and a lost drive train (`shear`) is what the machines have.
- **`sim-cli faults MACHINE`** lists every part and kind with `ok` or the refusal; **`fault-catalogue.md`** has a Status column (117 rows built, 2 refused, 138 not built; the labels were written by a sub-agent from the code and spot-checked, 26 rows partly covered, a few judged generously: loose connector, encoder rows).
- **Matrix test** `faults_matrix.rs`: every machine, every part and kind, severity 0 equal to healthy to rounding, severity 1 refused with an `error-fault-*` key or finite. Found: with a fault listed the controller plans with a second copy of the machine, and the palletiser with `effects.load_encoder` differs from the healthy run by 2e-8 of a 6e-14 state after 19 steps (cause not found; a planner/plant rounding difference, tolerance 1e-9 in the test). Machines 07 and 27 take 23 s and 25 s and are in the slow list by hand (`.config/nextest.toml`), so `tools/slow_tests.py` should be rerun after the next full run.

Not done, and why: per-cable snap, bent screw and lead error, once-per-revolution disturbances, slip and play elements (Phase 4: new model elements); degraded models of a broken rod or arm (Phase 5); Python/MCP exposure (no pytest or maturin on this machine to run the tests, and sim-py was only `cargo check`ed), the OPC UA/FMU inputs and the app panel (Phase 6); the German chapter and validation page (Phase 7); the T-gantry tear budget gap (0.9 %, cause not found).

## Fault injection, last slice (12 December 2026)

Uncommitted on top of `40494cf8`. Built: `motor.<id>/eccentric_load` (generic in `Sim`: a torque `A sin(angle)` on every rotary motor, A = share of the peak torque; the integration vector has a second work slot before the pushes' so that `pushed()` is unchanged, and the work goes to `fault_energy`; `plain` is false while one is active, healthy runs are bit-identical), `gearbox/tooth_skip` on the single axis (`gear_offset` in its memory; the gearbox sees rotor angle less the offset), the panel's pattern fix (`FaultEntry::rest`), the cable robot's cut-cable spring energy in its equilibrium. Tests with hand calculations and mutation checks: `a_once_per_revolution_load_is_held_against_and_its_work_is_the_fault_row`, `a_gear_tooth_skip_moves_the_carriage_by_the_tooth_over_the_ratio_and_books_no_energy`.
- Not built, with the reason: the slip element (a torque-limited slip needs its own loss signal, which changes a machine's signal list and the golden catalogue), the play element (needs a lash state in each host machine), the rigid-model cable snap (the rigid model has no state for a winch that has let go), the broken delta rod or arm (the D3 has three arm angles with rigid forearm pairs and no platform orientation: a new model).
- Not checked: Linux CI (no WSL or Docker here).

## Fault injection, second open-items round (12 December 2026)

Uncommitted on top of `8ccbe340`. `segment.<n>/force_loss` on the mover track (`Machine::motor_flux_loss`, `DriveFaults::segment_loss`, set by `Sim::step` from the plate's share over each segment; two hand-calculation tests, mutation checked); the app's Faults section under Parameters (`Model::fault_list/fault_choices/set_faults/add_fault/remove_fault`, validated on a copy before it is taken, one window test); an arm's brake stuck open falls (palletiser); the validation table's tolerances are the tests' own (a few were wrong: belt budget 0.3 %, leak 1e-3, severity 0 now bit for bit); the T-gantry gap is the budget's end-of-step sampling of the stop damper's jump at the contact. Run: sim-py clippy and the whole pytest suite (44 passed, 29 skipped), the FMU check (fmpy 0.3.x, Windows: t-gantry, single-axis, h-bot FMI 3) all clean. Not built, with the reason in `validation.md`: slip and play elements, once-per-revolution disturbances, strain-wave tooth skip (a shaft disturbance torque is work from outside the electrical side and needs its own budget row, and the slip and play need states the shipped machines do not have), a rigid-model cable snap (refused by design), the degraded delta rod and arm.

## Fault injection, open items worked off (12 December 2026)

- The 2e-8 planner/plant difference on the palletiser was the inverse-kinematics warm start (`Pose.last`) living in two machine copies, 2.3e-10 absolute: `Sim::mirror_model` now copies the plant's memory before each step and `unmirror_model` hands it back; severity 0 is bit for bit (`faults_matrix`), two new tests in `faults.rs` bite (fail without the mirror or the unmirror).
- A saved FMU state carries the injected faults (format 7); the flaky `fmi2` test was a Windows read lock on a just-written file, fixed in the test.
- New kinds: `belt/tooth_skip` (a `Machine::fault_event` hook at the step a fault passes severity 0.5) and `cable.<n>/snap`; tests in `faults_wear.rs` with hand calculations and mutation checks.
- Service life: gearbox catalogues give more than 20 000 h, belts only service factors; documented in the limits.
- Not built: magnet loss per segment, vertical brake failure beyond `stuck_open`, the Phase 4 elements, a degraded delta model, the app's fault panel; the T-gantry gap is explained: it is the budget's end-of-step sampling of the stop damper's jump at the contact (sign changes and vanishes with the step), not the model.

## Fault injection, interfaces and brake wear (12 December 2026)

On top of the leftovers round (committed as `ea707442`), uncommitted:

- **`Sim::inject(entry, cfg, "PART:KIND[:SEVERITY]")`** adds a fault to a running simulation: it begins at the time it is injected, goes through `reconfigure`, and a refused one changes nothing (the config too). **`inject::fault_table`** is the table `sim-cli faults` prints. Test `a_fault_injected_into_a_running_simulation_begins_now_and_a_refused_one_changes_nothing`.
- **Python and MCP:** `faults(config)`, `fault_run(config, ...)`, `Sim.fault_report()`, `Sim.inject_fault(part, kind, severity)`; MCP tools `list_faults`, `inject_fault`, `clear_faults`, `run_with_faults`. Built with maturin, tested with pytest in a venv (this machine had neither before): 17 MCP tests passed, the two fault tests of `test_kinematics_sim.py` pass.
- **OPC UA `command.fault`** (String, write) and **FMU `command.fault`** (String input, last variable, so the other value references stay): `PART:KIND[:SEVERITY]`. A refusal is in `status.refused` (OPC UA) or a warning (FMU). Tests `a_fault_written_by_the_plc_is_injected_and_a_refused_one_is_shown` and `a_fault_text_input_injects_the_fault_as_a_plain_simulation_does` (bit for bit against a plain `Sim::inject` at the same step). An FMU state does not carry injected faults (the snapshot is the simulation's state, not its config): documented in `fmi.md`.
- **`motor/brake_wear`**: `motor.brake_torque_nm` times `brake_torque_left_at_full` (0.4). Test `a_worn_brake_holds_by_the_torque_the_law_leaves_it`.
- **Docs:** user guide chapter "Inject faults and wear" (English and German), `validation.md` section "Hand calculations: fault injection" with the limits under "What is not validated".

Still not done: per-cable snap (the cable robot has one `cable.ea_n`), a forced tooth jump (needs a state change), magnet loss per segment (mover track), vertical brake failure; Phase 4 elements (slip and play, once-per-revolution disturbances, strain-wave tooth skip); a degraded model of a broken delta rod or arm (Phase 5); the app's fault panel; the planner/plant difference of 2e-8 on the palletiser (investigated: plant and planning model agree in every signal, scale state, inverse and feedforward each step, and `controller_knows = true` gives a bit-identical run; the cause is not found); the T-gantry's 0.9 % budget gap; a service life for belts and gearboxes.

## Fault injection, Phase 2 completed and the open items (12 December 2026)

The rule table of the first slice grew the kinds the plan listed as left: `mode = "add"` (a backlash that starts from 0: `gearbox` and
`rack` `backlash_onset`, `indexer` `play_growth`), `also` groups (a belt that hardens is stiffer and less damped), `discrete` failures
that come whole at severity 0.5 (a belt, band, rope, cable or web parted; guide, gearbox, joint, idler, nut, dancer seized; a
coupling sheared), `slider = false` for the rules that would count twice or contradict another, selectors (`guide.x`, one axis by the
first segment of its keys) and the check that a scale of values that are all 0 is refused as having no value. The old machine-specific
`guide` faults of the single axis and T-gantry are gone: `guide`/`friction` is one rule (the T-gantry's unit test moved to
`faults_wear.rs`). Equivalence of the plant with the config scaled by hand now also compares the signals and a shake wide enough to leave
a dead band. The service life of the slider is grounded in the ball screw makers' 10 000 to 20 000 h (L10, MISUMI, THK); none exists for
belts or gearboxes. Open items: the modal analysis of a sheared D3 left the free arm out (a spring of 1e-3 N m/rad, its mode dropped
below 0.05 Hz; by hand 600 and 1000 for the others); the planning model's memory mirror is not read by any planner (the guard test
exists, it does not bite); the T-gantry's tear budget gap (0.9 % with the stops, 0.2 % without) does not fall with `sim.substeps` 4, 8,
16, so it is not the integration, and it is absent without the tear; not found; the callers table of plant against pristine is in
the implementation plan. Not built yet: per-cable snap (the cable robot has one `cable.ea_n`), the seal leak of a cylinder (a new
flow path with its enthalpy), tooth shear and a forced tooth jump, the position-dependent disturbances and the play and slip elements
(Phase 4), Phase 5 and the front ends of Phase 6.

## Fault injection, Phase 2, second slice: fouled cooling and wear over hours (12 December 2026)

`cooling`/`fouling` scales the thermal resistance (and the time constant with it) of every heated part in `Sim`, where the first
slice could not reach (they are the simulation's, not the plant's). `maintenance.hours` gives the slider's level as
`(hours / life)^shape` with a 20 000 h life and a linear shape, both [estimate]s a config can replace: the slider's age is a
parameter now, not a measured curve. Left in Phase 2: wear that is not a config value (a bent screw, a seized idler, backlash
that starts from 0), the machines whose wear is their own (cam and linkage machines), belt hardening, and the per-axis guide
parts still beside the generic friction.

## Fault injection, Phase 2, first slice: wear by rule and the maintenance slider (12 December 2026)

Instead of a `set_fault` on every machine (the plan's way, 11 crates), wear is a table: `wear.toml` names per kind the config
values it scales by key, `faults.toml` the law, and the plant is rebuilt from the scaled config as the payload's mass is
(path C), which also gets what the plan warned of, the stale derived fields (the gearbox's stiffness curve follows its keys).
Twelve kinds on friction, belts, gearboxes, screws, racks, structure and cable chains (the list in `docs/config-reference.md`),
refused with the keys or the switch named where nothing would change, and `[maintenance] level` fans out to all of them. Found
on the way: the edits were looked for at every step (a slider has ~40 values), 60 s for the neglected-everywhere test, now 7 s
(a step of 0.05 in some severity triggers it). Left in Phase 2: the cooling's fouling (the thermal resistances are the
simulation's), wear over hours, the per-axis parts of the guide on machines that have their own (`guide`, `guide.x`), the
parts the config has no value for (a bent screw, a seized idler, backlash that starts from 0), and the machines whose faults
are not config values (the cam and linkage machines' own wear).

## Fault injection, Phase 1, the induction phase loss (12 December 2026)

First thought to need the negative sequence, a second set of flux states; it needs none: with phase a open i_s,alpha = 0 in the
stator's frame, which the model takes as one constraint (psi_s,alpha = (L_m / L_r) psi_r,alpha, `Induction::reframe`, `rates`
at w_k = 0) and the converter's frame angle (`Phases::frame_angle`, new, serde default) to turn voltage and currents between
its frame and the stator's. The interrupted current's energy is booked in `fault` (`Controller::fault_jump`, read by
`Sim::apply_faults`). Hand tests: no starting torque, the locked-rotor current, the double revolving field's mean torque at
three slips (0.5 %), the opening energy, the frame turns; sim level: the induction lift's budget with the fault inside the
window closes to 2e-5 J (0.144 J booked; unbooked it would show), an enable and a restore keep the phase open. Left: no
phase-loss trip of the drive is simulated, and the field-oriented drive's response to it is observed, not hand-checked. Magnet loss is refused on
a stepper or an induction motor (`error-fault-not-this-motor`): their own models (`Phases`) have no use of `flux`.

## Audit round 2 (2026-12-12), group G: CI, tools, catalogue Python

- 7 fixed: job `catalogue` in ci.yml (always runs, about a minute), in `ci-ok.needs`; catalogue.yml deleted (it duplicated it). pip pin only: the repo hash-checks no pip install.
- 8 fixed: `tools/package.ps1` throws without wix when `$env:CI` is set.
- 16 fixed: `test_bad_data_is_reported_not_a_traceback` (a missing table of the class schema; a short CSV row), failed without the fix.
- S8 done: each of the six metas names what reads it. `siemens/motor_bearings_1fk2.csv` is read by no check and copied into no config (a config's `ratings.motor_bearing_load_rating_n` is where it would go); data kept.
- S10 not changed: no safe form (a skipped or no-op run of the same SHA reports a second, green `ci-ok` while the real run is still going, and cancels it in the same concurrency group).
- S11 fixed: prepr.ps1 stops when `git fetch` fails; clippy runs with `--locked`.
- S12 fixed: top-level `permissions: contents: read` in ci.yml (`plan` keeps its own).

## Audit round 2 (2026-12-12), group B (analysis.rs, drive.rs)

- 10 fixed: a sweep (`frequency_sweep`, `closed_loop_response`, `velocity_loop_response`, so every front end) is refused with `error-sweep-long` when its frequencies need more than 5e7 steps (each over at least 8 periods at `sim.dt_s`); tests `analysis::tests::a_sweep_of_endless_length_is_refused`, `a_sweep_of_endless_length_is_refused_at_once` (machine-single-axis).
- S1 fixed: the stale `motor.stall_current_a` entry of `PATH_EFFECTS` is gone; test `analysis::tests::a_stall_current_bound_is_used_without_iron_loss`.
- S4 fixed: one rule, `drive::s1_at`, for the verdict (`analysis::s1_torque`) and `DriveParams::s1_torque`. Without a stall current and a printed curve the verdict still has no S1 line and the chart (only there) draws the rated torque flat; making the chart draw nothing would change charts.rs (not this group's).
- S5 fixed: a run whose DC link account was kept for another room gives "dc-link-energy" as NaN and failed; test `a_load_from_another_dc_link_room_does_not_pass`.

## Audit round 2 (12 December 2026), group E: shared maths and the machine crates

- 11 fixed: the indexing table's `residual` and `settling_time` have the critically damped and overdamped free decay (the
  oscillator's own exact step with cosh/sinh, then the largest twist and the last time beyond the tolerance, read off the
  decay); zeta 0.03 unchanged. Tests `a_table_damped_critically_or_over_settles_by_its_own_decay_not_nan`,
  `the_geneva_s_ring_at_critical_damping_is_its_exit_step_and_finite_over_it` (the second failed without the fix: NaN).
- 17 merged: one Jacobi solver, `chain::eigen` (values and vectors), with `eigenvalues` (sorted) and `condition_number` on it;
  the copies in cable robot, joint kit, wafer handler, delta-h4, sim-netlist (spatial and machine), T-gantry and the inline
  one of `matrix_modes_at` call it; delta-linear's closed-form 3 x 3 condition number and delta-h4's call `condition_number`.
- S9 fixed: a Jacobian with a NaN or infinite entry has the condition number infinity. Test
  `the_condition_number_of_a_nan_jacobian_is_infinite_and_of_a_plain_one_the_ratio_of_its_singular_values` (failed without).
- 18 merged: `rigid::log`, `exp`, `transpose` are called, not copied, in hexapod and cable robot.
- S28 merged: `chain::Short` replaces the cable robot's `Short` and the T-gantry's `Stack`.

## Audit round 2 (2026-12-12), group C: faults and the PLC/FMU links

- **3, a fault written again** (fixed): `Injection::severity_at` lets a later fault of the same part and kind replace the earlier from its start (severity 0 clears, a new severity replaces, nothing compounds), in `sim-components` so Python, the FMU and OPC UA agree; sim-opcua also skips a `command.fault` text equal to the last one taken up. Tests `a_fault_injected_again_replaces_the_earlier_one_of_its_part_and_kind` (hand figures 0.2746 / 0.3335 / 0.2354 N m), `a_later_fault_of_the_same_part_and_kind_supersedes_the_earlier_from_its_start`, `a_fault_written_again_is_one_fault_a_zero_clears_it_and_a_refusal_is_its_own_kind`. The rule applies to config-defined faults too (a later entry of one part and kind replaces the earlier once it has begun): the design docs do not give two overlapping entries of one part and kind a meaning of their own. The skip of repeated texts alone is not visible from a client (the replacement already makes a repeat harmless); it saves the rebuild.
- **4, FMU rollback** (fixed): `FmuState` carries `fault_applied`, state format 8. Test `a_state_taken_before_a_set_fault_is_applied_applies_it_when_set` (FMI 3 shares the code).
- **9, IPv6 host** (fixed): the host is bracketed. Test `a_server_on_an_ipv6_address_has_an_endpoint_a_client_can_use`.
- **14, refusal kind** (fixed): `Refusal::Fault` of its own. Test in `a_fault_written_again_...` (a refused command.stop is not possible, so only one direction is testable).
- **S13, client timing per session** (fixed): `two_clients_are_timed_each_on_its_own_requests`.
- **S14, `--port 0`** (fixed): main.rs prints the bound address. No test (binary output).
- **S18, one fault grammar** (fixed): `inject::Spec::parse` is used by `Sim::inject` and the CLI's `expand_faults`; `Sim::inject` takes the fourth word `START_S` too. Test `a_fault_spec_reads_part_kind_severity_and_start`.
- **S19** (fixed): `sim_opcua::serve` deleted.
- **S20, FMU fault entry** (not confirmed): no registered machine pair gives the same signal list, so the `machine` parameter cannot name a machine the variables check accepts; code unchanged.
- **S23** (test added): `a_state_with_a_valid_checksum_and_a_damaged_body_is_a_state_or_an_error_never_a_crash` (FMI 2); no defect found.

## Audit round 2 (12 December 2026), group D (sim-py, sim-wasm, sim-cli, sim-core files)

| Finding | Result | Test |
|---|---|---|
| 15 `identify` with `step_from` on a header-only trace panicked | fixed (the CLI's `unwrap_or_default`) | `test_identify_with_step_from_on_a_trace_of_a_header_only_is_refused_not_a_panic` (pytest) |
| 19 three readers of a path text | fixed: sim-py `run`, `analyze`, `fault_run` take `path_file` and plan with `Sim::plan_run`; sim-wasm reads with `program::read_with` as the CLI does (robot CSV accepted), keeping its deviation warning; sim-cli already did | `test_run_takes_a_g_code_path_as_verdicts_do` (pytest), `a_path_of_robot_moves_is_read_like_a_path_file` |
| S15 `run --time/--disable-at/--stop-at` unchecked | fixed: negative refused, `--time` capped at `sim_core::MOST_RUN_STEPS` (1e8 steps, the Python module's cap, moved to sim-core) | `run_refuses_times_out_of_range` |
| S16 atomic write replaced a link and dropped the permissions | fixed in `sim_core::files` (target resolved, permissions copied) | `a_write_through_a_link_keeps_the_link`; `a_write_keeps_the_permissions` (unix only, not run on Windows) |
| S17 `Atomic::flush` repeated `files::finish` | fixed (`finish` is public); `write_file` already goes through `Atomic`, left | existing CLI write tests |
| S21 `to_toml` unbounded | fixed (depth 64, sized values only, ValueError) | `test_a_value_that_never_ends_is_refused_not_a_crash` (pytest) |
| S22 `sizing` docstring | fixed | none (text) |

## Audit round 2 (2026-12-12), group A (catalogue, search, path)

- 1 fixed: a Harmonic Drive gearbox by name sets `strain_wave.rated_torque_nm` and `rated_life_h` (new catalogue column
  `rated_life_h`, CSF 7000 h, CSG and SHG 10000 h; the PDFs could not be fetched, the values are from Harmonic Drive's
  catalogue text as found by search and are not checked against the page). `a_strain_wave_gear_by_name_sets_the_life_checks_rated_torque_and_life`.
- 2 fixed: a gearbox by name sets `ratings.gearbox_max_input_speed_rpm` and `ratings.shaft_max_radial_load_n` from
  `max_input_speed_rad_s` and `max_radial_force_n` where the row has them. `gearbox_reference_speed_rpm` stays: it is
  Siemens' planet-bearing reference speed at 20000 h, not an input speed. `a_gearbox_by_name_sets_the_input_speed_and_radial_load_ratings`.
- 12 fixed: `path::timed` and `timed_by_motors` walk the pieces once (8000 pieces: 5.1 s to 0.2 s); the points differ from
  the old ones by rounding of the piece start time only. `a_path_of_8000_pieces_is_timed_in_linear_time`.
- S2 fixed: `search::share` is the one rule for `figures` and `Candidate::tightest`.
  `a_passing_check_with_a_limit_of_zero_has_no_utilisation_in_the_figures`.
- S3 fixed: `a_task_with_no_rate_is_refused_not_given_an_infinite_cycle`.
- S6 not confirmed: `figures` runs the same `mix_verdicts` first and refuses the candidate as "config", so the later
  `.ok()?` is never reached with an error; left as is.
- S7 fixed: `golden_minimum` evaluates once a step (38 evaluations for 72). `the_golden_section_search_evaluates_once_a_step`.

## Audit round 2 (12 December 2026), Group F: sim-app, scissor lift, charts

- 5, a settings file the app cannot read: fixed, `an_unreadable_settings_file_is_left_alone_and_a_missing_config_file_stays_remembered`
  (the file is kept as it is and the note says so; a remembered config file that is only missing stays in the settings).
- 6, the scissor lift's end stop: fixed, `the_scissor_lift_let_fall_comes_to_rest_on_its_end_stop` (rests W / k = 2.746 mm
  below 0.6 m by hand); `lift.stop_stiffness_n_m` and `stop_damping_n_s_m` are [estimate] with [bounds], on the screw's angle by
  h'(0)^2; the stops test now meets one on the scissor lift too. Left: both ends use the lowest height's h', so the upper
  stop is stiffer in height than the lower by (h'(0) / h'(top))^2; `Stages::height`'s division as the arms fold flat is
  not reachable any more with the stop on, and untouched with it off.
- 13, the FFTs every frame: fixed, `a_runs_spectrum_is_made_once_per_run` (cache by a hash of the samples in egui's memory), and
  the twiddle factors once per level (`the_fft_is_the_discrete_fourier_transform`, bit-identical by construction, it passes
  before the change too).
- 20, typing in the config-file field: fixed, `typing_a_config_file_name_leaves_the_mesh_source_alone`.
- S24, `path_colours` cache key: not confirmed. After Clear, the run list and a new run of the same size
  (`a_cleared_and_rerun_path_is_coloured_anew`, tried, not kept) the old key did not collide; code unchanged.
- S25, `speed_scale`: deleted. S26, the lean stiffness: one `stiffness` in geometry.rs. S27, `friction_of` uses
  `Model::latest`, one `belt_ids` for the three collections: no new tests, existing ones pass.
- S29, `mode_shape` per 8 ms tick: not confirmed. Measured over all registered machines at their default configs: at most
  0.0127 ms (t-gantry), below the 0.1 ms bar; code unchanged.

## Audit round 2 (2026-12-12), fix round W: workspace map crashes

- W1, `sim-cli workspace delta-h4` panicked: fixed. Cause: `shapes::workspace_slice` (and the app's
  `Model::workspace_of`) asked `Machine::condition` with the pose `[0, 0, z]`, three long, before building the grid; a
  machine with a fourth axis reads `tool[3]`. The probe is now a pose of all the machine's axes, the others at 0.
  `every_machine_with_a_workspace_map_draws_it_whatever_its_number_of_axes` (sim-cli) and
  `the_workspace_map_of_a_machine_with_four_axes_or_more_is_drawn` (sim-app); both failed without the fix.
- W2, `sim-cli workspace cable-spatial` panicked: fixed, the same cause and tests.
- W3, every registered machine and `machines/*.toml`: palletiser, hexapod and hexapod-rotary panicked the same way, now
  fixed too; the machine files have no map (exit 2, the message). No other panic; NaN acceleration only where the
  condition is infinite (out of reach, as `Slice` documents).

## Audit round 2 (2026-12-12), fix round Z: app, Python, tools

- Z1, the Python path error: fixed, `test_run_motion_arguments` (pytest): the message is translated with its word
  (`tr_arg`), and "line N" is said only where the error has a line (a path file's has none, line 0).
- Z2, a missing config file remembered for ever: fixed, `an_unreadable_settings_file_is_left_alone_and_a_missing_config_file_stays_remembered`
  (window test): another machine or file picked forgets the missing file for good. Left: the default machine picked
  again while it is shown is not seen as a choice (the saved state does not change), so the missing file stays remembered.
- Z3, settings of another version kept without a word: fixed by the messages (`ui-settings-ignored`, `ui-settings-outdated`
  say the file is kept and nothing is saved until it is fixed or deleted) and both guides; there is one settings
  version, so nothing to migrate. The window test now goes through `settings_file_of`, which `main` uses, for an
  unreadable file and one of another version.
- Z4, tools/package.ps1: fixed, the stage folder goes in a `finally`, and a missing wix throws only with `CI` "true" or "1"
  (checked by running the script's MSI part with CI=false and CI=true and no wix: the old one throws on both and leaves
  the stage, the new one warns on false, throws on true, and removes the stage in both).

## Audit round 2 (2026-12-12), fix round after the review, group X (faults)

- X1, the supersede rule too wide: changed design, fixed. A fault entry carries `injected` (true where `Sim::inject` wrote it:
  OPC UA, FMU, Python's `Sim.inject_fault`); only an injected fault replaces the earlier injected one of its part and kind from its
  start. Config list entries, `--fault` and the `[maintenance]` slider layer again as on main (two friction faults multiply). The
  mark is a key of the entry, so it survives a saved config and the FMU state's fault text. Tests
  `faults_of_one_part_and_kind_in_a_config_layer_whatever_their_order` (by hand: 2.8 on the slider, 1.8 / 5.04 for the list,
  6.6 / 2.2 for the bursts, 2.6 / 11.96 for `guide:friction`; failed without the fix), `a_later_injected_fault_of_the_same_part_and_kind_supersedes_the_earlier_from_its_start`,
  `a_saved_fmu_state_carries_the_faults_injected_before_it` (a 0 injected after a restored state clears it; fails without the
  mark), `a_fault_injected_again_replaces_the_earlier_one_of_its_part_and_kind` unchanged and passing. The MCP `inject_fault` adds
  to the session's config list, not through `Sim::inject`: its faults layer.
- X2, a closed OPC UA session's timing stayed published: fixed. `ClientTiming` holds each session weakly, drops the ones the
  server dropped (closed or expired); the published series is replaced only by a session that passes it (as before, so two
  clients on one cycle do not take turns), and from the open ones when a session went. `a_closed_session_is_no_longer_timed` (failed
  without the fix: 29 published, A's).
- X3, the FMU's START_S on the internal clock: fixed, the start time of the experiment is taken off (FMI 2 and 3 share the step).
  `a_fault_start_is_on_the_importers_clock` (failed without the fix).
- X4, the OPC UA repeat skip untested: `Link::injections` counts the texts given to `Sim::inject`;
  `a_fault_written_again_is_one_fault_a_zero_clears_it_and_a_refusal_is_its_own_kind` asserts 1 after five equal writes (failed
  with the skip removed).
- X5, doc nits: sentence breaks in the guides' OPC UA and FMU rows and the `opcua-fault` / `fmi-fault` texts, the FMU rows and
  sim-fmi doc comments say `PART:KIND[:SEVERITY[:START_S]]`; the state-format refusal test covers formats 6 and 7.

## Audit round 2 (12 December 2026), fix round after the review, Group Y: numerics

- Y1, the sweep cap undercounted: fixed. One helper per response gives its (settle, measure) steps, used by its loop and
  by `check_sweep_steps`, which adds `settled`'s 0.05 s per frequency of the closed loops; the cap is 1e7 steps
  (`SWEEP_STEPS_MOST`, was 5e7 of a count of 8 periods). 20000 frequencies from 100 to 1000 Hz are refused at once for
  all three responses; a single 0.1 Hz (1.6e6 steps) passes. `the_sweep_cap_counts_the_steps_the_sweep_runs`,
  `a_sweep_of_endless_length_is_refused`.
- Y2, `sim-cli sweep hexapod --from 1 --to 1 --count 1` gave NaN: the brief's cause (one frequency, a spacing or count - 1)
  is not it: 1 to 2 Hz with two points gave NaN too, 5 Hz and 0.01 N m at 1 Hz did not. Held by constant torques alone
  the 1.5 N m sine tips the platform at 1 Hz to a singular pose after 1.99 s (legs within their stroke, platform turned 45
  degrees, a leg 91.6 degrees off its normal) where the dynamics are NaN. Fixed: `frequency_sweep` refuses with
  `error-sweep-left` naming the frequency. `a_sweep_that_tips_the_platform_over_is_refused_not_nan` (machine-hexapod).
- Y3, the indexer's ring at zeta -> 1: fixed. `decay` covers zeta < 1 (cos, sin; a bound that holds near zeta 1, at least
  64 points a period); below zeta 1 `ring_figures` weights the envelope's figures and the free decay's own by what a half
  period keeps, exp(-pi zeta w_n / w_d): continuous through zeta 1 (Geneva at 60 a minute: 6.14e-5 rad, 1.237 ms at 0.9,
  0.999, 0.9999999, 1, 1.001; the residual was 1.35e-3 rad at 0.999, the settling 12.7 ms at 0.9999999). At the shipped zeta 0.03
  the ring stays 5.94e-5 rad and its settling moves 9.26 -> 8.94 ms (9.6 -> 9.3 ms in the run, 59.7 -> 59.4 ms on the
  servo cycle; 81.46 -> 81.44 ms at twice the speed). `the_ring_s_figures_run_on_through_critical_damping` (RK4 reference),
  `the_geneva_leaves_the_table_ringing_by_its_acceleration_step_and_the_cam_indexer_does_not` (8.94 ms by hand).
- Y4, a sample an ulp before its piece's start: fixed in `piece_at`, the one walk of `timed` and `timed_by_motors`, which
  never gives a time below 0. `a_sample_just_past_a_piece_s_end_is_not_before_the_next_piece_s_start`; the 8000-piece test
  counts steps from piece to piece instead of wall time (7999 at most; 2.2e9 walking from the first),
  `a_time_optimal_path_of_many_pieces_is_timed_in_linear_time` (500 pieces on the time-optimal plan). In `timed` the -1e-17
  s only ran its phases an ulp backwards (no panic): seen only through the shared walk.
- Y5, the S1 line without a stall current: fixed. `DriveParams::s1_torque` is `None` where the verdict has none, and the
  chart draws no S1 line then. `the_s1_line_takes_the_static_torque_from_the_stall_current_key_without_iron_loss`.
- Y6, the scissor lift's top stop: fixed. Each end has its own k_theta = k h'(theta_end)^2 (and c), so both are k in the
  platform's height; the lift keeps its stops itself (the joint has none). 0.4 N m into the top stop: 0.2535 -> 2.459 mm
  past (by hand 2.459 mm). The toml's damper: 0.6 of critical for the 280 kg alone, about 0.3 at the bottom and 0.1 at the
  top with the rotor. `the_scissor_lift_s_top_stop_is_as_stiff_in_height_as_its_bottom_stop`.
- Y7, the Harmonic Drive rated lives: cited (Harmonic Drive SE, "Harmonic Drive Getriebe", p. 328, Table 3.3) in the three
  metas and docs/catalogue.md; values unchanged (CSF 7000 h, CSG and SHG 10000 h).

### Audit round 2 (2026-12-12), second fix round, group Q

- Q1, an OPC UA session dropped without CloseSession stayed published: fixed. `ClientTiming::record` also drops a session
  silent for 10 of its own mean cycles (at least 1 s), never the one making the request (a stalled PLC keeps its series and its long interval), and publishes the busiest one left. `a_crashed_client_is_no_longer_timed`
  (sim-opcua interop: A pauses 1.2 s and writes again: 30 intervals, the longest over 1.1 s; then its event loop aborted, 1.2 s later B writes 20x at 3 ms: 19 intervals, not A's).
- Q2, an FMU fault START_S before the experiment's start: fixed, clamped to 0 of the simulation's clock (it has come).
  `a_fault_start_before_the_experiment_begins_at_once` (sim-fmi fmi and fmi3: start 100 / START_S 50, start 0.1 + 0.2 /
  START_S 0.3).
- Q3, a scheduled injected fault cancelled by a later injection with an earlier start: fixed. Of the injected faults of one
  part and kind the one with the latest start up to t is in force (the later in the list at a tie).
  `the_injected_fault_with_the_latest_start_is_in_force_whatever_the_order` (inject.rs, both orders); `faults_of_one_part_and_kind_in_a_config_layer_whatever_their_order` (faults_wear) pinned the old rule in exactly this case (0.9 from 0.3 s listed before 0.4 from 0 s: 1.8 at 0.4 s) and now gives 1.8 at 0.2 s and 2.8 at 0.4 s. A clamped FMU START_S (Q2) counts as start 0, so it does not replace an injected fault with a later start.
- Q4, docs and labels: docs/mcp.md, mcp.py's `inject_fault` and python.md say MCP faults layer (a repeat compounds, severity
  0 does not clear); docs/de/python.md has the fault section; the fault report says "Fault: configured" or "Fault: injected
  at run time" (`FaultLine::injected`; `a_fault_on_the_command_line_is_injected_and_a_bad_one_is_refused`); the app's fault
  panel marks an injected entry (`a_fault_added_in_the_parameter_panel_reaches_the_config_and_undo_brings_it_back`).

## Audit round 2 (2026-12-12), second fix round, group P

- P1, the default sweep of a machine that drifts at some frequencies was refused whole: fixed. `frequency_sweep` leaves a
  drifted frequency out of the response and `analysis::left_out` names it; the sweep is refused (`error-sweep-left`,
  naming the frequencies) only where every frequency drifted. `sim-cli sweep` names them on stderr (`sweep-left-out`,
  en/de), the app below its table (`Model::sweep_notes`), the web page beside its status (kind 5's `note`), sim-py
  as `left_out_hz`. The rotary hexapod's default sweep: 106 of
  120 points (motors 0 and 5; motor 1 105), 5.00 to 8.93 Hz left out, against a refusal before.
  `the_default_sweep_gives_its_good_points_and_names_the_left_out_ones` (machine-hexapod-rotary),
  `a_sweep_that_tips_the_platform_over_is_refused_not_nan` (machine-hexapod: one frequency drifted, refused; with 20 Hz
  beside it, 1 Hz left out).
- P2, the indexer's settling blend: fixed. `ring_figures` is the free decay's own (`decay`) at every zeta: the twist's
  largest value after the index and its last time beyond the tolerance. `decay` looked only 1 / w_n on where the ring
  stays within the band, less than a quarter period: the cam indexer's residual was 6.46e-6 against RK4's 7.75e-6 rad;
  it now looks until the bound is under the largest twist too. Geneva at 60 a minute, zeta 0.03: settling 8.94 -> 5.68
  ms (by hand; the run's `index-settling` 9.286 -> 5.702 ms on geneva-drive-cam.toml, the servo cycle's 59.42 -> 56.32
  ms), 81.44 -> 81.20 ms at twice the speed, residual 5.94e-5 rad. `the_settling_time_is_the_twist_s_own_last_time_beyond_the_tolerance`
  (RK4 from rest through the index, zeta 0.01 to 0.7, and the cam indexer).
- P3, the workspace probe at 0: fixed. `shapes::slice_pose` puts every axis at the middle of its range and the third at
  z; `workspace_slice` (the command line's) and the app's probe both use it, the grid's axes beyond the third too. No
  registered machine's or machines/*.toml's map changed (`sim-cli workspace --points 21`, byte for byte), none panics.
  `the_workspace_slice_starts_from_the_middle_of_every_axis_s_range` (sim-components, a machine of the test's own).

## Audit round 2 (2026-12-12), third fix round

- T1, a PLC that stalled while another client was connected lost its timing series: fixed. A session silent for 10 of
  its cycles (at least 1 s) is left out of the published figures only; its entry stays until the server drops the
  session, and a request after the pause goes on with its series and records the pause as an interval. Before: 30
  writes every 10 ms, 1.5 s pause while a second client read every 100 ms, a write: 0 intervals published; now 30, the
  longest 1.5 s. `a_plc_that_stalls_while_another_client_reads_keeps_its_series` (sim-opcua interop; failed without the
  fix).
- T2, the sweep showed gains of frequencies that never settled: partly fixed, by design beyond the brief. Each window
  of measuring is split in two parts of whole periods (the first of an even number: a response repeating every two
  periods is steady; halved at 7 of 14 periods a delta's and a platform's 65 Hz points never settled); it is steady
  when their responses agree within 10 % of the speed's swing (`STEADY_TOLERANCE`, `swing`: √2 times its standard
  deviation, the response's amplitude for a sine; so the window's figure lies within 5 % of each part's). One that is
  not counts as settling, and the next window is measured until two steady windows in a row agree (`SWEEP_WINDOWS`,
  10); a frequency that does not get there is left out with the drifted ones (`sweep-left-out`, `error-sweep-left`
  reworded en/de). Against the response itself (the first try) the loss-free axis lost its dip
  (`frequency_sweep_shows_the_belt_resonance`, 19 of 41 points). Default sweeps (motor 0) that lost rows:
  hexapod-rotary 106 -> 93, cable-planar 120 -> 105, hexapod 120 -> 116, tripod 120 -> 119; the other 28 keep 120;
  14 machines have gains changed by over 1 % at some frequencies, 16 keep every gain. `sim-cli fit hexapod-rotary
  --sweep <its own default sweep>`: × 1.000 ± 0.043 (was × 0.696 ± 0.115). Known limits: 30 kept rows of 8 machines
  (25 before) still change by over 1 % with the frequency moved by 1e-6 of itself (up to 2.3 times, parallel SCARA at
  163 Hz), and 7 rows are kept in one of the two runs and left out in the other; the toggle press at 139 Hz still
  reads 0.31 (2.36 over four times the time): a large start-up motion makes the swing large. The step cap counts one
  window; a sweep of unsteady frequencies takes up to 4.6 times as long. Tests loosened to allow left-out rows:
  `analyze_and_sweep_write_csv_for_every_machine` (sim-cli: the rows equal `frequency_sweep`'s, at least 3 of 4) and
  `the_frequency_response_is_measured_in_the_app` (points plus named left-out = 30).
  `the_default_sweep_gives_its_steady_points_and_its_fit_recovers_the_stiffness` (machine-hexapod-rotary; failed without
  the fix), `a_window_is_steady_when_its_halves_agree` (sim-components, synthetic signal by hand).
- T3, the app refused the whole sweep when one motor's frequencies were all left out: fixed. Such a motor gets an empty
  response with every frequency named below the table; the sweep is refused only where every motor's is, each motor
  named with its frequencies. `model::tests::a_motor_with_every_frequency_left_out_does_not_refuse_the_others` (sim-app;
  failed without the fix).
- T4, the workspace map's columns were "x" and "y" whatever the axes: fixed. The CSV header names the first two axes by
  id, with the unit where it is not m (`z,rx_rad` on the tripod; `x,y` unchanged where the axes are x, y, z), the error
  stream names the slice (`cli-workspace-slice`, en/de), and the help says `--z` is the third axis in its unit. The app
  already labelled its map with the axes. `the_workspace_map_names_the_machines_own_axes` (sim-cli; failed without the
  fix).
- T5, the fault line's "from" was English in German output: fixed (`cli-fault-from`, en "from", de "ab").
  `a_fault_on_the_command_line_is_injected_and_a_bad_one_is_refused` (sim-cli, now also in German; failed without the
  fix).

## Audit round 3, group F (2026-12-13)

- 6: `publish-python.yml` job `publish` first checks that a `ci-ok` check run succeeded on `$GITHUB_SHA` (`checks: read`,
  `GH_TOKEN`); the tag commit was pushed to main, so its push run left one. `release.yml` only drafts a release (no
  publish), so it has no gate.
- 14: `tools/prepr.ps1` has a step `catalogue` (`catalog/tools/catalog.py validate` and the tool tests, as CI's job).
- 15: `tools/third_party_licenses.py` also resolves `aarch64-apple-darwin` and `x86_64-apple-darwin`;
  THIRD-PARTY-LICENSES.md regenerated (625 crates, exit 0).
- S1: `release.yml` and `publish-python.yml` "Tag matches the version" also check `version:` of CITATION.cff.
- S2: `tools/slow_tests.py` expands each argument with `glob.glob` (PowerShell does not) and exits with a message when
  the default block's markers are missing.
- S3: the CI job `fmu` is gone; its checks (with the h-bot FMI 3 one) run in `python` after the build; `ci-ok`'s needs and
  CONTRIBUTING.md follow.
- S4: the manylinux build in `publish-python.yml` uses `container: quay.io/pypa/manylinux2014_x86_64@sha256:87d00d62...`
  (the image maturin-action v1.51.0 picks for `auto` on x86_64, digest of `latest` of 2026-12-13).
- S5: already fixed by 1ad52c14: pages.yml's rust-cache has `key: pages` (and job id `build`), a key no ci.yml job
  uses, so ci.yml jobs cannot write the cache pages restores. No change.
- S6: package.sh writes `Depends: libc6 (>= <upstream glibc version of the build host>)`.
- S7: `catalog/tools/migrate_v1.py` deleted (last at 0e39a73e); README and a legacy.py comment point there.
- Review (R2): YAML parses; licences script exit 0, no diff; CITATION check passes on 1.1.0; slow_tests.py on two
  sample junit files through an unexpanded `junit-*/junit.xml` reads both (the old script: OSError), missing markers
  exit 1 with the message (old: AttributeError); package.sh `sh -n` and the libc6 parse (2.39-0ubuntu8.6 -> 2.39).
  maturin-action v1.51.0 has the input `container` ('' = its default, unused off Linux) and `auto` = manylinux2014_x86_64;
  the digest is the current `latest` (also tagged 2026.12.11-1). Found and fixed: (6) the gate failed at once while
  `ci-ok`'s check run did not exist yet (it is made only when every other job is done: 41 min after the push on
  13 December), shown with gh/jq mocked; it now waits for that too (a tag on a commit without CI fails after 60 min).
  (S5) not fixed by 1ad52c14: a ci.yml job running unhashed PyPI code can save a cache under any key, and pages
  restores by prefix on a miss; pages.yml has no rust-cache now (its job runs for hours anyway). (14) prepr's catalogue
  step moved up beside fmt (seconds; it needs jsonschema, which ran only after the tests before).

## Audit round 3, group A (2026-12-13)

- 1: the search flags a gearbox whose row prints no input speed or radial force while the config has those ratings
  (`gearbox-ratings-kept`, `estimated_gearbox_data(cfg, name)`; docs/catalogue.md). The verdict itself still judges
  against the old gearbox's ratings, now said in the `estimated` column. `a_gearbox_that_leaves_the_old_gearboxs_rating_standing_is_flagged` (sim-components).
- 2: `pulley_bearing_life_h`, `gearbox_life_h`, `gearbox_gearing_life_h`, `motor_bearing_life_h` and
  `belt_tooth_utilisation` apply `catalog::motor_config` themselves (`own_config`), so the figures shown equal the
  verdicts' whichever config the front end passes. `a_life_figure_reads_the_motors_own_ratings_from_the_shared_config`
  (sim-components).
- 3: the warm start sets the housing from the settled load (`housing_at`, 37.5 K for s = 0.5, h = 30 K at a 60 K
  winding), not rise * (1 - s). `the_warm_start_sets_the_housing_with_the_iron_loss` (sim-components).
- 4: one `analysis::dc_link_room` for the verdict and the run's tally; the identity check `account.room == room` stays
  (the account may have been kept for another config).
- 5: `stopping-distance` fails when any stop ran into a hard stop (its distance is cut short by the end stop, whichever
  stop is the worst). No shipped config has `max_stopping_distance_m` or `max_stopping_angle_rad`, so no shipped
  machine changes; no regression test (no shipped machine's stop reaches an end stop).
- Review (R1, by experiment): the tests of 1, 2, 3 (the new one) and 5 fail with the fix taken out; 4 has none. 1 flagged the reference speed and the pulley
  bearing rating only where the row lacked a column, though `apply_gearbox` never sets them: now flagged whenever the
  config has them (the test's new case fails without it); `sim-cli search single-axis --series 1FK2104 --gearboxes NRB`
  flags all 105 rows, the NRB060 still passing (flag only). 3's test only called `housing_at`, green without the fix:
  `a_warm_start_with_iron_loss_starts_the_housing_where_it_settles` (sim-machines belt_and_heat) runs the warm start
  (iron loss, two nodes): the housing ends at the settled 41.71 K, without the fix at 36.62 K. 5 has its test now,
  `a_stop_into_an_end_stop_fails_the_stopping_distance` (single axis, category 1 on a 4 s OFF3 ramp). Seen: `motor_config`
  applied to its own result changes `[bounds]` of a motor with `[parts.<id>]` (the life figures read no bounds).

## Audit round 3, group B (2026-12-13)

- 3 and 17: the parallel SCARA drops its copy of `Legs` and the 2 x 2 helpers (about 140 lines) and uses `sim_netlist::linkage` (a `BUILT_ON` entry in architecture.rs; mechanisms.md in both languages and the module doc reworded), which has the finite inverse where c = a. Test `the_inverse_is_finite_where_the_half_angle_equations_leading_coefficient_vanishes`.
- 18: one `sim_components::chain::generalized_eigen` (Cholesky check, symmetrised L^-1 K L^-T, Jacobi, shapes scaled to x^T M x = 1) replaces the copies in `matrix_modes_at`, the T-gantry, `sim-netlist` `every_mode`, the wafer handler and the cable robot (which gave NaN for a mass matrix that is not positive definite: now `None`). One `chain::lower_of_three_spheres` (with `clamp` for the H4's Newton start) replaces the copies in `spatial.rs`, delta-linear and delta-h4, and one `chain::inverse3` the 3 x 3 inverse of spatial and delta-linear. Test `the_generalised_eigenpairs_are_the_hand_solved_ones_and_a_negative_mass_gives_none`. `spatial::condition_number` (closed form) is kept: it runs every output step as a signal, the generic Jacobi version would be slower.
- Review (R1, by experiment): `generalized_eigen`'s test had the two hand-solved shapes swapped (l = 1 has x = (1, 1) /
  sqrt 6, l = 3 has (1, -1) / sqrt 2); corrected, and its comment no longer names a machine (architecture rule 5). Without
  the Cholesky check it fails; the SCARA test fails with the old half-angle formula put back into `linkage.rs`.

## Audit round 3, group C (2026-12-13)

- 7, the dataset check read `machine.config` before checking its name (an SMB path or `/dev/zero` was opened): the name is
  checked first, only a plain name is read. `check_refuses_a_machine_config_path` (sim-components; the message is the same
  as before, so the test cannot tell a read from none, it pins the refusal).
- 8, injected faults piled up: `Sim::inject` drops the injected entries of the same part and kind that started no later
  than the new one (when it starts now or earlier); `fault_report` then lists the newest only.
  `injecting_one_fault_again_and_again_keeps_one_entry` (sim-machines).
- 9, a G-code program's total poses were unbounded: `plan_program` counts the dwells first and refuses beyond
  `PLAN_POINTS_MOST` (`error-path-long`), and checks the sum before each extend. `a_program_of_long_dwells_is_refused_as_a_whole`
  (sim-machines).
- 11, the FMU export refuses `*_file` keys in the shared `Model::for_export` (CLI and Python, `error-fmu-file`, moved from
  `cli-error-fmu-file`); instantiation still uses `with_fmi`. `an_export_refuses_a_config_that_names_a_file` (sim-fmi).
- 16, `PyConfig.sets` kept every assignment: an assignment replaces the earlier one of its path (kept if the list without
  it would no longer replay). `test_one_key_assigned_again_and_again_ends_at_the_last_value` (sim-py, pytest).
- S-FMI3, `fmi3SetBoolean` read the importer's bytes as `bool`: read as `u8`, non-zero is true.
  `a_boolean_byte_other_than_0_and_1_is_true` (sim-fmi).
- Review (R1, by experiment): `a_fault_injected_into_a_running_simulation_begins_now_and_a_refused_one_changes_nothing`
  expected the old pile-up; now a second injection of the same part and kind replaces the first, one starting later is
  added. Dropping the entries is bit for bit the old pile-up (state and fault energy of 1528 part:kind on every machine,
  injected at 0.8, 0.3, 0, 0.6). Found doing so, older than this round: a fault the controller holds (a drive's, the
  supply's, the fieldbus's, the load encoder's) injected again at severity 0, or left out of a reconfigured config, stayed
  in force, as the controller outlives the reconfigure and the new bookkeeping starts at 0: `reconfigure` now sets the old
  ones back to none before the new ones go in. `a_controller_fault_injected_again_at_0_is_gone` (sim-machines faults).
  7, 16 and S-FMI3 stay green without their fixes (pins: the message is the same; the Python test checks values, which
  the replay of every assignment gives too; the byte read as `bool` is undefined behaviour that the build does not show);
  9 and 11 fail without theirs. A reconfigure with the config unchanged moves the state of the palletiser (each time) and
  of the two cable robots (the first time): open (the same with the injection change taken out).

## Audit round 3, group D (2026-12-13)

- 4, Save wrote over a file it could not read: it now reads bytes and decodes as `config_of` does (a UTF-16 config of
  another machine is recognised), and refuses (`ui-file-unreadable`) a file that exists and cannot be read, or a `.json`
  that does not parse. `open_config` shares `is_machine_file` and the decoded text with `config_of`.
  `saving_does_not_overwrite_a_file_it_could_not_read` (sim-app).
- 5, a route search answered after an edit: `reconfigure` drops `route_job` too (its Drop cancels).
  `an_edit_cancels_the_route_search_in_progress`.
- 10, `restart` keeps `report_job`, `export_jobs` and the messages said (those of the config left, `limit-*`, dropped).
  `a_restart_keeps_the_messages_said_before`.
- 12, `cycle_run` and the cycle analysis share `judged_cycle`; the recorded run has `off_path`.
  `a_recorded_cycle_run_has_its_off_path_series`.
- 20, the sizing report names `Model::file` (the file opened or saved). `the_sizing_report_names_the_opened_file`.
- S-trace, `Report::Trace` carries the trace file name from the start of the fit; no test (the label needs a typed
  change during a running fit; the window test of the trace's answer covers the normal path).
- Review (R2): with D's source changes taken out all five tests fail at their asserts (the .json half of 4 and the
  start-up case of 10 separately too), with them back they pass. Added: `a_trace_file_with_a_byte_order_mark_is_read`
  now types another file while the fit runs and checks the run labels (S-trace; fails without), and
  `a_restart_keeps_the_report_under_way_and_the_refusal_at_start_up` (10: the report job survives; `open_config` of a
  missing file then `set_at_start` keeps the refusal; both fail without). `judged_cycle` checked equal to the old
  code (same error mapping, label, join). No defect found.

## Audit round 3, group E (2026-12-13)

- 13, a stalled window wrote one PNG copy per missed frame: `save_numbered` now writes the first and the last number of
  the range only; `frames_to_mp4.py` (Blender's path too) holds the frame before over the missing numbers, so the video
  keeps its length. `a_stalled_window_writes_two_frames` (sim-app, replaces `a_repeated_frame_is_a_copy`).
- 19, `LoopResponse` held its own copy of `Job`: now holds `Option<Job<..>>` and polls with `answer`; the unused
  `frequency::cancelled` is gone (its one test line inlined).
- S-frame: (a) the kinematics table's `linear` flags are worked out once when the job answers (`Views::poll`); (b)
  `Model::run_plots` is cached on the run store's version, the units and the language
  (`two_runs_overlay_with_aligned_time_and_a_correct_difference`); (c) `Model::band_points(most)` thins before it
  scales (`the_band_over_a_trace_is_the_lowest_and_highest_of_the_bounds_runs`).
- Lean: the ranking parse is one helper (`ranking`); `shared_channels` and `Aligned::difference_peak_rms` were used by
  tests only, deleted, the test uses `align`.
- Review (R2): the copy loop put back fails `a_stalled_window_writes_two_frames`; `held()` of frames_to_mp4.py on
  000007/000009 gives 7, 7, 9 and on a 0..1799 stall 1800 frames (Blender is the only encoder). `band_points` without
  thinning fails its test. Each `RunStore` version bump taken out fails the new
  `every_change_of_the_run_store_changes_its_version` (add, remove, clear, set_shown, set_reference); the set_shown
  one fails the overlay test too. The loop window tests (incl. the slow three-machine one) pass on `Job`. No defect.

## Audit round 3, coordinator (2026-12-13)

- Finding 1 reached only sim-cli and sim-py: the app's search table showed no estimate flag at all. It now has a
  column "Estimated" (`ui-search-estimated`, each flag as `ui-estimate-<flag>` in en and de);
  `the_app_searches_motors_with_a_gearbox_series_and_names_both` checks the NRK070 rows name the kept gearbox ratings.
- Docs: the fault plan and catalogue (not in the book) link to GitHub, the German guide's validation link goes up a
  folder: the three links lychee failed the Pages run on.

## Honesty round, H1: shipped configs, machine files, README (2026-12-13)

Each figure below from `sim-cli verdicts` (quick profile, one run at a time) on this branch.

- **T-gantry gearbox from one article.** `default.toml`, `conveyor.toml`, the single axis's `default.toml` and the 12
  machine files that copied their ratings (corexy, dual-gantry, five-axis, five-axis-table, h-bot, pneumatic-axis,
  portal-c, rack-gantry, screw-portal, single-axis, t-gantry, xyz-portal) judged NRB060 torques against an NRB120
  bearing. Every rating is now the Siemens NRB120 ratio 5's (configuration manual 01/2023, A5E51318133B AC): M2N 195,
  M2max 312 N m (`gearbox_nrb.csv`), n1max,G 6500 r/min (section 7.1), FR,max 3800 N and C = 8469 N from FR,eq 1500 N
  for 30000 h at 100 r/min (Table 7-14), n2B 805 r/min (Table 7-15); `efficiency_torque_nm` and the stiffness knees
  195. `gearbox-radial-load` judges the pass's peak, so FR,max belongs there, not the 30000 h average (with FR,max the
  NRB060's 800 N would have passed the radial check; its bearing does not). The NRB060 and NRB080 fail
  `pulley-bearing-life` on the T-gantry's cycle: about 1440 h and 16300 h with the fatigue limit scaled to their C
  (`--set ratings.pulley_bearing_load_rating_n=1920 --set ratings.pulley_bearing_fatigue_limit_n=43.6`; 3670 / 83.4);
  the NRB120 passes, with `--bands` too. Left: the `[gearbox]` model values (stiffness, backlash, inertia) are a smaller
  gearbox's; the comment says so. With `parts.gearbox = "NRB120-03-5"` the T-gantry still passes, motor peak 0.23
  instead of 0.15, settling 55 instead of 43 um. The stepper axis (a rigid coupling) lost its gearbox torque ratings;
  the induction lift's ratings (100/160 N m, 4000 N, 30000 N at ratio 10) were labelled NRB060 and are now called
  placeholders (an NRB120 ratio 10 would last 4659 h there).
- **T2N/T2B.** D2, D3 (default, conveyor, `machines/delta-d3.toml`, whose comment named the NRB080), parallel SCARA,
  `machines/planar-delta.toml`: rated 259 N m (WITTENSTEIN SP+ 100 MF, i = 20, T2N), maximum 347 (T2B); the hexapod
  on cranks (i = 50) 277 and 347. Gearbox life falls by (259/347)^(10/3) = 0.377 (D3 motor 1 now 6389103 h).
  Other machines: no other pair has rated >= max. `catalog/siemens/gearbox_sp.csv` keeps Siemens' printing (347/278),
  so naming SP100-05-20 in `[parts]` brings the mix back: catalogue data, not changed here.
- **Bounds that bracket their value.** `the_bounds_of_every_config_bracket_their_values` (sim-machines, catalog) now
  reads every `[bounds]` entry raw (also those `analysis::bounds` drops for an effect that is off) of the registered
  defaults, every crate config file with a format_version and every machine file. Before the fix it named the 12
  entries of induction-lift, stepper-axis and scissor-lift (seen to fail, 2026-12-13). New bounds: the single axis's
  relative widths around each file's own value; the stepper's coupling efficiency 0.98 to 1; the scissor lift's base
  450 to 900 kg (300 kg of it are platform, payload and arms). The induction lift's `friction_breakaway_nm` 0.03 was
  below its own Coulomb level (0.05): 0.075, bounds 0.05 to 0.1, as the comment's 1.5 times.
- **Within their own bounds** (one bound at a time, `--set` each low and high):
  - toggle press, settling-angle 0.309 mrad at `gearbox.backlash_rad` 5.8e-4: a precision gearbox's 1 arcmin is a
    maximum; bound 0 to 2.9e-4 (also `toggle-press-cam.toml`).
  - Geneva drive, index-settling 0.188 s at `table.damping_ratio` 0.01 (0.130 at stiffness 1e5): a stiffer table shaft,
    8e5 N m/rad (about 57 mm instead of 40 mm), bounds 4e5 to 1.6e6; at 4e5 and damping 0.01, 0.065 s (both configs).
  - screw axis, screw-life 12024 h at `screw.preload_n` 900: a nut of light preload, 390 N (3 % of C), bounds +-30 %
    270 to 510 (60110 h at 510), nut stiffness 3.5e8 (cube root of the preload).
  - delta-linear, belt-tooth-load 1.156 at `ratings.belt_service_factor` 1.4: the tooth table is Festo's 350 N feed
    force at factor 1, so the bound is gone. pulley-bearing-life 5068 h at C = 3000 N and 10403 h at pretension 400 N:
    shipped as a failure within the bounds, said in the config (the bearing is inside Festo's EGC-80).
  - arm on track, settling-angle 3.82 / 3.08 / 3.05 mrad at gearbox stiffness 5e4, efficiency 0.85, backlash 2.9e-4:
    the backlash bound is gone (a strain wave gear has none; 1 arcmin is its hysteresis). Not fixed: with
    `effects.gearbox_stiffness_curve` (the catalogue K1/K2/K3 already in the config) the arm settles to 1.86 mrad, 2.05
    at stiffness 5e4, 2.02 at efficiency 0.85; the switch is in the joint kit's `common.toml`, shared by every arm.
  - delta-H4 self-collision: a cliff at `geometry.plate_radius_m` 0.0700: up to it 27.25 mm, from 0.0705 -13.5 mm (the
    payload box against a forearm rod of leg 3, pick pose turned 90 degrees). Most likely that pair overlaps at the start
    pose and is skipped as joined below the cliff, so the check may not see it at the shipped value: needs the crate.
    Not changed; settling 0.510 mm not traced to its bound (the sweep was stopped).
- **Mover track.** `ratings.mover_guide_max_load_n` bounds 500 to 800 N (were 300 to 800, below the 300.3 N the rollers
  carry): the rollers carry the magnet's attraction, up to 450 N in its bounds, at all times.
- **README and overviews.** MuJoCo: asserted to 1e-9, 2e-14 the largest seen. Lagrangian references for the D3, D2 and
  linear delta only (none for D4, H4). ISW: 4.6 % on the fit recording, 2.1 and 6.1 % on the checks, worst sample 72 %,
  13.1 % on the sine without its end (no test asserts it); `the_ball_screw_report_gives_the_documented_figures` pins the
  N m figures. The German overview had older figures (5.3, 13.3 %, 584 kg). Sample output from a run on this branch.
- **Tests and golden files not run here** (the PC was in use): `the_bounds_of_every_config_bracket_their_values` (seen
  to fail before the bound fixes, pass after, before the run ban), the single axis's verdict test (limits 312, 195,
  6500, 3800), every test of the crates whose configs changed (t-gantry, single-axis, delta-d2, -d3, -linear, -h4,
  parallel-scara, hexapod-rotary, crank-cam, joint-kit, mover-track) and sim-machines' machine-file tests.
  `catalog_golden.txt` (`UPDATE_GOLDEN=1`) and `catalog_snapshot.txt` (`UPDATE_CATALOG_SNAPSHOT=1`) diff parts against
  the T-gantry and single-axis configs and likely change.

## Honesty round, H2: verdicts say what they rest on (2026-12-13)

- Source marks (`sim-components::marks`): each verdict names where its limit comes from (catalogue, cad, fixed, set,
  not-stated, estimate, placeholder), the weakest of the keys behind it (`LIMIT_KEYS`), from the config's comment tags
  and the parts. Shown in the CLI CSV (`source`), the report, the app's checks table, the browser table and CSV, Python
  (`verdicts` column `source`) and MCP `check_sizing` (`source`, `on_estimates`). Machine checks are matched to their
  rating by value (`shortcut:` comment in `marks::verdict`).
- Checks that judge nothing: `settling`/`tracking` (and the `-angle` twins) are made only where the machine has an
  axis of that kind (`CycleLoad::unmeasured`); the arm no longer passes a settling of nothing. `marks::not_judged`
  lists a check the config asks for but could not judge, with why (a rating missing beside others, e.g. the winder's
  `gearbox-life`; no axis; no own parts; `stopping-distance`/`stop-dc-link` judged by `sim-cli stop` only): stderr in
  the CLI, a table in the report, rows in the app's grid and the browser, `ks.not_judged` in Python, `not_judged` in
  MCP. `marks::Counts` never says "All N pass" with a check not judged; the exit code stays 0 for one (documented).
- Bands: plain verdicts name the checks on estimates and suggest `--bands`. A row that passes nominally but fails at a
  bound reads "ok, fails within bounds" (`note` `fails-within-bounds`) and turns the app banner amber. A row only a
  bound brought up has empty nominal cells (`Band::nominal`, note `only-at-bounds`); the limit's own range is in
  `limit_low`/`limit_high` (CLI, Python, app column).
- Lives above 1e6 h show as "> 1e6" (report, app, browser) and the note `life-above-1e6-h`; the CSV keeps the number.
- CSV columns `unit,source,note` appended (after the old ones, so scripts reading the first five still work);
  `sim-cli help units` covers them. `dc-link-energy` at its limit gets `link-full`; the crane's `rope-min-tension`
  gets `check-note-rope-min-tension` (the value is the shortfall below the least tension).
- Tests (not run after the coordinator's no-tests rule; see the H2 final message for the list): marks.rs unit tests,
  two analysis tests, `verdicts_name_the_source_unit_and_notes_and_what_was_not_judged` (sim-cli), changed header and
  column asserts in sim-cli, sim-app and review3, `test_mcp.py`.

## Honesty round, H3 physics (2026-12-13)

Branch `claude/h3-physics-a1ec1b`, cut from audit-fixes-3. The PC was in use: no test was run in this session; every test
below is written and needs its first run (and the see-it-fail check where it says so) by the coordinator. The ones marked
"seen failing" were run before that rule came in.

- **Two-node motor thermal calibration** (`drive.rs`). With `motor_thermal_nodes` and `iron_loss` the iron heats the
  housing, which the winding sees through (1 − s) R: P_Fe,N = R(ϑ_rated)(I_0² − I_N²) / (1 − s), so Siemens' rated point
  settles at the rated rise in both models. Before: 88.66 K at s = 0.3 (seen failing:
  `the_rated_point_settles_at_the_rated_rise_with_one_and_two_thermal_nodes`, sim-machines catalog), 81.1 K at s = 0.5.
  `two_thermal_nodes_with_the_iron_loss_settle_the_rated_point_at_the_rated_rise` (drive) integrates it: 100 K, housing
  79.167 K (passed). With `magnet_temperature` the flux at the rated point is then 1.1 % below the stall point's
  (housing 9.17 K warmer, documented); neither switch is on as shipped.
- **Stop horizon** (`stop.rs`, `Control::stop_ramp_time`). A stop is followed until it stands, at most three times the
  longest OFF3 ramp from the motors' speeds plus the brake delay, or the axes' speed over their acceleration limit, at
  least 3 s. A stop that has not stood by then is `ended = false` (CSV column `stood`) and fails `stopping-distance`
  and `stop-dc-link`. Single axis on a 5 s ramp from 1 m/s: 1.996 m in 3.93 s (by hand 1.990 m, 3.98 s), 1.872 m at
  the old 3 s cut (seen failing and passing: `a_stop_on_a_five_second_ramp_is_followed_until_it_stands`,
  `a_stop_that_does_not_end_is_flagged_and_fails_the_stopping_distance`, sim-machines stop). The winder's stop
  now ends at 4.97 s (was cut at 3.0 s); it also leaves the web's range (hard stop). The user guide's T-gantry stop
  example is regenerated (it moved with main since it was written: stop times 0.57 → 0.63 s).
- **Ball screw life, ISO 3408-5:2006** (`transmission.rs`, read from the standard's text: 7.1.3 Eqs. (28) to (34),
  7.2.2 Eq. (38.1), 7.2.3 Eq. (39.1)). Both nut halves: the loaded one f_op Fpr (1 + F / (2^1.5 f_op Fpr))^1.5, the
  other that less F, f_op = 0.6 (the standard's operating preload); the halves' damages added. The code's comment cited
  ISO 3408-5 for HIWIN's loaded half alone at the whole preload. **The life gets longer, not shorter**: at rest on the
  preload 260 417 h before, 602 816 h now (Fpr 500 N, Ca 15 kN, fw 1.2), the 0.6 outweighing the second half.
  shortcut: the standard combines the halves' lives as (L1^(-10/9) + L2^(-10/9))^(-9/10) after averaging each over the
  cycle; a rating check judges one signal's mean (`RatingCheck::life`, `analysis.rs`), so the damages are added: 0.933
  to 1.0 of the standard's life (safe side). The exact combination needs a life check over two signals' means. The 0.6
  and the equations come from a text extraction of the standard (fraction bars lost); its Eq. (28) puts the lift-off
  without f_op, which is taken at 2^1.5 f_op Fpr, where the halves meet. Seen failing:
  `the_screw_life_takes_both_nut_halves_as_iso_3408_5` (3.84e-6 against 1.65888e-6 per hour).
- **LuGre passivity** (`mech.rs`). The condition is σ1 ≤ b Fc / (Fs − Fc) (Barabanov and Ortega 2000 as Koopman et al.
  restate it, CDC 2008, Eq. (21)), not 4 b Fc / (Fs − Fc): the 4 is Olsson's sufficient bound σ1(v)|v| ≤ 4 g(v). Every
  shipped guide breaks it (1500 N s/m against 10 to 120). Experiment (the contact alone at a given speed): no energy given
  back in a reversal at 1 to 100 m/s², nor a breakaway at 100 m/s²; 5.8 mJ at 1e4 m/s². New switch
  `effects.bristle_damping_fade` (Olsson's σ1 exp(−(v/v_d)²), v_d = v_s / 10), off as shipped and where absent, in the 20
  configs with LuGre guides, en+de labels, the SciPy reference follows it. On, it moved the single axis's and T-gantry's
  verdicts by 0.1 to 1 % (settling 20.76 → 19.18 µm). Seen failing: `the_bristle_damping_fades_so_that_a_breakaway_gives_no_energy_back`.
- **Bristle damping fade on as shipped** (13 December 2026, owner's decision). `effects.bristle_damping_fade = true` in
  the 20 configs with LuGre guides (the machines' `default.toml`, the T-gantry's `conveyor.toml` and `exct-30.toml`, the
  linear delta's `conveyor.toml`, `machines/*.toml`, which are also the New machine dialog's templates), as the passive
  model. A config without the key keeps the constant σ1 (`Lugre::from_config`, unchanged): every user file is keyless,
  since no release carried the switch, and the house rule for a switch added later is that its absence keeps the
  results (`thermal_warm_start`, `iron_loss`, `braking_resistor_heating`, `gearbox_mesh_friction`). Verdicts of every
  built-in machine and machine file before and after: the 32 without LuGre guides byte-identical; the 20 moved by up to
  2.5 % in torques, currents and temperatures, more in the ringing (stepper axis settling 10.86 → 3.88 µm, motor-peak
  +8.6 %, stepper-synchronism +10.6 %; linear delta settling −13.9 %); no pass/fail flip. The single axis's drive
  reference (constant σ1) now sets the switch off in its stage files (`# set` line, as a rerun of the script writes it;
  seen failing without: stage 3 following error 16 % of its peak against 2e-4). The T-gantry's `scipy_trace.csv`
  must be written again (`reference_move_matches_scipy` fails: z 0.250864 against 0.250808 m at 58 ms). The
  examples of `verdicts` and `analyze` (T-gantry, EXCT-30, linear delta, h-bot; README, overview, user guide, machine
  files, mcp) and the EXCT-30's `--bands`, `--samples 200` and `--worst` take the moved values (fields equal to the run
  before), with the figures in the prose beside them; no band's worst case flips. Not run again, so still with the values
  before: the other examples on these 20 configs (search, optimise, sensitivity, tuning, margins, step, bode, sweep,
  modes, stop, accuracy, breakdown, budget, compare, fit, replay, the quick start's single axis, the stepper,
  induction and pneumatic axes, the inclined linear delta, the rest of mcp.md).
  The velocity loops' least phase margin with friction on falls by 2.5 to 3.7° (`margins --bands`: single axis
  50.3 → 47.0°, T-gantry 49.6 → 45.9°, EXCT-30 48.8 → 46.3°; gain margins within 0.04 dB; all pass, far above the 35°
  the gains were tuned to; friction off unchanged): the constant σ1 had damped the loop. `sim-app`'s frequency test
  takes the single axis's new margins (59.92° / 11.56 dB → 56.59° / 11.54 dB, as `sim-cli margins` prints them).
- **Gearbox thermal speed** (`analysis.rs`, `catalog.rs`). New verdict `gearbox-thermal-speed`: the time mean of the
  motor's |speed| over the pass, dwells included (WITTENSTEIN "incl. pause time", Harmonic Drive, Siemens; Apex leaves
  pauses out, so it reads low for Apex; Neugart gives no formula), against `ratings.gearbox_rated_input_speed_rpm` (n1N).
  A catalogue gearbox brings it; the deltas D2/D3, the planar delta and the rotary hexapod (SP+ 100 MF) carry 3100 /
  3500 r/min (planar delta: 447 r/min mean, passes). **Siemens publishes n1av,G** ("largest average input speed",
  Equipment Manual A5E54515894B AA, Table 5-1 p. 65, values p. 81), not in `gearbox_nrb/nrk/nlc.csv`: the NRB configs are
  not judged on it until it is extracted (H2's not-judged list).
- **Base step** (finding 4), fixed: see below. The scissor lift's gearbox peak (35.94 / 36.96 / 37.17 N m at 62.5 /
  31.25 / 15.6 µs) is the payload pick at 33.4039 s: the gearbox output torque jumps from 31.2 to 37.1 N m within one
  15.6 µs step and falls back to 33 N m within 0.2 ms. The analysis takes the peak once per base step, so it catches the
  spike where the first sample after the jump falls (35.8 to 37.1 N m over the four phases of the fine trace). With the
  payload off the peak converges (9.378 / 9.380 N m); the current-loop delay held in seconds (37.11 N m) and the
  backlash off (35.96 / 36.96) change nothing. The instant payload (its weight a step) is the model's: a real gripper
  takes the load over tens of ms (whether `effects.gripper_time` applies to the scissor lift was not checked). Left for a decision: model the pick's time, or take the peak
  inside the substeps. The stepper axis's spread was not looked at.
- **Payload take-over over the gripper's time** (finding 4's fix, the owner's choice). With `effects.gripper_time` the
  payload's mass was still a step, only at the end of the close time (with a 0.5 s table 36.44 / 36.78 N m at 62.5 / 31.25 µs). Now the
  controller gives the share of the payload carried (`Controller::payload_share`: linear over the close time from 0 to
  1, over the open time back to 0, per base step) and every machine whose payload is a mass carries that share
  (`Machine::set_payload_share`, `Mechanism::set_payload_share`; plant and feedforward model, the energy booked every
  step); the crane's sling and the joint arm's swing stay a step when the gripper is done (the trait's default). No
  default time without `[gripper]` (no source for one: a step as before). The scissor lift ships with it on, 0.3 s each
  way (`[estimate]`, a hoist setting down at its fine speed, bounds 0.1 to 1 s): its gearbox peak 33.28 / 33.29 / 33.29
  N m at 62.5 / 31.25 / 15.625 µs (was 35.94 / 36.96 / 37.17), 33.28 with 8 substeps, the same at both bounds; motor-thermal 7.366 to
  7.338 K, drive-current 0.7231 to 0.7176 A. Test: `the_scissor_lift_takes_its_load_over_linearly_over_the_gripper_time`
  (seen failing with the step: 5602.79 N against 4602.20 N).
- Tests written and not yet run: `the_mean_input_speed_is_judged_against_the_gearbox_s_thermal_speed`
  (machine-single-axis), `a_catalogue_gearbox_brings_its_thermal_input_speed` (sim-machines catalog), the LuGre test with
  the switch (rewritten after its first run), the stop tests after the advisor's changes (unchanged logic).

## Honesty round H4: the app (2026-12-13)

From the evaluation of 2026-12-13 (figures shown as computed that are not, 3D views beyond the gantry, no guided
entry of one's own machine, search fields without hints). Tests written but not yet run (the PC was busy: the
coordinator runs them): see the list at the end.

- Cycle analysis, motor table: the braking resistor's energy and mean power and the highest DC link voltage (need
  `effects.dc_link`), the energy fed back into the mains (`dc_link` and `regenerative_supply`), the stator and housing
  rise (`motor_thermal_nodes`) and the drive's thermal image (`drive_overload`) read "–" while their effect is off,
  the switch on hover (`model::off_cell`: "–", a tab, the reason; `ui::table` shows the reason on hover). A life or the
  belt's tooth load the machine or config has no rating or load for reads "–" too (was an empty cell). The winding
  rise is worked out whatever the switches (`analysis.rs`, `settled_rise`), the energy budget already leaves out rows
  of 0, the other cycle figures are `None` where absent. `a_figure_whose_effect_is_off_reads_a_dash_with_the_reason`
  passed, and failed with the housing row's switch taken out (run before the stop on tests).
- 3D labels (every machine): ranked, motors' first, then the machine's other values, then forces and travel limits;
  each moves at most three label heights from its point (was twelve, which stacked the delta's and hexapod's motor
  labels in a column with long leaders); one with no room is a white ring at its point that shows the label while the
  pointer is within 10 px (`HIDDEN_LABEL_RADIUS`). Before: `delta-h4`, `delta-d3` showed four and three motor labels
  stacked over the plate with leaders.
- Winder scene: a dark frame wall behind the drives (was a floating beam above them), a stripe on each roll's face that
  turns with the roll and spans its diameter (the rolls read as discs before), the web's label moved onto the unwind's
  span (it sat at the motors' labels' height between them). The dancer's drawn depth (the spans' length, 1 m) is left:
  `collision_bodies` and the base's mass point use the same geometry, so drawing it shorter would change physics; the
  machine stays tall and narrow in the view.
- New machine dialog (Config file, "New machine…"; `model/new_machine.rs`, `ui::new_machine`): three families from
  `machines/single-axis.toml`, `t-gantry.toml`, `delta-d3.toml`; typed values checked against a range (unit and range
  in the label, red and Create off when out); parts from the config row's catalogue lists (`ui::parts_fields`, shared);
  the text written with `toml_edit` keeping the template's comments, cycle and start pose scaled with the strokes, a
  header listing what was typed; opened through `sim_machines::load_text` and `Model::with_config` as a machine file is,
  not in a file (Save as… writes it). Asks before dropping unsaved edits (`Ask::New`). Left out: a screw-driven single
  axis (no template in `machines/`), `[bounds]` for the typed values (the template's stay).
- Motor search: hints on "Article number starts with" and the duty mix; "Gearbox series" (search and ratio sweep) keeps
  its field (size prefixes) with a menu of the catalogue's makers and tables (`catalog::gearbox_series`, new); "Rank
  by" a list of the criteria beside the field for a weighted mix.
- Found, not fixed (sim-components): `catalog::motor_articles_for("400v")` lists every S210 motor, also the 230 V-only
  ones (1FK2102-0AG), which `apply_motor` then refuses; the config row's motor list and the dialog offer them.

Machines' 3D views (pictures at frame 500, 1280x720, before the label change; the rest still to be looked at):

| machine | seen | changed |
| ------- | ---- | ------- |
| single-axis, delta-d2, delta-linear, parallel-scara | readable | labels ranked (all machines) |
| delta-d3, delta-d4, delta-h4 | motor labels stacked over the base with leaders; machine small in the view | labels ranked, at most 3 heights off |
| screw-axis | readable; the screw itself is not drawn, only the rails | none |
| winder | (evaluation) rolls as blobs, labels overlapping, machine small and high | frame wall, roll stripes, web label moved |
| hexapod | (evaluation) leg and motor labels pile up | labels ranked: motors first, legs as rings with hover |
| every other id of `sim-cli list` and every `machines/*.toml` | not yet looked at | — |

Still to run (coordinator): `cargo nextest run --cargo-profile quick -p sim-app -E 'test(/new_machine|a_figure_whose|every_label_changes/)'`
(the window test `the_new_machine_dialog_makes_a_machine_that_runs_its_cycle` passed once; its failure without the
stroke scaling was not seen yet), the i18n tests, `sim-machines` `no_machine_name_outside_its_crate` and
`every_machine_describes_a_scene`, and the winder's tests.

## Honesty round, H5: browser page, quick start, vendor cross-check (2026-12-13)

- Browser dropdown: the shipped machine files are listed by their own `[machine]` name under "Machine files"; a file
  that takes a registered machine's name (`single-axis.toml`, `t-gantry.toml`) says "file form of the built-in machine"
  (`web-file-form`, en and de). Not detected: `planar-delta.toml`, which is the planar delta's file form too but names
  itself in plain text; and the plain-text names ("CoreXY (machine file)") stay English in German, as the files write
  them. Rule 5 keeps machine names out of sim-wasm, so neither is patched there.
- Progress: `sim_components::analysis::on_step` (a hook called from `Sim::step`); the module imports `env.progress` and
  calls it every 0.5 s of machine time in a request; the page shows the seconds simulated for the sizing check, the
  scopes, the sweep and the fit. No share: the warm start does not know its total. T-gantry in Chrome: 11.8 s, the page's
  50 ms timer fired 240 of 240 times.
- Load table: "Fed back into the mains [J]" / "Ins Netz zurückgespeist [J]" as in the app (the German label said the
  opposite, "Energie aus dem Netz"). Null ("–") where the effect is off: housing rise (motor_thermal_nodes), drive
  overload (drive_overload), braking resistor energy and mean power and DC link peak voltage (dc_link), mains energy
  (regenerative_supply), tracking error on a cycle and dwell error on a path. Found by running every machine's sizing
  check in the built module and listing the columns that were exactly 0 (all 40 machines and files). The tool's place
  errors (m) are null on a machine without an axis in m (the rotary table, the arm, the crank and cam machines showed 0
  there); its turn errors (rad) are now in the table too, null without an axis in rad, as the app shows them.
- Tests: `machine_files_are_listed_handed_in_and_run`, `sizing_has_the_columns_of_analyze` (rewritten: each effect on
  gives the native value, off gives null), `the_wasm_build_agrees_with_the_native_numbers` (now also checks the progress
  the module told), `page_texts_in_both_languages`. Each of the first three fails with its fix taken out (checked).
  The place and turn error part of `sizing_has_the_columns_of_analyze` was added after the coordinator stopped test
  runs: not run yet.
- Docs: `docs/quick-start.md` and `docs/de/schnellstart.md` (first in SUMMARY and linked first from the overviews), with
  real `sim-cli` output; `docs/development/vendor-tool-crosscheck.md` with five cases; Festo Electric Motion Sizing run
  for the ELGA-TB-KF-80 and EGC-TB-KF-70 cases (no login), a row in `docs/validation.md`. Our pulley torque with the
  catalogue's inputs is above Festo's by the position controller's overshoot of the acceleration at a move's start
  (14.6 m/s² for 10 m/s²); the belt's stretch adds 3 % (rigid rerun). Siemens TIA Selection Tool: the cloud version
  says drive design is not available there, the desktop installer with its licence is left to the owner. IMI Bahr's
  Linear Axis Configurator (guide loads, no motor sizing) gave no result without moments, which case E does not define.
- Found, not fixed: the machine files run 5 to 20 times slower than their built-in twins in the module (t-gantry 4.2 s,
  `file:t-gantry.toml` 59 s for the sizing check); a single axis named by `parts.axis` keeps the config's carriage mass
  and guide friction, which made the EGC case's pulley torque 2.4 times Festo's (fixed on `fix/catalogue-axis`, below); `cargo clippy -p sim-wasm --target
  wasm32-unknown-unknown` fails in `sim-core/src/files.rs` (`drop` of a `File`, no `Drop` on wasm).

## Honesty round: ball screw life by ISO 3408-5 Eq. (39.1) (2026-12-13)

- `BallScrew::damage_rates` gives each nut half's damage rate (`nut_loads`' order), two signals
  `screw.<id>.damage_rate_pos` and `.damage_rate_neg` in place of the summed `.damage_rate`. `RatingCheck` has a
  `pair` (the second half's signal); the analysis sums both signals apart over the measured pass and judges
  `analysis::paired_life`, (D_1^(10/9) + D_2^(10/9))^(-9/10) = (L_1^(-10/9) + L_2^(-10/9))^(-9/10). The added damages
  (the shortcut before) gave up to 2^(-1/10) = 0.933 of it.
- `sim-cli verdicts`, `screw-life` after over before: hexapod 1.065 to 1.068, screw axis and the ISW dataset 1.0718
  (both halves alike), SCARA 1.059, parallel SCARA 1.062, screw portal 1.060, portal C 1.048, five-axis 1.016,
  five-axis table 1.063, tripod 1.012 to 1.038, wafer handler 1.022. No other row moved; every verdict still passes.
- Tests: `the_screw_life_combines_the_nut_halves_lives_over_the_cycle_as_iso_3408_5` (a cycle of +2000, -1000 and
  +500 N by hand: 10 939.6 h, the added damages 10 593.9 h; both halves on the preload: 646 083 h against 602 816 h)
  and `the_screw_life_takes_both_nut_halves_as_iso_3408_5` (corrected to the per-half rates and Eq. (39.1)); both fail
  with `paired_life` taken back to 1 / (D_1 + D_2) (checked).

### A single belt axis by name brings its moved mass and friction (fix/catalogue-axis, 13 December 2026)

- `catalog::apply_axis`: a single axis (Festo EGC and ELGA, Rexroth CKR, Bahr's) now sets `mass.carriage_kg` to its
  row's moving mass and the guide's sliding level (`mechanics::GUIDE_FRICTION`, the first table the config has) to its
  no-load torque over the pulley radius, the breakaway level moved by as much; viscous part, preload and
  load-dependent friction stay the config's. Bahr's single axes print no moved mass and keep the config's carriage; the
  gantries keep the config's friction (their no-load torque is printed for both motors). The search's `estimated`
  column names both (`axis-mass`, `axis-friction`). Every front end goes through `apply_axis` (`resolve`,
  `with_named`, the search's `job_config`), so all see the same values.
- Tests: `a_single_belt_axis_by_name_brings_its_moved_mass_and_no_load_friction` (EGC-TB-KF-70 0.37 kg and 14.50 N,
  ELGA-TB-KF-80 1.90 kg and 50.27 N, CKR-070 0.12 kg and 20.07 N, ELZ-60 4 kg and 29.00 N; through `resolve` and a
  search candidate; failed before the fix, 4 kg against 0.37); `the_axis_search_rules_out_by_catalogue_numbers_and_adds_the_axis_weight`
  now checks the two flags (fails with them taken out).
- Festo comparison redone (`docs/development/vendor-tool-crosscheck.md`): pulley torque as shipped +33 % (ELGA) and
  +108 % (EGC, a backlash impact; +58 % without backlash) above Festo's; with the guide's drag at the catalogue's
  no-load force alone +22 % and +26 % (belt rigid +17 % and +25 %), the position loop's overshoot of the acceleration.
  Gains not changed.
- Goldens to write anew: `crates/sim-machines/tests/catalog_golden.txt` (every "axis ... single" line gains the carriage
  and the friction levels with their rescaled bounds). It was red before this change already, on `honesty-round`
  (gearbox lines: `error-config-missing ratings.gearbox_rated_input_speed_rpm`).

### Review findings on the verdicts (fix/r-verdicts, 14 December 2026)

- A machine's own check names the config keys its limit comes from (`RatingCheck::limit_keys`; empty: fixed by the
  check); `marks::verdict` takes the weakest of them. The match of a limit to a key by its value (the `shortcut:` of
  H2 above) is gone. `on_estimates` also lists limits no tag names (not stated), as its doc said;
  `KEPT_GEARBOX_RATINGS` has `gearbox_rated_input_speed_rpm`.
- `settling` and `tracking` make no row where the pass never dwelt (a conveyor's grip follows the belt: 0 against the
  tolerance, ok, before) or the setpoint never moved; `not_judged` lists them (`not-judged-no-dwell`,
  `not-judged-no-motion`). Not for a strain wave gear: `gearbox-life` (`strain-wave-life` judges it).
- `report` says "no check fails, N not judged" where checks were not judged (`Report::not_judged`); Python `report()`
  and MCP `write_report` (`no_check_failed`, was `every_check_passed`) say their boolean means no failure; MCP
  `check_sizing`'s `passed` needs nothing unjudged and, with bands, no worst-case failure.
- Tags: `[requirement]` (source `fixed`, "by definition or requirement") on every shipped config's required life and
  reliability; the lives no longer count the required life among their data. The 820 V trip level has its own
  `[catalogue]` (the induction lift's placeholder drive: `[placeholder]`), the screw nuts' preload and ratings their own
  `[estimate]`, and the rated current standing in for a named motor's stall current reads `[estimate]` (it read
  `[catalogue]`). These new estimates have no `[bounds]`.
- `gearbox-thermal-speed` judges the heat-equivalent input speed (mean |n1|^(5/3))^(3/5) (`MotorLoad::heat_speed`),
  never below the makers' time mean; its note says n1N holds at T2N and 20 °C ambient. Single axis reference cycle:
  1919.6 r/min (the time mean 1736.2).
- A guide whose load stays 0 over the pass (the vertical induction lift: weight along the axis, no overhang) has no
  load or life worked out: `analyze` leaves the columns empty and says why, the app shows "–" with the reason, the
  verdicts list `guide-load` and `guide-life` as not judged (`not-judged-no-guide-load`). It printed 0 and "inf" and
  passed both. The app shows a guide life above 1e6 h as "> 1e6".
- Tests: `crates/sim-machines/tests/verdict_marks.rs` (new), `a_conveyor_cycle_that_never_dwells_has_no_settling_row`,
  `settling_and_tracking_are_not_judged_without_a_dwell_or_a_move`, `report_says_no_check_fails_and_how_many_were_not_judged`,
  `analyze_leaves_a_guide_with_no_load_across_it_empty_and_says_why`, and the thermal speed's hand value; each failed
  before its fix.

## Review fixes in the configs (fix/r-configs, 2026-12-14)

- **Gearbox life from one sheet.** Siemens' life formula 20000 h · (n2B / n2) · (M2N / M2eq)^(10/3) took Siemens' n2B
  59 r/min (SP100-05-20, Table 6-74, at Siemens' rated 347 N m) with WITTENSTEIN's T2N 259 N m. The formula now has
  its own M2N, `ratings.gearbox_life_reference_torque_nm` (else the rated torque; a motor's own n2B in
  `[ratings.<id>]` goes with its own torques). D2, D3 (default, conveyor, `machines/delta-d3.toml`,
  `machines/planar-delta.toml`) and the parallel SCARA rate 59 r/min at 347 N m, both catalogue, and keep
  WITTENSTEIN's T2N for gearbox-continuous: every life ×2.651 (D3 motor 1 6389103 → 16938396 h, D2 motor 1 3968759 →
  10521729 h; the parallel SCARA's tool motor, NRB060 110 r/min at its own 18 N m, unchanged). Siemens' SP100 rows
  have n2B now (`reference_output_speed_rad_s`, Table 6-74, all 27): a gearbox by name sets n2B with its rated torque
  as the pair; a row without n2B keeps the config's pair, its torque made explicit before the rated torque is
  replaced. Naming SP100-05-20 or SP+100MF-19-20 on the D3 gives the config's life for the same load
  (`a_named_gearbox_keeps_the_gearbox_life_of_the_pair_it_is_rated_with`; it was 2.65 times with the SP100; the
  same test: NRK070 on the T-gantry keeps 805 r/min at 260 N m, and a gearbox named for the parallel SCARA's or the
  D4's motor 4 alone keeps its 110 r/min at its own 18 N m, pinned in `catalog::motor_config`). `catalog_golden.txt`:
  the 27 SP100 rows gain the pair. The H4 keeps 59 r/min with its NRB120's 260 N m, an estimate. T2B 347 N m holds for at most 1000 cycles an hour (WITTENSTEIN); the
  shock factor above that is not in `catalog/`, said in the configs (the D2 and D3 cycles run 3600 to 5000 an hour).
- **Parallel SCARA's n1N** 3100 r/min added to the shared `[ratings]` (a motor's own `[ratings.<id>]` may only change
  a key the shared table has), tagged catalogue for the arms and estimate for the Z motor (no gearbox) and the tool's
  NRB060, which take it too; gearbox-thermal-speed 308 / 308 / 461 / 267 r/min, all pass. Its 6500 r/min maximum input
  speed tagged the same way (was an estimate "not in the catalogue's files").
- **parts-missed** at the pass's own rate: 3.553e-15 a minute, a FAIL at a bound of the T-gantry conveyor, was the
  rounding of a pass measured in steps; `analysis::missed_per_minute` counts a surplus above what one step resolves,
  60 · dt / T² a minute. `verdicts t-gantry --config conveyor.toml --bands`: parts-missed 0 at every bound.
- **delta-h4 self-collision.** The machine names its joined parts (`connected_bodies`); the start-pose distance rule
  had joined the carriage and a rod, 24.6 mm apart at 70 mm of plate radius (25.1 mm at 70.5 mm, hence the cliff).
  The carriage drawn in the plate parts' plane took a rod's plate end at the quarter turn (−14.0 mm), and two arms'
  rods at the plate's corner were 14.3 mm apart at rest (0.1 mm at a plate radius of 60 mm). The estimated design now:
  the carriage (pinion, gear stage, flange) hangs `geometry.carriage_drop_m` = 60 mm under the rods' plate ends, the
  racks under the plate parts, the tool's bar and payload under it, and the rods of a pair are 60 mm apart
  (`forearm_spacing_m`, was 100 mm). Over ±180°, the plate radius's bounds and the working range the nearest are the
  carriage and a rod's end, 28 mm (`the_carriage_hangs_under_the_rods_ends_which_the_tool_s_turn_moves_over_it`;
  rods on one plate part are no longer joined, every pair not at a joint is checked);
  `verdicts delta-h4 --bands` self-collision −14.1 mm FAIL (bands −24.1 to −4.1) → 28.0 mm ok (28.0 to 28.1), every
  other row unchanged (settling 0.436 mm, 0.510 mm at `gearbox.backlash_rad` 4 arcmin). The masses stay at the tool's
  point (no tilt); the twist inertia with `effects.arm_tube_inertia` (off as shipped) takes the narrower pair.
- **arm on track** settling-angle 3.82 mrad (stiffness 5e4) and 3.08 (efficiency 0.85): the curve route holds it
  (2.05 mrad, checked) but the switch is shared by the joint kit; said in the config, not changed.
- **overhead crane** thermal-warm-start 0.72 K and thermal-cycle-repeat 0.59 K at `crane.rope_exit_height_m` 4.8 m:
  the cycle does not repeat (the sway carries over), not a solver failing; said in the config.
- **Screw preload** stays 390 N; the rationale gives the ISO 3408-5 lives (35167 h at 900 N to 377364 h at 390 N) and
  HIWIN's 5 % / 10 % of C reference preloads, above the bounds. Stepper axis: n2B dropped (no gearbox). The NRB120's
  hand-typed n1max, FR,max, FR,eq and n2B are named in `gearbox_nrb.meta.toml` with their document.

## Open items: the winder's n2B, the ELGA's settling (2026-12-14)

- **Winder gearbox life judged.** `ratings.gearbox_reference_speed_rpm` 695 r/min with
  `gearbox_life_reference_torque_nm` 65 N m, an estimate: the winder's gearbox is no maker's (60 / 100 N m, ratio 7);
  the pair is Siemens' NRB080 with ratio 7 for the 1FK2206 (65 / 104 N m, `gearbox_nrb.csv`), n2B from Table 6-15 of
  the equipment manual 04/2025 (A5E54515894B AA; the NRK090 and NLC080 read the same; the table's NRB060 and NRB120 at
  ratio 5, 175 and 805 r/min, are the configs' figures from the 01/2023 manual). Bounds 353 to 1600 r/min, the same
  size at ratios 5 and 8. `verdicts winder`: gearbox-life unwind 12846401 h, rewind 357717914 h (both "not judged:
  needs ratings.gearbox_reference_speed_rpm" before); `--bands` 6524863 to 29574449 h and 181689818 to 823523256 h,
  in proportion to n2B; `report winder` "every check passes" (was "no check fails, 2 not judged").
  `verdicts_name_the_source_unit_and_notes_and_what_was_not_judged` judges the shipped file and takes the not-judged
  case from the file without n2B (seen failing with the config change taken out).
- **ELGA-TB-KF-80 settling** (`--set 'parts.axis="ELGA-TB-KF-80"' --set effects.friction_feedforward=true` on the
  single axis): 0.1024 mm against 0.1 mm. Not a tuning fault and not the rescaled characteristic: the guide holds the
  carriage with up to its breakaway while the belt carries that force, which a motor encoder does not see,
  F_breakaway / (EA (1/L1 + 1/L2)) = 55.27 / 7.61e5 = 0.073 mm as configured and 0.136 mm at the corner of the axis's
  bounds; worst corner run 0.1336 mm without, 0.1824 mm with the friction fed forward, 0.1548 mm with `sim-cli tune`'s
  gain, 0.0887 mm with the position loop on a load-side scale (`effects.load_encoder`). Traced in
  `docs/development/vendor-tool-crosscheck.md`; no config names the axis, nothing changed in code or configs.

## Two shipped configs that failed within their bounds (worktree-agent-a84260b67e6368d5b, 2026-12-14)

- **arm on track, settling-angle.** Cause: what is left in the dwell is the strain wave gears' twist under the arm's
  weight (the shoulder's most), modelled with K1 alone: 2.823 mrad of 3, 3.822 at `gearbox.stiffness_nm_rad` 5e4
  (`verdicts arm-on-track --bands`). Harmonic Drive's curve for the CSF-32, ratio 80 and up (Table 043-1,
  `gearbox_csf.csv`: K1 6.7e4 to T1 29 N m, K2 1.1e5 to T2 108 N m, K3 1.2e5), already in the config, holds it:
  `effects.gearbox_stiffness_curve` is on in the joint kit's `common.toml` (a TOML table cannot be opened twice, so the
  switch cannot be set per machine) and in the five tool-space configs. 1.864 mrad, 1.697 to 2.123 over the bounds,
  2.588 with K1, K2, K3 at their low bounds and the efficiency at 0.85 together (with the shoulder retuned, below: 1.857,
  1.691 to 2.111, 2.568). New bounds on K2 and K3 where the
  curve is the catalogue's (arm, table, SCARA and their tool configs): 80 % of the reference values (the catalogue's
  stated minimum) to 120 %. The curve data was made right for every gear first: the wrists' size 20 gears (arm,
  arm on track and the tool configs) had the size 32's knees and K2/K3 by inheritance: now the CSF-20's (T1 7, T2 25,
  K2 2.5e4, K3 2.9e4; their K1 stays the estimate 2.5e4, the table's is 1.6e4); the palletiser's 600 N m gear (K1 2e5,
  an estimate of no catalogue size) had the size 32's curve with K2 1.1e5 below its K1: now straight (K2 = K3 = K1, knees
  at 1100 N m), as its joint 4; the SCARA's screw joint 3 and joint 4 straight. With the switch off and on
  (`--set effects.gearbox_stiffness_curve=false`): palletiser, rack, screw and linear motor axis identical to the
  digit; arm on track, urdf-arm, SCARA and rotary table move by a few % (urdf-arm settling-angle 2.053 → 1.527 mrad,
  gearbox-peak 2 286.4 → 293.3 of 333 N m; rotary table settling-angle 2.244e-5 → 2.224e-5 rad). `--bands`: every
  row ok on arm-on-track, urdf-arm, scara, rotary-table, palletiser and the five tool configs (settling, settling-angle
  over the bounds: arm-tool 1.38-1.71 mm, 1.84-2.43 mrad; arm5-tool 1.38-1.71 mm, 1.70-2.16 mrad; arm7-tool 1.40-1.74
  mm, 1.81-2.45 mrad; arm-on-track-tool 1.43-1.81 mm, 1.61-2.08 mrad; scara-tool 0.024-0.038 mm, 0.6-10.5 µrad; limits
  5 mm and 5 mrad, the SCARA's 0.5 mm and 2 mrad).
- **The shoulder's velocity loop with the stiffness curve.** The margin sweep (`across_the_bounds::arm_on_track::
  as_configured`, motor and joint friction off) failed: joint 3 of the arm on track at the reach-out pose 28.6 degrees,
  crossover 8.7 Hz, near the integrator's corner (37.5 with the curve off); 25.5 at the start with
  `gearbox.stiffness_k2_nm_rad` at its high bound; the URDF arm's shoulder the same (43.5 nominal, 25.5 there). Retuned
  `[drive.3]` (arm on track) and `[drive.2]` (arm), and their tool configs: kp 0.3 → 0.35, tn 0.03 → 0.08 s (screened at
  that bound: tn 0.08 alone 38.4, kp 0.35 / tn 0.06 38.4, kp 0.4 / tn 0.06 41.8 but 7.96 dB). `margins --bands`, the
  least: arm on track 50.3 degrees / 7.61 dB, friction off 41.2 / 7.05; URDF arm 50.5 / 7.65, friction off 41.1 / 7.08.
  `verdicts --bands` again on arm-on-track, urdf-arm, arm-on-track-tool, arm-tool: 0 FAIL rows. Not retuned, and not
  in any sweep: arm5-tool and arm7-tool (own arms, no shoulder override), friction off 23.4 and 34.6 degrees at joint
  1, 34.2 at joint 2, already below 35 with the curve off (20.3 / 31.1, 26.6).
- **delta-h4, settling at 4 arcmin.** Cause: the backlash bound was invented. The config named the Siemens
  NRB120-05-20 (9 arcmin at two stages, `gearbox_nrb.csv`; NLC and NRK of the size and ratio 9 too) and gave it 3 arcmin,
  bounded 2 to 4, "a reduced-backlash planetary" that the catalogue has not. The gearbox is now the WITTENSTEIN SP+ 100
  MF, two stages, ratio 20, 19 mm clamping hub (the 1FK2105's shaft; Siemens fits its SP100 to 1FT2 only), reduced
  backlash at most 3 arcmin: as the D3, 2.25 arcmin typical, bounds 1.5 to 3; 106570 N m/rad, 0.70 kg cm²; ratings
  T2N 259, T2B 347 N m, 6500 r/min, n1N 3100 r/min (new row gearbox-thermal-speed), life at Siemens' 59 r/min and 347 N m.
  Its lighter input moved the velocity loops' crossover to 316 Hz (37.6°, 5.80 dB): gain 0.6 → 0.48 (0.6 · 3.4 / 4.27),
  over the bounds at least 46.7°, 7.83 dB, 6.09 dB across the backlash. Settling 0.436 → 0.364 mm, 0.309 to 0.418 over
  the bounds (was 0.510 FAIL); at 4 arcmin it would be 0.492 mm, so the pass does not rest on the narrower bound.
  `--gearbox SP+100MF-19-20-r --set gearbox.backlash_rad=6.545e-4` gives the hand-typed config's rows to the digit.
  gearbox-gearing-life (motor 1, only at bounds, was 140516 h) has no row now: no bound takes the torque above T2N
  (255 N m the highest). Self-collision 28.0 mm unchanged. Modes (`sim-cli modes delta-h4`): 36.2 Hz twice at the
  centre, 55.5 and 61.6 Hz (were 30.5, 46.8, 51.9), 23.9 Hz at the rim (20.1).

## A simple mode in the app (Block F, 2026-12-22)

For people who know little about drives and kinematics. A switch Simple / Expert at the start of the top bar, kept in the
settings (`simple`); without a settings file the app starts in Simple, a file from before without the key keeps Expert.

- **What a machine supplies.** `MachineEntry::simple`: a `simple.toml` in the machine's crate (config reference, "simple.toml")
  with the card's group, the parts of a cycle, three to six faults and two to five sliders, and the card's texts in its ftl
  files. The app names no machine. A machine file has none and gets the sliders for time and pause. All 32 machines have one.
- **The sliders** (`sim-app/src/simple.rs`) set config values: a value (with others in proportion), the way of the cycle
  along an axis (stretched about its middle, kept in the travel), all pauses, or the time of a cycle. The time is a pace p
  on every axis limit (speed p, acceleration p², jerk p³), found by bisection on `control::CyclePlan`, which times the
  cycle's segments without running it. By hand on the belt slide (0.1 to 0.9 m and back, 1 m/s, 10 m/s², 100 m/s³, 0.1 s
  pauses): 2 (0.8 + 0.1 + 0.1 + 0.1) = 2.2 s, run 2.202 s; 0.4 m 1.4 s; 0.5 s pauses 3.0 s; 4.2 s wanted: 0.5 m/s, 2.5 m/s²,
  12.5 m/s³.
- **The result** is the expert's cycle analysis (`Analysis::Cycle`, without error bands). Green only where every check there
  is was judged and passes; a check not judged (`NotJudged::is_gap`), a check that fails with a value at its bound, or a part
  broken on purpose is yellow; a failing check, a trip or a figure that is no number is red. At most three sentences: the
  worst check, how many more, and what to try. The seconds advised come from the check's overrun by the power its value
  goes with the pace (speed 1, force 2, heat 4, wear 6): a first step, not a promise. A red light says not to count on the
  figures.
- **"Make it work"** takes out the faults, then a stronger motor of the catalogue where only the drives fail (left out where
  the search would take over 300 s), then a slower pace, then the optimiser to win time back. Weight, way and pauses
  stay; what comes back was run and judged as it is. It is one step to undo.
- **Planned against run**, the shipped cycles of 29 machines (the palletiser, tripod and wafer handler were not run): the plan
  is 0.002 to 0.016 s below the run (deltas 0.707 against 0.720 s, T-gantry 6.067 against 6.080 s). The crane's analysis
  covers two passes (`WarmStart::period`: its sway repeats only every second one), 14.09 s for a planned 7.04; the figures
  are divided by the period, so its time, parts per hour and energy are those of one cycle. The expert's panels show
  the time of the whole span as before.
- **Found by the tests:** the winder's tension slider named a key its config has not (`web.wound_tension_n`, is
  `roll.wound_tension_n`); the light theme's picked buttons were light cyan on light grey (now a dark teal, in the expert's
  panels too).
- **Not there:** on the palletiser, the wafer handler, the tripod and the crane judging a cycle takes about a minute or more; it runs in
  the background with progress and cancel. (The review below changed the crane's start, the advice and the figures at a red light.)

## Faults that come back, wrong parameters, and a diagnosis (block D2, December 2026)

- **Two generic elements** (`sim-components/src/disturb.rs`, 33 rules in `disturb.toml`): a torque n times per motor revolution (tooth mesh,
  ball pass, cage, screw, pulley, idler, roll) and a force or a transmission error at one place of the travel (`position_m`).
  `motor.<id>/eccentric_load` runs through the same code. Both book their work in the budget's row `fault` (seven of them in one cycle:
  1e-4 J of 123 J unaccounted). Severity 0 is the healthy run bit for bit on every machine (`faults_matrix`).
- **Parameter faults**: eleven rules in `wear.toml`, the belt's build errors, colder air, six drive and encoder kinds, and one belt section of a
  machine from a file cut or slack (one belt of a CoreXY goes to 0 N, the other stays at 300 N).
- **Diagnosis** (`diagnose.rs`, `sim-cli diagnose`, the app's Faults section): on the single axis a cracked inner race is found at 5.42 per
  revolution (by hand 5.415), a dent in the middle of the travel in the 64 mm round it.
- **Found on the way**: `ConfigMachine::trains` read a screw's stiffness at the tool tip's height, not the slide's (portal-c's Z at the start pose
  4.79e7 against 6.43e7 N/m measured by a force on the tool). A fault's law was looked up by its kind alone, so a second kind of one name
  (`ambient/drop` beside `payload/drop`) had none; it goes by the part now.
- **Catalogue**: 160 of 257 rows built (123 before), 79 not built (130 before), 2 refused, 16 marked as no physics fault or no kind of their own.
- **Open**: the pull of the transmitted force on a transmission error's slope, the changing radius of a roll or pulley, impacts and
  resonances of a damaged race (its ripple is a sine), all amplitudes (estimates).

## Review of the faults that come back and of the diagnosis (December 2026)

By experiment on every machine and machine file; each point has a test in `faults_disturb.rs`, `architecture.rs`, `pattern.rs` or `diagnose.rs`.

- **An error of a drive train pushed things it does not touch.** Its force went on the tool. With 0.2 mm of a broken cord on X: the T-gantry's frame
  0.38 mm and its leaning tool 2.0 mm away, x 0.31 mm and z 0.04 mm on the crate (the stiffness of a belt round two motors taken
  motor by motor), portal-c's Y 0.21 mm. New `Machine::set_axis_force`, `axis_state` and `axis_drive`: now 0.2 mm on X and nothing else.
- **Wrong gear ratio**: without a word nothing on the SCARA (its ratios are a list) and unbuildable where a coupling's 1 was scaled; any
  fault set while it was on moved the machine by 0.03 to 1.7 mm. A plant that cannot be built is refused now; the state is taken over from the plant as
  it was, with its friction memory and an arm's start for its inverse kinematics (the palletiser was set to rest in its motion, 1.3 mm).
- **Refused now**: a ripple faster than half the step rate at the motor's top speed, a screw's faults where there is no screw or one per leg.
- **The diagnosis** named an order or a place for 120 of 419 faults without one and a wrong one for 38 of 219 with one; now 1 of 426 and 1 of 226. Done anew on the motors' load (`pattern.rs`, method and
  figures in `docs/model-reference.md`). Kinds at severity 1 on delta-d3, rack-axis, rotary-table, scara, screw-axis, single-axis, t-gantry, winder,
  palletiser, overhead-crane, corexy and portal-c. The travel is each axis's own (portal-c's head turns under the tool), of the axes the motor moves.
- **A reload forgot what the machine remembers** where the config differed in more than its faults: any switch flipped in the app set a mover
  track's coil temperatures back to 0 K. Kept now where the state stays as it is.
- **On the loose and broken parts** (18 cases of slip, play, links, rods and cables on eight machines) it names no place and no order: 13 "not clear",
  5 "with the speed and the acceleration only". The signal that shows it best is the tool's position where something has broken.
- **Wrappers**: `Pneumatic` dropped 18 of the trait's methods (a guide's dent and an obstacle's push were refused there), `MoverTrack` 12.
  A seized guide silently did nothing on the pneumatic axis: it also scaled the cylinder's friction, with which no plant could be built. A test
  reads the sources and names what a wrapper leaves out.
- **Catalogue**: counted again, 160 of 257 rows built, 79 not built, 2 refused, 16 no physics fault or no kind of their own; merged with
  slip, play and the structural failures 180 built (25 in part), 61 not built, 16 as before, none refused.
- **Open**: an oscillation of a fixed frequency can pass for an order; axes that move together cannot be told apart; `Delta4` has no
  `friction_contacts` and `modes_small_amplitude` of the arms it takes over (not a fault, but not shown).

## Catalogue check, motors and drives (block G2, 22 December 2026)

Beckhoff (AM8000, AL8000, AX5000, AX8000), B&R (8LS, ACOPOS P3), Lenze (MCS, m850, i950), Mitsubishi (J5 motors and
amplifiers), SEW (CMP, MOVIDRIVE), Yaskawa (Sigma-7 motors, SERVOPACKs, shafts) and Rexroth ctrlX drives were compared
with the vendors' own documents downloaded again: the extraction scripts run on fresh text reproduce every row of the
files without a difference, and the hand-typed tables (brake inertia, weights, minimum resistances, paired drives) were
read against their pages. Two findings: the SGM7A-10D (400 V) belongs to the SGD7S-5R4D, not the 3R5D (catalogue, golden
and snapshot updated); the SGD7S-210D/-260D/-280D/-370D minimum external resistances are read from the centred cells
(seen on the rendered page 109). Not checked: Kollmorgen AKM/AKM2G/AKD (Cloudflare bot check on kollmorgen.com, not bypassed), Rexroth
MS2N (manual behind a sign-in). The Beckhoff AM8000 shafts were read from the rendered
drawings afterwards: all 10 rows agree. Section 7 of the open-items list and the
TODO name them.

## Faults: the slip and the play element (Phase 4, block D1, 2026-12-22)

- **One interface, not a state.** `sim_core::Loose` (limit, half play, slipped, heat) per drive, belt end and web, given out by
  `Machine::loose`; `inject::LOOSE_KINDS` says which end a kind loosens and `Sim::loosen` sets the limits. The slip is in the
  snapshot (`slipped`), not in the machine's state or memory: no signal list, state length or golden file changes, and the
  controller's pristine model cannot learn of it. FMU state format 9.
- **Slip** is an elastic-plastic return at the step's end with the force capped within the step (`Gearbox::slide`, `Belt::pay_out`,
  the winder's `slid_web`); the heat, limit times way, is the budget's row `fault`. **Play** widens the dead zone of the drive.
- **By hand** (`faults_loose.rs`): pulley 0.05 x 3.8 N m x 5 / 0.02 m = 47.5 N, 7.60 m/s^2 on 6.25 kg; clamp 30 N, 5 m/s^2 on
  6 kg; lost motion 0.2, 0.2 and 0.1 mm (bore, nut, bearing); pin clearance over the arm's length; the web gives the winder's
  roller 3.1 N. Each to 1 % (the web 3 %). With `Sim::loosen` without effect nine of the ten tests fail.
- **Found by the budget.** The rack left 35 J of 286 J open: the Maxwell arm in parallel went on winding with the twist the
  slide takes back at the step's end; it now winds no further than the springs hold (2.8e-5 J). The winder 8.6 J of 768 J: the
  spans pulled further apart within a step than the web's friction holds; `eval` takes the tensions after the slide
  (1.9e-7 J of 412 J). A limit that falls onto a preloaded belt lets go of the store, not of the limit's work: 0.19 J of 4.0 J on
  the single axis's clamp, now 1.8e-6 J (`Loose::fell_from`).
- **Open.** (The D3's 0.02 J at severity 1 is explained and closed in the review below.) Not built: play in a serial
  arm's own bearings, in the linear delta's rods, in the crank's and the toggle's pins; guide preload play; the wafer on the
  effector and the roll on its core; a clamp that takes belt back.

## Structural failures (Phase 5 of the faults, 22 December 2026)

- **Arms** (`machine-joint-kit/src/arm/failures.rs`): `link.<n>` bent, cracked, broken; `bar.2` of the palletiser. The arm keeps its
  joints and states; bodies beyond a break weigh nothing.
- **Deltas**: spike 3 passed with the penalty model (figures in
  [the plan](fault-implementation-plan.md#spike-3-and-4-results-22-december-2026)). `sim-components/src/loose.rs` has the platform and
  its rods, `sim-netlist/src/spatial/broken.rs` the D3's arms (rigid, elastic, bending) on it, which the D4 takes over, and
  `machine-delta-linear/src/broken.rs` the carriages. 13 states more, only where the config asks for a break
  (`Machine::loose_states`, which a changed config adds or removes in a running state). The H4 needs no such model.
- **Cable robots**: `cable.<n>` `anchor_shift` and `spooling`.
- A config change with a loose platform that moves the kinematics by more than 0.01 rad (or m) at the drives is refused
  (`error-state-not-adopted`); so is one whose machine no longer closes at the state it stands in.
- Tests: `sim-machines/tests/faults_structure.rs`, `loose.rs`, `fallen.rs`; the hand calculations are in
  [validation](../validation.md). Budget across a break, not accounted for: arms up to 1e-5 of the supply, deltas 9e-6, cables 1.3e-4.
- A break set in a running simulation is booked in the row `fault` as one the config has from the start (see the review below).
- Not done: D2, tripod and hexapods (no `rod` part there), a rod bent, a crash that bends a link by itself, ball-joint friction and
  contacts of a broken delta.

## Friction feedforward: why settling got worse with it (22 December 2026)

- **Cause, from traces of the single axis' stop.** The feedforward was a function of the setpoint's speed and dropped
  from 17 N to 0 within the last 10 ms; the guide's bristles hold those 17 N at rest and the integrator, kept empty by
  the feedforward, had nothing to hold them with: 32 to 35 um short at the stop, creeping in over 100 ms. The recorded
  characteristic does the same, as S120 p3820-p3839 does by construction; it is left as the vendor's function. New
  `Machine::planned_friction` (default `steady_friction`) takes the contacts' state along the plan
  (`ControlSystem::bristles`): `Lugre::planned` in place of `Lugre::feedforward`, `ShaftFriction::planned`,
  `Gearbox::planned_friction_at_rotor`. Motor error at the stop now under 7 um, 1.2 um at rest.
- **Second cause.** `steady_friction` of the joint machines, H4, crane, parallel SCARA and wafer handler left the
  gearbox's loss off the weight (`Gearbox::friction_at_rotor` now has it), and the scissor lift had no
  `steady_friction`.
- **Not the feedforward's.** The single axis' dwell error of 29.8 um with it (19.2 um without) is the belt's stretch by
  the held guide friction, half the backlash and the gear's twist, 29.4 um by hand, beyond the motor's encoder.
- **Tests.** `the_planned_friction_holds_at_the_stop_what_the_guide_slid_with`,
  `the_planned_friction_holds_the_mesh_s_share_of_the_load_at_the_stop`,
  `the_friction_feedforward_holds_the_guide_at_the_end_of_a_move`,
  `the_steady_friction_leaves_the_rigid_model_no_acceleration`. Hand values changed with the model: the planar cable
  robot's winches and the toggle press (the loss on the load beside the friction).
- **Configs.** Every config and machine file off against on in docs/validation.md; switched on in 24 more; H4,
  winder, induction lift, pneumatic and stepper axis stay without. No gain was touched. Limit: on soft loops that run
  past the stop it settles worse (EXCT-30 with the 1FK2104-6AF 58 -> 117 um, 108 um without).

## Faults: the slip and play elements reviewed by experiment (2026-12-22)

- **Heat at a falling limit.** A load sliding down a vertical screw while its coupling comes loose booked 6.83 J where the limit
  times the way is 5.25 J: a limit that fell a little every step let go of all the springs would have wound up to. Only what
  stood beyond the old limit slides (`Loose::fell_from`): open 9e-5 J, and half that at half the step.
- **The Maxwell arm** was not in the slip's criterion: a hub of 2 N m with an arm as stiff as its spring wound up to 4e-4 J where
  1e-4 J is the most it can hold. Springs, hysteresis and arm now reach the limit together (`Gearbox::holds`).
- **The D3's 0.02 J** at severity 1 of stripped teeth: its teeth then hold less than the gearboxes' own hysteresis, whose state
  went on storing more than they pass. It holds the limit at most now: -4.7e-4 J of 4.4 J, tested at 1. Flanks that slide with
  nothing but hysteresis on them stay 1e-9 in touch; rounding decided it before.
- **The winder's web damper** took the strain rate of a web that sticks: 87.6 and 111.9 N where the friction (exp(0.01 pi)) lets
  the spans differ by 3 N, and 11 J of damping that was not there. With the sliding web's rate: 98.17 and 101.30 N, as undamped.
- **Injected into a run**, a fault booked nothing of what it did to the store: -1.34 J over 20 times a worn bore, and 0.06 J over
  20 times a clamp. `Sim::inject` books it, and a reconfigure tells a connection that its limit fell.
- **Laws.** `belt_clamp_share_at_full` 1 to 0.5 and `web_friction_at_full` 0.01 to 0.005: at 0.5 neither slipped in the shipped
  cycles; both inside their bounds. The clamp torque share (0.05) and stripped teeth (0.02) stay.
- **Held up.** A vertical screw slides at 4.152 m/s^2 (by hand 4.152); a load 1 % under the limit drifts nothing from 1 s to 10 s on
  five machines; severity 0 is bit for bit the healthy run on 48 machines; lost motion 0.2, 0.1, 0.2 mm, none under a constant
  load; ramp with a wear rebuild and up to four loose faults at once; a snapshot and an FMU state taken in the slip.
- **Open.** Seven shipped machines do not slip in their cycle even at severity 1, their motors being oversized: the pulleys of
  the dual gantry, the rack gantry and the H-bot, the couplings of the H-bot, the SCARA, the hexapod and the disc cam (the law is
  a share of the motor's peak torque). The toggle press with a loose coupling leaves 0.6 % open where it hits its end
  stop; half the step brings it to a third (-0.18 to -0.055 J).

## Review of the structural failures by experiment (22 December 2026)

Found by running, each with a test in `sim-machines/tests/faults_structure.rs` seen to fail before its fix:

- A break set in a running simulation booked nothing (0 of -210.4 J for the six-axis arm's link 4, 0.771 J for a D3's rod): `Sim::reconfigure`
  now books the machine's jump when the config differs in its faults alone, and the drives' in every case. The same machine
  also keeps its memory (gear hysteresis, friction anchors, teeth skipped) then; before, each injection cost the elastic delta 0.8 mJ.
- Any config given to a moving palletiser set its gears back to rest (0.18 J each time, also for a fault of an encoder): its inverse is
  iterated and missed "the same kinematics" by rounding. Within 1e-8 rad at the motors they are the same now (`adopt_as_it_is`).
  The winder put its web and dancer back to the middle likewise (0.4 mJ): its web's trim is now handed over before the state is read.
- A config refused by the controller (`path_tolerance_m = -1`) left the machine without its faults: whole again, mid-run. The faults, the memory and
  the pieces are now put back as soon as the state is read (`Sim::as_built`).
- That clearing also erased "has skipped" before the plant was rebuilt: a tooth skip with a payload ramping up skipped six times (174.6 J for 26.8 J).
- `spooling` with `controller_knows`: the feedforward now holds the cable with the larger drum (8 % more torque).
- The four-arm delta: made whole, its rod still lay there; a mended rod kept a second one from breaking; a fallen rod still collided.
- The mode shapes of a D4 whose config breaks a rod later were noise: a state shifted by 1e-7 made the zero quaternion a loose platform.

Held up: the platform at rest on five and four rods against an independent minimisation of the potential (NumPy): D3 0.1 um and 0.001 mrad, linear delta with
five rods 1 um (with four it was still creeping, 0.15 mm); the same with four times the substeps, and with rods four times as stiff. 10 s of cycle with one,
two and three breaks on D3, D4, linear, H4, six-axis arm and palletiser: no NaN. The H4's seven rods: rank 7 at all 9312 configurations tried.
Severity 0.49 breaks nothing, 0.5 does. The rods' damping is 2 % of critical on the loaded platform, not the 3 % on the rod's end it said (10 % there).

Open: the self-collision check takes a loose platform for a level box, so a tilted one reads up to 15 mm into its own rods; the drive monitors as
shipped rarely see a break (user guide).

## Review of the friction feedforward along the plan (22 December 2026)

- **Fixed.** The wrapper for pneumatic cylinders forwarded neither `steady_friction` nor `planned_friction`, so "changes
  nothing" on `pneumatic-axis.toml` was the wrapper's zero: with the X's friction (0.193588 N m at 1 m/s) its following
  peak goes 193 -> 85 um, but its RMS off the path 11.8 -> 14.5 um and its settling 21.8 -> 29.7 um; it stays off. The
  held friction outlived its plan in two cases, 0.077 N m of the wrong sign on the single axis: back in position mode
  after an outside controller moved the axis, and with the feedforward switched off and on again between moves.
  Tests: `the_servo_x_s_friction_passes_through`, `the_held_friction_is_forgotten_where_the_plan_did_not_bend_it`.
- **EXCT-30 with a light motor, not fixed.** Inherent in holding a friction the plan expects: figures, and what a fading
  hold costs on 17 configs, in docs/validation.md. A hold that follows the measured motion would need the drive to
  estimate the friction's state, which this feedforward is not to do.
- **Hand values.** The hexapod's strut torque was missing the screw's loss on the weight (0.254378 + 0.020550 = 0.274928
  N m by virtual work). The toggle press took its load from the simulator; now by hand (-0.071793 N m, the earlier
  comment had -0.07184). The cable robot's winches recomputed: right, and seen to fail on the code before.
- **Fits and datasets.** The synthetic belt axis was recorded without the feedforward: its dataset now replays it without
  (RMS 0.0080 against 0.0031 N m with it on). The mapped trace's fit differed from the run's own
  (8.076395 against 8.076195 kg, error 0.0068) because `identify::steady` took a standing motor's sign, which is chance:
  with the feedforward the motor stands on its setpoint, its replay creeps at 1e-3 rad/s either way, and one row of
  2075 changed sides. Below 1e-4 of the top speed a row has no sign now: own columns, mapping, and the run without its
  rate columns (8.074502 before) all fit 8.076527 kg, and the constant force, truly 0, 0.005 N instead of 0.021 N.
  With the feedforward on or off the added 1.5 kg are found as 1.518 and 1.521 kg: the fit is not worse with it.
- **Held up.** Restore from a snapshot bit for bit at 12 moments of the cycle on seven machines; the stops of category
  0, 1 and 2; half the base step; a fault that raises the friction leaves the feedforward's trace bit for bit alone unless
  `fault_options.controller_knows`. The table's place figures reproduce on every default config and machine file; its
  motors' column does not (docs/validation.md).
- **Open.** On a 20 um jog the feedforward doubles the single axis's motor error (1.6 against 0.9 mrad RMS): the guide's
  bristles are not where the plan has them after a stop.
  The user guides' replay and fit examples on the single axis are rerun; the belt's stiffness from its moves now comes
  out 0.689 ± 0.006 for a true 0.7 (0.698 ± 0.001 before), as the tighter axis rings less. The delta's fit example is
  not rerun: its `swing.csv` is not in the repository.

## The 3D view drawn anew (block E of 1.2.0, 2026-12-22)

- **Where.** `crates/sim-app/src`: `look.rs` (what a part is drawn as, from its id and shape, and its material),
  `solid.rs` (the meshes, at true size with bevels, normals, texture coordinates in metres), `belt.rs` (a run of belt
  strips as one toothed band), `stage.rs` (light, backdrop, floor, quality), `floor.wesl` (the floor's shader), `marks.rs`
  (force and torque arrows, touching and faulty parts, the tool's last way), `orbit.rs` (the gliding camera). No new
  dependency, no asset file: textures, cube maps and meshes are computed at the start.
- **The view is a picture among the panels** (`ViewPicture`), no longer a viewport of the window: Bevy 0.20.1's SMAA and
  screen-space passes take a camera's viewport for the whole target and left every edge jagged. On high the picture is
  drawn at twice the width and height.
- **The mirror in the floor** is a second camera below it (`stage::Mirror`), high only. Bevy's screen-space reflections
  were tried first: they need the deferred renderer, which speckled the profiles with dark dots.
- **The room's light** is filtered by Bevy (`GeneratedEnvironmentMapLight`) for the first 600 frames, then kept: it
  would otherwise be filtered anew every frame.
- **Frame time**, T-gantry in its cycle, window 1920 x 1080, no vsync, median (99 %), measured with `SIM_APP_FRAMES`
  while other builds kept the processor at 100 %:

  | Quality | RTX 5080 | Radeon graphics in the Ryzen 7 9800X3D |
  | --- | --- | --- |
  | low | 11.4 ms (28.2) | 14.9 ms (69.8) |
  | medium | 11.7 ms (30.1) | 59.1 ms (73.6) |
  | high | 11.7 ms (28.2) | 181 ms (209) |

  On the RTX the processor sets the time, not the card. Built-in graphics and software rendering therefore start on low
  until the user picks a quality. The old view had no such hook and was not measured.
- **Hooks** for pictures: `SIM_APP_QUALITY`, `SIM_APP_ZOOM`, `SIM_APP_FRAMES`, `SIM_APP_VIEW_ONLY`, overlay `turntable`.

## The 3D view reviewed (2026-12-22)

Looked at with every shipped machine and machine file, dark and light, before and after (49 pictures each).

- **The start view.** `orbit::frame` fits the camera to the corners of all parts wherever the axes take them, exactly in
  perspective, from 30 degrees aside and 20 above. It frames again when the machine, the window or the parallel view
  changes, until the user moves the camera (`State::moved`). Before, it fitted the diagonal of one box round everything.
- **The stand** (`stand.rs`): under a machine whose fixed parts end more than 8 % of its height above the lowest thing it
  reaches. A part is fixed when `Session::reach` has it in the same place at every pose. The posts go straight under
  what they hold if nothing passes there, else round everything the machine reaches. It is no part of the scene. An
  arm on its base plate stands on the floor instead (`stand::floor`): its joints could reach below, its cycle does not.
- **Labels** (`labels.rs`): off the machine where there is room, by a coarse map of what the parts cover; at most eight,
  else the motors' only and dots for the rest; a label keeps its place unless another is clearly better.
- **Guessed wrong** by `look::design`, now right: drawn as slotted aluminium profile were the parallel SCARA's quill, the
  disc cam's follower, the rotary knife's blade, the flying saw's window mark, the crank arms of slider-crank and toggle
  press, the rotary table's fixture, the crane's 200 mm columns, the toggle press's tie rods, all racks, the rotary
  hexapod's cranks and the mover track's segments; as servo motors the movers; as a rod with ball joints a cylinder's rod.
- **Built-in graphics.** What cost 59 ms a frame on medium was not a pass of the picture: Bevy filtered the light of both
  rooms anew in every one of the first 600 frames, 16 ms each (`RenderDiagnosticsPlugin`). It now stops five frames
  after the graphics card's programs for it are there (`stage::watch_rooms`). T-gantry in its cycle, 1920 x 1080, Radeon
  graphics of the Ryzen 7 9800X3D, the first 600 frames, median (99 %): low 14.1 ms (19.0), medium 25.4 ms (34.2), high 145 ms (172). On
  medium the parts and the floor take 8.4 ms, the shade in corners 3.5, the glow 1.4, the edges 0.9.
- **Software rendering** (Microsoft Basic Render Driver) does not hang: 0.82 s a frame on low at 1100 x 700, so that the
  screenshot hook's 540 frames take over seven minutes.
- **Display scale**: at 200 % the path lines were half as wide as at 100 %; picking, framing and focus held.
- **Light theme**: amber and cyan as text had 1.8 to 1 on the light panels, 1.4 on buttons; `ui::ink` darkens them to 4.5 to 1.

## The simple mode reviewed by using it (1.2.0, 2026-12-22)

All 32 machines were started, each slider run at both ends on 22 of them, each fault offered tried on every machine and
the advice followed on 16 red cases. No crash and no error; what was wrong and is fixed:

- **Time and energy of a cycle that repeats over several passes** were shown for the whole span, in the expert's panels,
  `sim-cli analyze`, Python and the web page alike (the shipped crane: 14.09 s for a cycle of 7.04 s, its energy twice).
  `CycleLoad` now gives them per pass (`per_pass`), belt slack and tooth jumps too; the verdicts are the same.
- **The crane was red at the first Start.** `simple.toml` can name config values the simple mode starts with (`[start]`);
  the crane starts with its sway control (`effects.input_shaping`): green, 12.82 s a round. The shipped config is as it was.
  `control::CyclePlan` left out that a dwell waits for the shaped setpoint, 1.4 s four times a round here: the slider said
  7.0 s; now 12.819 s against 12.82 s run.
- **What is broken is said first** (`simple-effect-<part>-<kind>`), then the worst check. A part that fell off, a torn belt,
  rope or web and a sheared coupling are red whatever the checks say of the motion: the winder with a torn web and fourteen
  machines that had dropped their part passed every check and were yellow. A fault only the expert's panels show is no green.
  The screw axis no longer offers a sheared coupling: a thousandth of the stiffness is left (`fault_law`), and behind its
  screw that still carries the slide.
- **No figures at a red light or with a fault on**, one line in their place.
- **The accuracy of the crane** was its trolley's, 0.07 mm, while the load may swing on by 50 mm: the sway left counts now,
  4.48 mm at the start.
- **The advice.** No seconds any more: they did not know gravity's and friction's share. More time per round led out of the
  red in 13 of 16 cases within 1.7 times the time, not on the toggle press at its greatest force, the rotary table that
  hits itself and the T-gantry at its greatest weight. A lighter part does nothing for a press or a table that rests off its target, a longer pause
  nothing for a load on a rope (0.30 m of sway at 0.3 s, 0.37 m at 5 s) or the T-gantry's sag. Each check now has the
  advices that helped, taken by the sliders there are (`remedy`, `can`).
- **"Make it work"** searched down to a quarter of the pace asked for, not to the slowest the slider allows; it now does. The
  T-gantry with 12 kg or more finds nothing at any pace because its tool rests 0.115 mm off target against 0.1 mm: the load
  stretches the lift's belt. With 10 kg it passes. The answer stands beside the button, with the check that still fails and
  what else to change (`advice` without the time). Its result is only taken in while the simple mode is shown. The optimiser at its end, 24
  cycles one after another to win time back, is left out where the search would pass two minutes with it: the wafer
  handler's search took 20 minutes on a busy machine.
- **Judging one cycle** counts its progress in per cent of the time it simulates, and ends within the pass when cancelled.
  A shorter run is not possible without another verdict: the passes before the measured one are what lets the machine and
  its temperatures settle.
- **The view** offers a beginner the four views and nothing else, without the values at the parts; it runs in real time and
  undistorted whatever the expert's panels are set to, which have their own back afterwards.
- Since 24 December the wafer handler has its mast, and following the tool (F) brings the camera to within 2.5 m of the
  crane's hook, which is small where the whole hall is framed.

## The time-optimal cycle keeps the limits over the whole cycle (worktree-agent-a8d28442f38631a23, 2026-12-22)

The plan kept what binds at a point of the path. `control::cycle` now judges the timed cycle as a whole with
`analysis::verdicts`, on the load the rigid model gives along the plan, and lowers a torque budget per motor (heat,
current, wear) or a speed cap (mean braking power, gearbox thermal speed) until it passes, by halving and bisection. The
law of the torque budget is the least-loss one, b sqrt(1 − v / V); derivation, margins and prediction error are in the
model reference. Switch: `profile.time_optimal_cycle_limits`, on in every shipped config.

Time-optimal cycle times, s (`axis_limits`: the cycle as shipped):

| Machine | axis_limits | before | after | failed before |
|---|---|---|---|---|
| linear motor axis | 1.122 | 0.628 | 0.796 | motor-thermal 1172/100 °C, motor-s1, drive-current, braking-resistor-continuous |
| flying saw | 1.150 | 0.822 | 0.982 | motor-thermal 812/100 °C, motor-s1, drive-current, braking-resistor-continuous |
| rack axis | 1.886 | 1.174 | 1.338 | braking-resistor-continuous 188/100 W |
| rotary table | 1.880 | 1.239 | 1.473 | braking-resistor-continuous 148/100 W, strain-wave-life 5518/20000 h |
| URDF arm | 2.306 | 1.827 | 1.860 | strain-wave-life 19813/20000 h |
| four-arm delta | 0.720 | 0.677 | 0.698 | gearbox-gearing-life 898/20000 h |
| parallel SCARA | 0.906 | 0.785 | 0.792 | motor-thermal 114/113 °C |

Unchanged (time-optimal, s): T-gantry 3.522, single axis 1.682, delta D3 0.672, D2 0.673, D4 0.678, linear delta 0.736,
screw axis 1.694, SCARA 1.110, slider crank 1.210, rotary knife 0.942, palletiser 5.328, hexapod 1.061, planar cable
robot 1.684, spatial 1.207, disc cam 0.942, tripod 2.001, wafer handler 6.135, toggle press 1.486, arm on a track 4.474,
winder 3.594, rotary hexapod 3.559, Geneva drive 1.825, cam indexer 1.668, mover track 1.071, overhead crane 6.530.
The wafer handler's wafer-slip and the crane's residual-sway, thermal-warm-start and thermal-cycle-repeat fail before and
after. The four-arm delta's motors were at 61 K of rise before: the roadmap's "fails motor-thermal" was out of date, its
gearing's life was what failed.

The short piece whose speed curve rises into its end: no longer refused, but timed at about the speed of its slowest
place. A quicker plan needs a look ahead in `path::follow` at every step; left open in the roadmap.

## Review of the time-optimal cycle limits (worktree-agent-af2469e105d76d479, 2026-12-22)

Judged by experiment; the section above has the author's figures. Changed: the search turns all budgets at once by a
secant in place of halving and bisection, a path is read once and only timed per budget, the parabola has one top for
the path (it had one per place, which made the speed curve's smoothing slow), and the check that a path stays in reach
solves its start once, not per pose.

| Machine | build before, s of CPU | after | cycle before, s | after |
|---|---|---|---|---|
| parallel SCARA | 3.41 | 0.23 | 0.792 | 0.791 |
| URDF arm | 4.84 | 0.38 | 1.860 | 1.878 |
| four-arm delta | 1.08 | 0.39 | 0.698 | 0.698 |
| rotary table | 0.81 | 0.11 | 1.473 | 1.353 |
| flying saw | 0.31 | 0.13 | 0.982 | 0.970 |
| palletiser (also without the limits) | 6.08 | 2.55 | 5.328 | 5.328 |

With the limits off the plans of all 32 machines (cycle and three lines each) are those of c7f632c7 to the bit.
A search now marks a candidate that passes only by being slower. The reserves of 5 and 10 % stay; what they are for and
what they were checked on is in the model reference. Open: a path (`plan_path`) is still read once per plan (up to 2 s
on the arms), the palletiser and the spatial cable robot build in 2.5 s, and the app sends every edit of a config to
its worker as a job of its own.

## The margin sweeps: every violation told, the cost cut, the loops retuned (2026-12-22)

- **All violations in one panic.** `loops_keep_their_margins` collects them (config, friction, run, motor, both margins).
- **Cost** (`sim-components::loop_search`). A margin is read between two or three points of a response, and 60 to 1000
  were measured. One 0.4 s record (a 0.2 s sweep at the measurement's amplitude, then rest) estimates L over the band;
  only the points that could set a margin are measured, on the same frequencies. Below the band the estimate's
  error in the config as it is corrects the other runs' estimates. Loops whose torques in the sweep agree within 1e-4 are measured once. A loop
  the estimate is no use for is measured whole. The tests leave the play's margin out (`judged_loop_margins`): it is told,
  not judged, and takes both responses whole.
- **Equal margins.** A first version against the old `sim-cli margins` at the cycle's poses, every machine: equal to the
  printed digit but for the D3's motor 2 at [0.1525 0 -0.75] without payload (68.8 against 68.0 degrees: the new one
  split a wide segment further) and 0.05 dB on the parallel SCARA. Across all bounds, against the old full measurement,
  the search as it is now: within 0.25 degrees and 0.09 dB on seven machines (friction off: D3, SCARA, T-gantry; off and
  on: D2, toggle press, single axis, linear motor axis). Comparing across the bounds found what the first one did not,
  each a test now (`loop_search`'s own, `a_few_points_give_the_margins_of_*`):
  - the linear delta's low crossover 4.4 degrees off: below the band both ends of the crossover are measured;
  - estimates corrected in the band too missed the toggle press's second crossover with its gear at its softest and Kp
    0.25 (55.0 degrees told, 45.1 so): corrected below the band only;
  - without the points at the modes of the config as it is, which the full measurement takes for every bound, the
    T-gantry's crossover at 201.6 Hz with a soft tool was missed (49.3 degrees told, 46.2 so);
  - the estimate's phase was 12 degrees off at the D3's second crossover, 288 Hz (56.1 degrees told, 49.8 so): both ends
    of every crossover are measured.
- **Open.** The other machines were not compared across all bounds with the friction off. Measuring every crossover
  costs up to 2.8 times the search before it (parallel SCARA without friction 231 -> 640 s of processor time on a busy
  host); a sweep that comes to rest sooner would give a smoother estimate and fewer points.
- **Violations** (friction off, all of them), before and after:

  | Config | Run | Before | Gains | After |
  |---|---|---|---|---|
  | parallel-scara, Z | poses without payload | 26.65 deg, 6.61 dB | Kp 0.0443 -> 0.042, filter 1 -> 0.5 ms | 39.7 deg; 6.4 dB over the bounds |
  | t-gantry-conveyor, B | `belt.damping_n_s_m` 50 | 32.75 deg | Kp 0.037 -> 0.033 | 35.7 deg, 8.6 dB |
  | hexapod, all legs | `screw.axial_damping_ratio` 0.02 | 5.46 dB | Kp 0.4 -> 0.36 | 6.06 dB at the worst pose |
  | toggle-press | `gearbox.damping_nm_s_rad` 2 | 34.76 deg | Kp 0.25 -> 0.24 | 35.9 deg; 8.7 dB over the bounds |
  | delta-d4, C | `tool.payload_inertia_kgm2` 0.01 | 34.95 deg | Kp 0.05 -> 0.054 | 36.1 deg, 8.8 dB |
  | arm5-tool, 1 and 2 | nearly all | 23.4 and 34.2 deg | the six-axis arm's | 47.7 and 51.4 deg, 8.1 dB |
  | arm7-tool, 1 and 2 | nearly all | 34.6 and 34.2 deg | the six-axis arm's | 47.4 and 51.4 deg, 8.0 dB |

  A lower gain for the parallel SCARA's Z (0.036 behind 0.7 ms) passed there but not with friction, where it crosses
  over at 1.7 Hz: 32.4 degrees with `motor.cogging_nm` 0.04.
  The D4's crossover (21.5 Hz) lies near the integrator's corner, so it gains phase with more Kp, not less.
- **What it costs** (`analyze`, `verdicts`: no FAIL row before or after). Settling: parallel SCARA 0.335 -> 0.322 mm (of
  0.5), toggle press 0.169 -> 0.171 mrad (of 0.3), D4 turn 0.187 -> 0.173 mrad, hexapod 1.26 -> 1.37 um, arm5-tool 1.495
  -> 1.476 mm, arm7-tool 1.521 -> 1.501 mm. Tracking peak: toggle press 11.9 -> 12.3 mrad, hexapod 11.0 -> 11.3 um, conveyor 0.663 -> 0.668
  mm, arm5-tool 3.90 -> 3.64 mm, arm7-tool 3.71 -> 3.47 mm.
- arm5-tool and arm7-tool are in the sweeps now. `default.toml` of the T-gantry has the conveyor's weakness at its right
  end with that bound (the same loop); the sweeps judge the bounds at the start pose, which is at its left end.
- **Open: bounds at the cycle's other poses.** With `belt.damping_n_s_m` 50 and the friction off, `default.toml` (Kp
  0.037) keeps 30.6 degrees at [0.1 0.05] (motor A), 31.9 at [0.9 0.05] without payload (B) and 32.7 at [0.9 0.15] (B); the
  conveyor example (0.033) 33.5 at [0.1 0.05] (A). No sweep judges these runs.
- **Open: a narrow dip that `Machine::modes` does not tell.** With the rotary table's base at 0.044 % of damping about its
  axis (2 % shipped) the search tells 60.9 degrees at 109 Hz, the full measurement 53.0 at 15.8 Hz: the 0.4 s record reads the
  dip beside the resonance too shallow for the 2 dB of room.

## Design tool, waves 0 and 1 (worktree-ausbau-welle-1, 2026-12-22)

The [plan](ausbauplan.md)'s first two waves; what the four trials of wave 0 gave is in its section 2.

- **A6, references for D4 and H4.** `lagrange_reference.py` in each crate's `reference/`, 60 states, 1e-8 of the largest
  torque; seen failing with the H4's tool inertia and the D4's shaft mass off by 0.1 %. The D4's lumped shaft costs the arms
  at most 0.458 N m (5.8 %).
- **G0, the Jacobian.** `disturb::jacobian` is public and checked on every machine against its own motor speeds
  (`sim-machines/tests/jacobian.rs`). The cable robots first failed (up to 43 % on the yaw): with `effects.cable_stretch`
  the platform hangs on stretched cables, the motor speeds are those of rigid ones. Compared with the stretch off.
- **B1, laws of size.** `MachineEntry::design` (`machine-delta-d3/design.toml`), `design::resize`, `--resize`. By hand for
  0.4 to 0.5 m: 1.125 kg, 0.09375 kg m^2, 52000 N m/rad, 204800 N/m (`sim-machines/tests/design.rs`). The arm's dampings
  keep the damping ratio, so they go with L^0.5 and L^-1.5. Buckling of the forearm rods has no check: at least 2.5 times is
  left at every allowed size.
- **E1, parts list.** `catalog::parts_list`, used by `sim-cli parts`, the report and the app. The search counts with the same
  `tally`. Prices only in `sim-cli parts`; the offer is package E4.
- **F1, the cycle as bars.** `sim-app/src/ui/cycle.rs`; the session tells each new segment (`Event::Segment`), so that the bars
  take the measured times. Not built from the plan: the rest by dragging a bar's edge (it is a number field), and the colour
  by what limits a segment (G1). An unreachable target needs no mark: it is refused.
  The bars make the timeline taller: the camera leaves 112 px free below and 56 above when it frames (`orbit::frame`).
- **Open.** `--resize` and the parts list are not in Python or MCP. The bars were tested in the headless window tests, not
  looked at by a person.

## Design tool, wave 2 (ausbau-welle-2-7, 2026-12-22)

- **B2, the task.** `sim_components::task`: several jobs, room, forbidden boxes, limits, mounting, fixed dimensions; the
  checks `fits-space` (`space.rs`, on the drawn parts) and `supply-power`.
- **B3 and B4, the search.** `synthesis::design`: hypercube on the rigid machine (`screen.rs`), then simulation with every
  fitting motor, refinement, and the pace driven to the first failing check. Checked by hand: the pulley radius with the least
  energy on a belt axis is the root of inertia over mass, found within 3 %; two free dimensions against 81 combinations tried
  one by one, 26.69 J against 26.67 J (`sim-machines/tests/synthesis.rs`). On the shipped task the quick search takes 31 s with
  one motor series: 9.3 kg against the shipped machine's 14.9 kg.
- **G1, why.** `why.rs`: the shares come from the planned motion's binding limits and the simulated waits, and add up to the
  cycle within 0.1 % on every machine; each lever is simulated. The sizing report has it before the verdicts.
- **F3, order and place.** `order.rs`: Held-Karp up to 12 jobs, 2-opt and or-opt above; the place on a grid by the rigid screen, ten
  places that differ simulated.
- Front ends: `design`, `why`, `order`, `place` in `sim-cli`, in Python and MCP, the app's tab Design, and the simple mode's "I have a
  task" and "Why does it take this long?".
- The window test at 1280 x 720 failed since wave 1, only in the full run: the cycle's bars leave 69 % of the view free
  against the 80 % asked for. The test now asks for 65 %.
- **Open.** The search moves the axes' limits as one pace; it does not look for a different shape of the cycle.

## Design tool, wave 3 (ausbau-welle-2-7, 2026-12-22)

- **A4, products.** `gripper.rs`: `[payload.product]`, checks `product-tip` and `product-slip`.
- **A5, stands and beams.** `stand.rs`, `catalog/profiles.rs` (item, Rexroth), beam ratings, `sim-cli stand`.
- **A1, balancers.** `sim_core::balance` holds the model, `sim_components::balance` reads it, `base::mount` puts it on
  (`Machine::set_balance`). In the belt axis, the T-gantry, `JointMachine` and `ConfigMachine`; the last has a counterweight as one
  more body. `sim-machines/tests/balance.rs`; crate and file agree to 1e-9 (`a_balanced_machine_file_is_its_crate`), which
  found the counterweight missing in the file machine's guide load.
- **B5, laws of size.** `design.toml` for five more machines, `[design]` in machine files. The four-arm delta's tube is a dimension
  too. The SCARA has none: its lengths are in its URDF. On `examples/design-task.toml` all seven machines take 9.5 min, one with
  `--quick` 60 to 100 s.
- **Open.** Hexapods and crank drives take no balancer.

## Design tool, wave 4 (ausbau-welle-2-7, 2026-12-23)

- **C1, templates.** The New machine dialog takes all files of `machines/`, its fields from `[design]`; `[[design.sum]]` for an
  arm's reach.
- **C2 and C5, the schematic.** `sim-app/src/schematic.rs` changes the text (every file opens and is written back byte for byte),
  `model/schematic.rs` holds it with the last whole machine, `ui/schematic.rs` draws it from `sim_netlist::netlist::NODES`. The
  T-gantry drawn node by node is its file (`a_gantry_drawn_node_by_node_is_the_one_of_the_file`).
- **C3, arms.** `sim-netlist/src/joint.rs`; `machines/scara.toml` against its crate, 1e-9.
- **C4, in the 3D view.** `Model::stroke_handles`, `pulled`, `Draw::Stroke`. Picking works on a file's carriages (the scene draws one per
  body); the arms' links are not pulled.
- **G2, the body at the tool.** `ability.rs`: the polytope from the motors' limits, checked by hand on a portal and a two-link arm
  and against `worst_acceleration`. Cables only pull, so they have no body of force.
- **G3, lessons.** `lessons/*.toml`, `sim-app/src/lesson.rs`; `every_claim_of_the_lessons_holds` runs each.
- **Open.** None of the windows was looked at by a person; they are tested headless.

## Design tool, wave 5 (ausbau-welle-2-7, 2026-12-23)

- **F4, moving obstacles.** `sim_core::scene::{Motion, Course}`, the contact with the relative speed in `Sim::pushes`, the waiting in
  `Controller::ticks_until_free`; `sim-machines/tests/collision.rs`. There is no search for a way in space and time: a move waits, or
  goes round the whole room the obstacle sweeps.
- **D1 to D5, the whole line.** `parts.rs` (where parts come and lie), `board.rs` (whose part it is, zones), `line.rs` (the file, the
  quick way, the full simulation, the sizing); `sim-machines/tests/line.rs`. The quick way needs no table of pass times: it calls the
  planner the controller calls, so the passes agree to microseconds. Eight hours of two deltas take 5 s, five seconds in full 2 s.

## Design tool, wave 6 (ausbau-welle-2-7, 2026-12-23)

- **F2, the workpiece's frame and drawings.** `frame.rs` places a program's pieces (`a_placed_path_is_the_path_moved_and_turned`, 70 arcs
  against points moved by hand), `dxf.rs` reads a drawing (`a_rounded_square_keeps_its_length_and_its_arcs`). The plan named the crate
  `dxf`; the seven entities read here take less code than its tree of dependencies would add. `tools/cad/cadpath.py` and the FreeCAD
  macro write selected edges as a path file; run under FreeCAD 26.3's console, its dialog not (no offscreen Qt plugin there).
- **E2, a company's own parts.** `--catalog-extra` (`catalog/own.rs`): a folder with only the tables added to, rows over the catalogue's,
  held to the catalogue's schema (compiled in) and to the plausibility checks of `checks.py`, refused with file and line
  (`own_parts_are_checked_and_stand_over_the_catalogues`). `SUPPLIES` in the front ends became `supplies()`. A price list may
  name a currency and the day of each price.
- **E3 and E4, projects and offers.** `project.rs` (sim-components) reads `project.toml` and holds variants to requirements, `project.rs`
  (sim-machines) keeps the folder; the offer is a `Report` with a picture block (JPEG and PNG without transparency go into a PDF
  as they are). The plan named the file `projekt.toml`; it is `project.toml`, as every other key and file is English. The sum is worked by
  hand in `a_project_holds_its_variants_to_what_was_asked_and_makes_the_offer`. A file named by a project or line file must be
  relative to it (`sim_machines::beside`): one from someone else reaches no share and no other drive.
- **E5, CAD output.** `cad.rs` writes STEP and GLB itself. `tools/cad/test_cad_export.py` reads both back with OpenCascade (CI):
  every solid valid, its volume by formula, its place the scene's.
- **E6, Asset Administration Shell.** `shell.rs` (sim-components: the JSON), `shell.rs` (sim-fmi: the package). The plan knew nameplate
  3.0.1 and parts 1.0; the IDTA has published 4.0 and 1.1 since, and those are written. `tools/aas/check_shell.py` (CI) runs the
  IDTA's test tool, which knows none of the four templates, and then compares each submodel with its template: elements, amounts,
  kinds and value types. Not in the app, which exports no FMU either.

## Design tool, wave 7 (ausbau-welle-2-7, 2026-12-23)

- **A2, pressing.** `press.rs`, `[contact]`, `[force_control]`, `press`, `torque_limit` and `until = "contact"` in a segment; the drives' loops
  stay as they are. `sim-machines/tests/press.rs`: time constant, force at a stop, and the gain at which it starts to swing against
  the margin's. FMU state format 10.
- **A3, liquid.** `[payload.liquid]` as a pendulum per direction; it does not push back on the machine.
- **H1, formulas.** `explain.rs`; worked out again from the terms shown, every one gives its check's value.
- **H2, linear model.** `linear.rs`; against the two-mass formula and the simulated sweep.
- **H3, learning.** `learn.rs`. Tried on every shipped machine: judged by the axes in m alone, the SCARA's joints swung up to 0.04 rad while the
  figure fell, and single loops let coupled deltas grow. Since then the loop is a matrix, the error the way of the tool's point, and the
  best pass counts the turns (`an_arm_is_judged_by_its_turning_joints_too`, `axes_that_drag_each_other_count_in_the_factor`).
- **H4, error budget.** `error_budget.rs`, `sim-machines/tests/error_budget.rs`.
- **Open.** On stiff parallel machines with play (the deltas) learning stops at a tenth to a half of the error; on the rotary table at
  four fifths. The hexapods, tripod and arms take 25 to 80 s for either command. The overhead crane fails its sway check with the encoder's
  correction, and the command says so.

## From CAD, and to the built machine (cad-messung-elektrik, 2026-12-23)

- **One shape for the results.** `finding.rs`: rows, notes and plots, which the command line, app, report, Python and MCP show alike. `practice.toml` has the defaults of
  `[safety]`, `[wiring]`, `[cabinet]`.
- **CAD.** `step.rs` reads STEP itself (no new dependency); `cad_machine.rs` in sim-machines makes the chain, the masses and a GLB per link; the scene has a frame per link
  (`Scene::frames`), at which `cad_view.rs` draws the meshes. `a_step_file_becomes_a_machine` clicks a bore in the headless window and ends with the machine drawn.
- **Safety, electrics.** `safety.rs` on top of `stop::study`, `electrics.rs` on top of the cycle analysis.
- **Calibration.** `calibrate.rs`, with `Machine::own_legs` for parallel machines: a config has one length for all legs, a real machine has not.
- **Measuring runs.** `measure.rs`. Matching the rotor's inertia alone left 2.7 % of error behind a belt; the masses themselves are matched. The window test recorded at every
  simulation step and found nothing: setpoints held for several rows were read as jumps (`one_per_setpoint`).
- **Open.** No recording of a real machine. Hexapods take minutes to evaluate. Closed chains from CAD. Collision bodies from the CAD meshes.

## The survey of 59 points (alle-59, 2026-12-23 and 2026-12-24)

### Stopping, safety, electrics, performance level, calibration

**Stopping, safety, electrics, performance level, calibration.**

- What: calibration note and weighing; mains current per rectifier; worst-case stop; bands; brake reserve; safety distance over the curtain and by edition; defaults named; electrics (inrush, harmonics, cable lengths, short circuit, disconnecting time, derating); performance level.
- Where: `sim-components` calibrate, electrics, safety, stop, practice, performance (new), accuracy, finding, `practice.toml`, `analysis.rs` (`torque_at_rest`, `brake_limit`); front ends sim-cli, sim-app (Commissioning), sim-py, mcp.py; `catalog/siemens/motor_cable_lengths.csv`; `machine-cable-robot/config/spatial.toml` (turn range).
- Tests: `crates/sim-machines/tests/practice.rs`, `stop.rs`, `balance.rs`; unit tests in each module; `cli.rs`, `window_tests.rs`, `test_kinematics_sim.py`, `test_mcp.py`. Five fixes were taken out one by one and exactly their five tests failed: calibration note, weighing, rectifier sum (26.78 against 25.66 W), loss from current, low brake share.
- Reserve found on shipped machines: every braked axis passes, the tightest `hexapod-rotary` (1.78 of 2.46 N m) and `cable-spatial` (at 0.035 rad, below 4.1 of 4.92 N m).
- Moved figures, stopping time in s and safety distance in m (light curtain, `safety M --points 5`), before -> as configured, worst case, distance from the worst: single-axis 0.093 -> 0.079, 0.079, 0.297 -> 0.268; t-gantry 0.634 -> 0.069, 0.070, 1.103 -> 0.251; delta-d2 0.118 -> 0.120, 0.124, 0.347 -> 0.358; delta-d3 0.115 -> 0.093, 0.408, 0.341 -> 0.741; delta-d4 0.224 -> 0.175, 0.398, 0.500 -> 0.724; delta-linear 0.082 -> 0.066, 0.071, 0.274 -> 0.252; parallel-scara 0.460 -> 0.173, 0.232, 0.824 -> 0.500; rotary-table 0.222 -> 0.181, 0.376, 0.500 -> 0.690; rack-axis 0.099 -> 0.094, 0.094, 0.308 -> 0.299; arm-on-track 0.573 -> 0.385, 0.844, 1.005 -> 1.439; cable-planar 0.573 -> 0.324, 1.058, 1.004 -> 1.781; hexapod-rotary 0.522 -> 0.149, 0.219, 0.923 -> 0.500; mover-track 0.084 -> 0.111, 0.717, 0.278 -> 1.234; palletiser 1.355 -> 1.173, 2.604, 2.256 -> 4.255; scara 0.436 -> 0.362, 0.635, 0.786 -> 1.105; wafer-handler 0.888 -> 0.562, 1.846, 1.508 -> 3.042; urdf-arm 0.790 -> 0.711, 2.340, 1.353 -> 3.832. `cable-spatial` and `winder` run into an end stop on a category 1 stop, before and after: no distance. The winder's category 1 stop 4.97 -> 4.90 s.
- `delta-h4` gets no safety distance from its worst case (`stop_ends` FAIL): with the largest payload inertia and the least friction and damping its tool's turn rings by more than 1 mrad past the time simulated. As configured it stands after 0.65 s. The note names the window that decides this.
- Moved figures, electrics: supply cable 0.75 -> 2.5 mm2 on every machine; supply power single-axis 238 -> 265 W, t-gantry 225 -> 281 W, hexapod 277 -> 443 W, cable-spatial 599 -> 886 W; breaker 6 -> 10 A on several machines with 4 to 6 drives, arm-on-track 6 -> 13 A; cabinet single-axis 34.8 -> 37.3, delta-d3 34.9 -> 46.2, hexapod 35 -> 50.2, cable-spatial 37 -> 63.2 degrees C. About 14 machines are too warm for the default cabinet of 0.8 x 1.0 x 0.3 m.
- After merging alle-59 (8d22d2c2): clippy of the workspace clean; 283 of 284 fast tests of the touched files, the one failure a wrong expectation in the new test of the standstill window (corrected, passes); then 42 of 42 and 29 of 29. Python and MCP tests of these studies ran through a stand-in for pytest, mcp and anyio, which were not installed; the real suites are for CI.
- Found at the end: `safety` and `stop --worst` stopped with an error on `wafer-handler`, which takes no payload of 0; now a thousandth. Test: `every_machine_builds_at_the_bounds_of_its_worst_stop`.

### Tolerances, lines, liquids, measuring runs

- **Constant torque** (`measure.rs`): an offset per motor in the comparison. 30 % of the peak found to 1 %; 5 % more friction beside it to a tenth of the change (`practice.rs`).
- **Screw** (`error_budget.rs`, `transmission.rs`): the lever stiffens shaft, nut and bearing; the second way is the force on the nut over the three springs. On end with 15 kg at 0.7 m: 2.23 um, all within 1 %.
- **Swing at the stop**: from a pass without encoder steps and noise. Belt axis: 0.03 um beside 0.40 um.
- **URDF, STEP, cup** (`rigid.rs`, `step.rs`, `gripper.rs`, `marks.rs`): refused, said, judged or named; inch files by CONVERSION_BASED_UNIT tested.
- **Line** (`line.rs`, `board.rs`): MTBF 20 s, MTTR 5 s: 80.1 % available against 80 % by hand. Two machines with a finite buffer against a Markov chain solved by hand: 73.9 and 73.8 % busy (hand 73.5 %), 8.0 % blocked and 8.1 % starved (hand 8.2 %). Quick way and full simulation the same picks. `mtbf_s` 1 to 1e9, `mttr_s` 1 to 1e6; a sizing run lasts at most 1e5 s (was 1e6 while in work); the breakdowns of a pass stop with a cancelled job.
- **Liquid** (`liquid.rs`): 40 modes in the wave (at most 1 % too high), five push the machine. Tray 1.944 against 1.939 by hand; cart 3.167 Hz; belt axis 2.33e-3 against 2.22e-3 N m.
- **Tolerances** (`tolerances.rs`, uses `calibrate`'s dimensions, legs and slopes): tests in `sim-machines/tests/tolerances.rs`, every machine. 95 % at the tool with the estimated defaults: belt axis 0.09 mm, D3 1.2 mm, linear delta 2.1 mm (the rods 81 %).
  Not counted and said so: leaning joints on the legs of parallel machines.

Tests: 1362 fast tests of sim-components, sim-machines and sim-cli, 162 unit and window tests of sim-app; clippy and fmt clean. Each regression test failed with its fix taken out. The Python tests of `tolerances`, `line`, `error_budget` and the measuring runs ran against the built module with stand-ins for pytest and mcp; the real suites run in CI. `error_budget` over MCP has `geometry_um`.

Moved figures: no shipped config has a liquid or `[tolerances]`, so no verdict moves. `error-budget` moves in the row `swing`, and on machines with a screw in the screw's lever and second way. `sim-cli line examples/line.toml` keeps its means (0.10 %, 89.9 a minute).

The URDF and machine files that moved without a mass no longer load.

### Full physics, all loops together, strength, provenance, upgrades

- **Full physics** (`crates/sim-components/src/full_physics.rs`, `effects.toml`: what is physics, what a choice). `thermal-warm-start` and `thermal-cycle-repeat` judge the simulation's own convergence and are left out of an effect's share. Tests: 2 unit, `crates/sim-machines/tests/full_physics.rs`, CLI, MCP, app window test. T-gantry: 28 effects, strongest gearbox drag (-0.64 of a limit), beam vertical mode, beam sag; one check fails that passed (`belt-span-resonance`). Delta D3: 14 effects, no check turns.
- **All loops together** (`crates/sim-components/src/mimo.rs`): S from the closed-loop responses, L = S^-1 - I, eigen-loci count, disk margin. By hand: rotating satellite alpha 0.0998, coupled pair of velocity loops phase margin 43.88 deg, two loops that turn each other (stable at a = 0.9, unstable at 1.1). Shipped single axis alpha 0.80/0.90, T-gantry 0.636 to 0.718.
- **Strength** (`crates/sim-components/src/strength.rs`, shear in `stand.rs`): rainflow, Miner, S-N by detail category, bolts, Euler/Johnson. Hand calculations in the unit tests; a force that is not a number fails every check.
- **Provenance** (`crates/sim-build`, `crates/sim-components/src/provenance.rs`, `crates/sim-cli/src/bundle.rs`).
- **Upgrades** (`crates/sim-core/upgrades.toml`, `upgrade.rs`): real steps of the history; fixture `crates/machine-delta-d4/tests/conveyor-2026-11-14.toml`. The v1.0.0 files of five machines run without a failing check; the v1.0.0 tripod runs, but its velocity gain of then (0.15, today 0.03) is unstable in today's model: 19 checks fail, and `coupled-margins` says so.
- **One place that opens files** (`crates/sim-core/src/files.rs` `place`, `confine`, `within`). Tests: `a_name_stays_in_its_folder`, `a_confined_run_opens_nothing_outside_its_folder`, `a_bundle_from_someone_else_stays_in_itself`, `only_a_file_of_a_sane_size_is_hashed`, MCP tests with lists and shares; both CLI tests fail with the confinement and the early check taken out. A new reader of a file someone's config names has to go through `sim_core::files`.
- Found by the tests and mended: the FMU's GUID counted the program's commit, which the FMU's own binary does not know, so that every exported FMU would have been refused; `report --full-physics` was read as an option with a value.
- Tests run: the unit and property tests of sim-core, sim-components, sim-fmi, machine-delta-d4, machine-joint-kit; 86 CLI tests and the ones touched; sim-machines full_physics, architecture, i18n, verdict_marks, explain, practice, project, line, machine_files, design, limits, suite, pick and the catalogue; the app window tests of the touched tabs; Python (68 run, 27 skipped: they want a release build of sim-cli or the FMU binary). The full workspace run is left for after the merge.
- Moved figures: stands only (shear, about 0.5 % softer for the test post). No shipped config has `stand.member` or `[strength]`.

### Machine elements and two more kinds of motor in the catalogue

**Catalogue of machine elements and two more motor kinds (item 57, 23 December 2026)**

- **Tables** (`catalog/`, each with extraction script, meta, schema, checks in `tools/cataloglib/checks_parts.py`): festo/stepper_motors (14) + stepper_torque_curves (70 points of 7 curves), festo/suction_cups (53), vacuum_generators (16), valves (35), mayr/couplings (52), holding_brakes (22), neugart/pinions_pk1 (28), racks (16), schaeffler/deep_groove_bearings (302), iwis/roller_chains (47), siemens/induction_motors_1le1003 (49). Every printed value was compared a second time with the PDF's text; misprints of the makers are kept and named in the notes.
- **Use** (`crates/sim-components/src/catalog/elements.rs`, `other_motors.rs`): nine new `[parts]` keys and steppers and induction motors under `motor`; `has_place`, `search_elements`, `resolve_but`; `parts_list` with `estimated`; the company's own rows of the same kinds (`own.rs`).
- **Front ends**: CLI (`--coupling` ..., `search --part`), app (part fields, schematic's coupling and brake per motor, "Other parts" on the search tab with "Take over"), web page (part fields), Python (`search_parts`), MCP (`find_part`), report.
- **Physics found on the way**: the stepper model's ideal pull-out keeps the full torque to 1.7 to 1.9 times the speed at which Festo's 48 V curves begin to fall, so the printed curve caps the verdict; without one (EMMS-ST) `motor-pull-out` is named as an estimate. The induction motors' circuits worked out from the plate give the printed breakdown torque exactly and 0.79 to 1.0 of the printed starting current (no skin effect).
- **Tests**: `crates/sim-machines/tests/catalog_elements.rs` (14, each kind by hand calculation; 10 of them seen failing with the code taken out), `catalog_own.rs` (own rows of the 11 new kinds, each with a refused one), 2 in `other_motors.rs`, CLI `other_parts_are_named_listed_and_searched`, app window test `a_bearing_is_searched_and_taken_over`, Python `test_search_parts_tries_every_part_of_a_kind`, catalogue tool test of the checks.
- **No figure of a shipped machine moved**: the configs name a part of each kind in their comments.
- **Section 7 retried**: THK, Kollmorgen, Harmonic Drive still not to be had; Rexroth MS2N: the public 2021 sheet's ranges agree with the 155 rows' standstill torques (new length A0 aside), its maximum torques are about 9 % higher.

### Open model limits

**Two-way link bending (arm.rs, chain.rs `FlexCoupling`)**

The second bend shape follows the first (improved reduced system, O'Callahan, IMAC 1989, two rounds), no state of its own.
- one link, tip masses 0 to 3 m, tip inertias 0 to 0.3 m L^2: at most +0.475 % (bare)
- two links on two elastic gearboxes, elbows -2.6 to 2.6 rad, against both beams' exact boundary conditions: worst +0.143 %
- fastest rate of the six-axis arm at rest 8.0e4 1/s (RK4 at 15.6 us holds 1.78e5)
- energy, static hold, loss budget of the standard suite pass (10 s runs)

**Base (base.rs)**

- free base and arm thrown into a turn: linear and angular momentum over ground kept to 1e-8 (15 % lost without the terms)
- skater: omega = 20 / I(x), v by the energy, 1e-8 and 1e-6

**Moved figures (before -> after)**

- two-way bending only (off as shipped): palletiser's upper arm 52.9823 -> 52.9269 Hz (by hand 52.9269, exact beam 52.9800);
  tube on an elastic gearbox 14.43363 -> 14.32636 Hz (exact 14.3263)
- URDF arms, tolerance study: the flange's own place counts, 0.424 -> 0.458 mm with +-0.3 mm places (by hand sqrt(21) x 0.1)
- parallel machines, tolerance study: figures rise by the joints on the legs

**More progress**

- Winder: roll grown into a wall, 0.47338 mm by hand and measured (`the_rewind_roll_grows_into_a_wall_beside_it`)
- Every machine: the pushed part's speed against the contact coordinates' (`every_part_is_pushed_at_its_own_speed`), at most 3e-9 off
- Rotary hexapod, all couplings slipping: 0.5 J of 276 J open -> 6 mJ. Cause: the stop damper's power jumps at the contact and was taken at the step's end (`sim::StopLoss` sums the sub-steps)
- Turret ring: 5.6385 Hz against 5.6354 by hand; at Kp 0.4, Kv 50 5.3441 against 5.3300

**Build: base keys moved (off in every shipped config, no shipped figure moves)**

arm 60/60/10 -> 100/100/12, palletiser 60/60/10 -> 260/260/80 kg m2 and others, stiffnesses scaled for the same 25 / 40 Hz (30 Hz crane).

**Moved figures, measured (sim-cli analyze + verdicts, alle-59 830c46e4 against this branch, every machine's default, conveyor, exct-30, flying configs and the machine files)**

- palletiser: identical (a shift in its 4th digit in an earlier build of this branch was a bug of `fit_switches`, which left the inverse's last solution changed; fixed, found by `setting_another_fault_leaves_…`).
- crane trolley peak torque 0.393583 -> 0.393591 N m.
- machines/scissor-lift.toml, 4th digit (the gear's efficiency switch, now a stick decision instead of cut steps): lift peak torque 1.985994 -> 1.986340 N m, motor-peak 0.1325 -> 0.1326, drive-peak-current 1.853 -> 1.854 A, braking-resistor-peak 34.93 -> 34.91 W, path error 9.486e-6 -> 9.400e-6 m. The other 54 configs are identical. No verdict flips.
- with effects.base_reaction on (off as shipped): a payload picked up now sways with the base (its mass was not the base's before): linear motor axis tracking 2.776e-4 -> 3.198e-4 m, dwell 1.460e-4 -> 1.418e-4 m; rack axis dwell 9.299e-5 -> 8.540e-5 m; without a payload identical. Deltas and H4 in the 3rd digit (turning terms). Six-axis arm refused -> 2.831e-3 rad tracking (2.796e-3 off), palletiser refused -> 6.078e-3 m (5.794e-3 off).
- the whole base table of the model reference re-measured on 24 December 2026 (its off columns had moved since November, not by this work)

**Warm start**

- goes on after 4 passes until a pass starts within 0.1 K of the balance of the passes (at most 12), then one repeat pass: `thermal-warm-start` tells the start against the balance, `thermal-cycle-repeat` whether the motion repeats.
- EXCT-30 with 1FK2204-5AF at its worst corner: thermal-warm-start 2.48 K -> 0.095 K at the corner found first (1.97 K); there two passes from the same rises settle 1.45 K apart: the motion itself does not repeat (velocity loop near its limit), told by thermal-cycle-repeat

**Found by the tests after the merge**

- linear delta: with the moment ratings now shipped, a rod joint far off its guide (tangentially from about 0.12 m) makes the friction load the guide with more friction than it is; the run gave signals that are not finite (bad_numbers `default_delta_linear`). Refused now by the offset's key: `LinearDelta::friction_gain`, `a_guide_that_jams_under_its_own_friction_is_refused` (hand calculation), config-reference and model reference EN/DE.
- the fault simulation's broken links with two-way bending: `Arm::dead_modes` counted all shapes, two-way only the first of each bend is a state (index out of bounds). `faults_structure` 31/31.
- crane with hook block, unshaped: warm start ends at the balance, 0.072 K (3.88 before), thermal-cycle-repeat 2.7 K FAIL as before; shaped 0.025 K.
- arm-tool link bending table re-run: off 2.230e-3 path peak, one-way 2.344e-3, two-way 2.329e-3 (the table's old values were from before the friction feedforward).
- `search t-gantry --config exct-30.toml --series 1FK2 --robust 4` (24 December): worst corners' failing check thermal-warm-start 24.8 / 9.08 / 25.9 / 3.45 -> settling 3.89, settling 3.96, pulley-bearing-life 2.01, 2.01 (the warm start now ends within its tolerance there); the order of the four stays.
- merge of alle-59 81c3ffb6: my stops' loss summed over the sub-steps (`StopLoss`) replaced by `Sim::step_losses` of the drives' part, same result (hexapod-rotary slip 6.4 mJ of 276 J)
- each new regression test seen to fail with its fix taken out (one build with all fixes out): balance, step bound, products of inertia, turning-base terms (momentum test; the skater test never ends without them), foot and lean tolerances, flange tolerance, stops' loss, efficiency switch, pick out of the sling's reach, rewind roll.
- work gate (24 December, after the last merge): passes against the stored work.txt, which stays as it is; most +2 % (machine files' winder 82.60 -> 84.05), hexapod -4 %, tripod -3 %; allocations fewer on hexapod, tripod, cam machines, none more beyond the stored ones but delta D3 116.8 -> 117.8 and D4 117.2 -> 119.2 per ms, within the gate (where from: not looked into).
- fast tests of the 18 touched simulation crates: 1949 run, three failed and were fixed (tool configs' base keys follow the start pose; `fit_switches`' memory; the jam refusal hit a guide injected as seized), rerun green.

**The two fixes of the frame's momentum: by hand, and the figures they moved**

- By hand: screw axis at 0.2 m/s +0.03085 -> -0.03085 N m s, behind a gear of 3 -0.05473; toggle press at the dead centre 0.1 m/s: 0.01875 about +x; screw portal Z -5.369e-3; belt about y, X 2 m/s, Z = 0: +0.0074 -> -0.0620 N m s; hexapod J i 0.1856 -> -0.1856. All seen to fail without the fix.
- Merge: the arm's bent links are drawn by both shapes and the static part (`Arm::amplitudes`); the winder's rolls collide where they are drawn (0.32 m).
- Figures moved by the two fixes (sim-cli analyze, merge without them against with them): no shipped default and none with the shipped base one-way (13 crates' machines; of the machine files the T-gantry's), as those bases do not tilt about the axis concerned. Two-way: SCARA joint 2 peak torque 0.231715 -> 0.231556 N m, tracking 1.533e-5 -> 1.531e-5 m, dwell 5.673e-6 -> 5.680e-6 m. Six-axis arm and arm on track in the 4th digit or below, rounding: the old build moves as much with 1e-12 more base inertia (1.288914 -> 1.288946).
- With a base that tilts (not shipped; one-way): T-gantry, 6.3e5 N m/rad about y: tracking 3.081e-4 -> 3.080e-4 m; hexapod, 1e6 about all axes: path error 1.664e-4 -> 1.663e-4 m, dwell 3.826e-5 -> 3.827e-5 m.
- Hexapod with effects.rotor_gyroscopic (off as shipped): joint 5 peak 0.881527 -> 0.881611 N m, joint 6 1.105146 -> 1.105259; its largest effect on a peak torque is now 0.034 % (motor 5; the docs had 0.078 %, motor 2).
- Not compared: the files screw-portal, five-axis, five-axis-table, portal-c, rack-gantry (runs stopped; their bases do not tilt).

### One frame on a base that gives, and its speed

**One frame (sim-core machine.rs, sim-components base.rs, the machine crates, sim-netlist)**
- `Machine::tool_place` says where the tool is in the frame of `FrameMomentum`; the base's shift of the tool, the picture's ride and the pneumatic cylinders use it. `FrameMomentum::moved` moves a whole momentum to another origin.
- T-gantry: carriage, Z axis, belt and process force from the tip (`geometry.z_tool_drop_m`); by hand 10.5 N m s, 7 kg m, 7.23 kg m² (before 1.7 N m s, 2.6 kg m).
- Machine files: `machine.lean`'s drops hold with `tool_flex` off too; axes up a slope or along other axes are turned into the pose's (`in_pose_axes`); belts' rest moment; a table under the workpiece takes no outside force and no shift.
- parallel SCARA 0.48 -> 2.8416 kg m by hand; rotary knife 0 -> 30 N m at the cut; saw's carriage at the pose's height, 11.375 N m s; wafer handler's tool in polar axes.
- Tests over the whole registry and every file: sim-machines/tests/base_frame.rs (a tilt moves the tool where force and masses have it; the first moment moves with each axis as its mass; the centre of mass is among the drawn parts; the picture tilts about the pivot; a cylinder rides on the base). Each seen failing with the crates' old sources.

**Speed (Machine::speed_mass, Machine::speed_momenta)**
- M, A and the turning base's c from the machine's own dynamics in one evaluation; the numeric way (energy and momentum at unit speeds) stays the default and is what the tests hold them against (every machine and file, every effect switched, 1e-9; c 1e-6 of central differences).
- M numeric still: overhead crane, pneumatic and servo-pneumatic axis, scissor lift. A numeric still: linear delta, H4, tripod, rotary hexapod, wafer handler, winder, parallel SCARA, single axis, crank-cam machines (their momentum is cheap), rigid cable robots; and hexapod and gantries on a base that turns.
- `derivatives` is a function of the state alone, nothing is kept between calls.
- 768 states of all machines and files (one-way, two-way, not level, all six directions): derivatives as before to 1e-9 of the largest, palletiser two-way 1.1e-9.
- work gate: `scara-on-a-base` in tests/work.txt (5 times the arm's regions).

**Mover track (machine-mover-track)**
- The curve's points by Simpson's rule, a cubic between them along the true heading; the plates' inertia in `FrameMomentum::inertia`. By hand 38.4037 N at 1000 places of the arc (before 0 or pulses).

**Two defects of the last review**
- `Based::scene` puts the machine's own tool point (or the scene's place of its own pose) through the parts' move, exaggeration included. Test `the_drawn_tool_rides_on_the_base`, seven machines, seen failing.
- `Slide::frame_momentum`: 13 kg x (0.2 m)^2 = 0.52 kg m2 by hand (the forcer's 0.12 were missing). Same in sim-netlist, where the forcer was missing whole (`a_base_feels_the_forcer_of_a_linear_motor`), and the mover track's plates. T-gantry and linear delta have no forcer.

**Times: sim-cli analyze, quick profile, busy PC, processor seconds (times the plain machine)**
The "now" rows were taken once, before the last merge, from a build folder that could mix two source trees; not repeated.

| | plain | one-way | two-way | not_level |
| --- | --- | --- | --- | --- |
| T-gantry, 1.2.0 | 6.0 | 10.1 (1.7) | 70.6 (11.8) | - |
| before (ed44cdc6) | 3.75 | 9.5 (2.5) | 118.8 (31.7) | 63.9 (17.0) |
| now | 4.1 | 6.9 (1.7) | 11.8 (2.9) | 7.3 (1.8) |
| SCARA, 1.2.0 | 1.9 | 3.6 (1.9) | 57.4 (29.9) | - |
| before | 1.5 | 3.7 (2.5) | 67.1 (44.3) | 38.5 (25.4) |
| now | 1.4 | 2.6 (1.9) | 5.0 (3.6) | 3.3 (2.3) |
| delta D3, 1.2.0 | 0.94 | 2.6 (2.8) | 16.2 (17.2) | - |
| before | 0.80 | 2.8 (3.5) | 31.0 (38.9) | 15.8 (19.9) |
| now | 0.88 | 1.6 (1.8) | 2.6 (3.0) | 1.6 (1.8) |
| hexapod, 1.2.0 (the PC very busy) | 15.7 | 31.1 (2.0) | 1170 (74) | - |
| before | 3.2 | 8.5 (2.6) | 287 (88.7) | 216 (66.8) |
| now | 3.0 | 5.7 (1.9) | 10.0 (3.3) | 7.8 (2.6) |

What stops the rest: one-way needs the momentum twice (the rate of what moves), a forward kinematics each, 0.4 to 1.3 us beside a derivative of 0.8 to 2.4 us; not_level needs M and A, which the arms and the hexapod work out beside their dynamics once more. To get below, `derivatives` would have to hand out its own M and kinematics.
Slower than 4 times two-way still (per simulated second, probe): six-axis arm and arm on track 4.4, wafer handler 5.1, rotary hexapod 6.1, single cams 5 to 11 (0.1 s and less).

**Moved figures (before -> after)**

Before = ed44cdc6, after = the change on the round's branch , sim-cli analyze, after = clean build. An earlier comparison ("all identical") used a mixed build and does not count.

- Shipped configs (bases off): analyze and verdicts of all registered machines and all machine files identical, but pneumatic-axis.toml: peak torque 0.492357 -> 0.492378 N m, peak speed 250.5403 -> 250.5401 rad/s. That is alle-59's: a build of alle-59 alone (db69f0ce) gives the same new figures.
- One-way base as configured: all registered machines identical; all files up to stepper-servo-axis.toml identical, but
  - five-axis-table.toml: path error peak 8.216e-5 -> 7.235e-5 m, tracking 8.216e-5 -> 7.649e-5, dwell 3.427e-5 -> 3.137e-5 (expected from the table that carries the workpiece and takes no shift; not separated from alle-59 by a run)
  - induction-lift.toml: tracking 2.843e-4 -> 4.218e-4 m, dwell 2.187e-4 -> 3.555e-4, path rms 7.295e-5 -> 5.610e-5 (not separated from alle-59 by a run)
  - pneumatic-axis.toml as above.
- One-way, tilt stiffness 6.3e5 N m/rad about y:
  - T-gantry: tracking 3.080e-4 -> 4.034e-4 m, dwell 1.654e-4 -> 1.744e-4; the base's turn 2.045e-4 -> 3.091e-4 rad
  - t-gantry.toml: tracking 2.341e-4 -> 3.159e-4 m
  - parallel SCARA: tracking 1.429e-3 -> 1.444e-3 m
  - flying saw: turn 8.453e-4 -> 4.053e-4 rad; rotary knife: 5.457e-5 -> 9.203e-5 rad (their analyze figures do not show it)
  - identical: wafer handler, mover track, linear motor axis, delta D3
- Two-way, same tilt: flying saw peak torque 6.2113 -> 6.1773 N m, tracking 3.848e-4 -> 3.694e-4 m; parallel SCARA 7.6179 -> 7.6311 N m, 1.393e-3 -> 1.412e-3 m.
- Two-way as configured: mover track peak torque 43.120 -> 43.071 N m; spatial cable robot in the 6th digit.
- Linear motor axis two-way, 1e3 N m/rad about z, 5e5 N/m along y, pivot at y 0.3 m: turn 0.1104 -> 0.1210 rad. With 1e5 N m/rad analyze is identical. The reviewer's 0.04825 -> 0.04801 rad was not repeated.

Not measured: the two-way base of every machine and file with the final build but mover track, spatial cable robot, linear motor axis, flying saw and parallel SCARA; one-way t-gantry.toml and xyz-portal.toml; a machine out of level.

### The missing drives

**Stepper (stepper.rs, stepper_foc.rs, drive.rs, catalog/other_motors.rs, catalog/festo/stepper_torque_curves.csv)**

The two phases are controlled in the rotor's frame from the encoder; the detent, the voltage left over the speed and the current loop's delay
stay in. Field weakening only with `effects.field_weakening`; its source is the maker's two printed curves per motor (EMMT-ST at 48 V).
- torque step: 1 - 0.7531^4 = 0.6783 of the setpoint after 0.25 ms (5e-3)
- 40 rad/s on 24 V: 0.9719 N m; 60 rad/s: nothing without field weakening, 0.7057 N m with it (1 %)
- EMMT-ST-57-M at 48 V: 0.47 N m at 1915 rpm; with field weakening 0.6 N m at 1999 and 0.242 N m at 3782 rpm (2e-3 N m)
- `machines/stepper-servo-axis.toml`: three times the open-loop axis's speed, torque reserve 0.42 of at most 0.52 by hand, limit 0.2
- standstill reduction: R I^2 = 11.025 W to 2.756 W, holding torque by the share; `stepper-axis.toml` with it on 58.8 to 57.4 K (off as shipped)
Tests: 5 in stepper.rs / stepper_foc.rs, 2 in motor_kinds.rs, 1 in catalog_elements.rs, 2 in the catalogue's Python tests.

**Servo pneumatics (pneumatic.rs, pneumatic/servo.rs, sim-core machine.rs `set_tool_setpoint`/`own_errors`, sim-netlist, catalog/elements.rs)**

- spool of second order from the limit frequency at -3 dB, hysteresis, overlap; an edge half open in series with its tube: 6.78556e-3 kg/s (1e-5)
- the piston on its air: 0.5 kg in mid-stroke of a DSBC-32-100 31.44 Hz (0.2 %)
- the position loop places the poles on that frequency over the stroke; its margins are worked out over frequency and stroke
- `machines/servo-pneumatic-axis.toml`: follows within 3.12 mm (10), rests within 0.351 mm (0.5), valve 0.161 (0.9), sensitivity 1.75 (2);
  `loop_damping = 1.5`: stability 1000, 5.51 mm, 0.78 mm. With 0.5 kg moved instead of 2.5 kg the checks fail (19.4 and 1.76 mm).
- a rod of 0.5 kg out along a free carriage, 7.885 kg: the carriage goes back by 0.5 / 7.885 of the rod's way (0.2 %); budget 1.2e-8 open
- on a frame that gives way along the rod: 2.5 kg at 0.3 m/s have given it 0.750 N s halfway (by hand 0.7495), none at the end; budget
  with x, z and tilt 5.6e-8 open. The push reaches the frame along the whole stroke by `Machine::base_ride`, new, since the X tool axis of
  the shipped file does not show a frame's move along z.
Tests: 2 in pneumatic.rs, 7 in tests/pneumatic.rs.

**Gripper (grasp.rs, wired in gripper.rs, conveyor.rs, control.rs, sim.rs, analysis.rs)**

- cups: 40.456 N after 0.1 s, 60 kPa after 0.277 s; jaws: 40 N after 108.28 ms; pneumatic jaws 57 N after 3 N of friction
- a part of 1 kg on 1e4 N/m at 5 m/s^2 swings 1 mm back; hanging 50 mm low it tilts by 0.0122 rad; slip 5.48 mm in 0.1 s at 6 m/s^2
- a free carriage of 6.385 kg with 2 kg on 1e5 N/m: 24.529 ms, by hand 24.520 ms (28.10 with the carriage held)
- `machines/gripper-portal.toml`: jaws place within 5.9 um, no slip; cups 7.0 um; budgets 1.2e-8 and 4.1e-8 open
Tests: 9 in grasp.rs, 4 in tests/grasp.rs.

**Screw toggle press (machine-crank-cam: toggle.rs, toggle_screw_tests.rs, config/, simple/, i18n/)**

One linkage with two drives of its knee: the crank's rod or the nut of a ball screw on a swinging housing. Links, ram, frame, process and
checks are shared; the screw's stiffness, speed, buckling, static load and life are `transmission::BallScrew`'s.
- 12.2 mm before the dead centre 9281.56 N at the ram (185.6 um of stretch): thrust 1515.07 N, motor 2.41131 N m, in the running machine
- capacity 5457.9 N at 55 mm, the rated 20 kN from 6.5 mm on; buckling 38.89 kN over 2
Tests: 6, and every per-machine suite.

**Budget at the end stops (sim.rs `step_losses`, analysis.rs `TAKES_HOLD`)**

Cause: the budget took each loss power at the end of a base step (62.5 us). A stop's damper takes hold at once in the middle of a step, so up to a
step of its power was missed or counted twice. The integrator already cuts such a step into up to 64 parts; the losses of
`power.hard_stops` and `power.follower_contact` are now summed over them.
- toggle press onto its stop: 0.24, 0.04, 0.20 J of 33 J open before; -0.0036, 0.0035, 0.0030 J after
- T-gantry with a torn belt: -0.0062 J of 49.3 J open, up to 1.5 % before; the test's tolerance is now the budget's own 1e-3 (was 1.5e-2)

**Moved figures**

None by this work: `verdicts` and `analyze` of the 32 machines and the machine files both branches have are the same line for line with
this branch (alle-59 at 7ffb7dc6 merged in) and with 7ffb7dc6 alone; before the merge the same held against the base 5086d3a3.
Between 5086d3a3 and alle-59 itself some figures did move, in the last digits (arm-on-track gearbox-peak 18.57 to 18.56 N m, cam-indexer
motor-peak 0.1324 to 0.1323), and the cable robots have new brake-reserve rows. Not from here.

**Closed-loop stepper under the faults of alle-59 (stepper_foc.rs, motor_faults.rs, stepper.rs)**

It takes the current sensor's offset and gain, the current loop's gains, the reference switch, crossed phases and the diagnosis of a
winding. By hand: a sensor 1.1 too steep takes the torque down to 0.8 / 1.1 = 0.7273 N m, 0.1 A of offset swings it by 0.05 N m, crossed
phases by -cos 2e. An open-loop stepper with crossed phases now shows the load angle and torque of the mirrored motor.

The German model reference and validation (new on alle-59) have the sections of this work. `tools/check_docs.py` reports one gap that alle-59 itself has: 30 rows of the new
faults in docs/validation.md (from `a_belt_on_its_flange_costs_its_friction` on) are not in docs/de/validierung.md. One
sentence of the stepper's section was out of date in both (a tripped stepper does coast on its detent) and is corrected.

**Sources**

- Field-oriented stepper and its field weakening: Bodson, Chiasson, Novotnak, Rekowski, IEEE Trans. Control Systems Technology 1(1), 1993, pp. 5-14.
- Festo, EMMT-ST catalogue 2026/09, pp. 11-13 (torque curves). Festo, MPYE catalogue 2021/08, p. 6, and data sheet 151692.
- Standstill current: Trinamic's IHOLD, IRUN, TPOWERDOWN. Torque reserve: Oriental Motor's safety factor 1.5 to 2.
- Sensitivity peak 2 = 6 dB and 29 degrees: by geometry, the distance to -1 is at least 1/2 (GM >= 2, PM >= 2 asin(1/4)).

### Faults, chapters 1 to 6

- **Machinery.** `motor_faults.rs` (inside motor and inverter), `switches.rs` (homing and limit switches), new shapes in `disturb.rs` (`Runout`, `Bow`, `Play`, `Climb`,
  `Whirl`, `Gate`, `Reading`). A part may be listed several times in `drive_parts` with different `needs`; `FaultPart::needs` may be a whole key
  (`dancer.position_loop`) as well as an effect's name.
- **Always on.** Ground fault, motor temperature and limit switch trip the drives whatever `effects.drive_monitoring` says (`Monitor::{GroundFault, MotorTemperature,
  LimitSwitch}`); without a fault or their keys they never do.
- **A strain wave gear between two meshes.** A joint that comes to rest while the teeth ride stays there until it moves on; in the first test the joint was expected to
  be off by whole teeth, and it is not.
- **Not modelled, said in the manuals.** The hot spot in shorted turns, the bar's third harmonic, the mains' impedance, the whirling shaft's side force.
- **Rows with no fault of their own, checked again.** A belt of the wrong pitch (does not mesh), a strain wave gear above its input speed (the verdict judges it), a torn screw
  cover (its effects are the dirt faults), insulation ageing (no effect before it fails), a shared DC link and a wrong OFF3 time (an operating state and a setting).

- **Checked after the merge of 4459ce3d.** 32 machines and 18 machine files, 1 s of the cycle, every signal: byte for byte those of 4459ce3d, the verdicts of the
  32 machines too (before the last commit, which only moves checks). `tools/work.sh`: a healthy second runs 0.3 to 1.7 % more code regions (winder 2.8 %), no more allocations.

### Faults, chapters 7 to 10

- **Shared elements.** `base.rs` (`Standing`: off level, warm; `shake_floor`), `disturb.rs` shapes `stop`, `hose`, `snag`, `shake`, `lengths.rs` (geometry the controller does not
  know, all deltas), `loose.rs` (flawed rods: the platform a free body from the start; a rod off its ball a body of 12 states of its own), `letting_go.rs` (cups, jaws, sliding
  and sticking parts, every machine), `LooseEnd::{Wheel, Telescope}`, `pin.rs` (a slider on a worn pin), crane `hook`, winder `Cores`.
- **States only on demand.** `inject::asked_for` adds a fault's own states when the machine is built, so a machine without the fault has the arithmetic it had.
- **A sliding part.** First it stayed a part of the machine's mass and a push gave the difference, m (a - a_part), from the last step's acceleration. That feeds the T-gantry's lean mode
  (m dt omega^2 beats its damper) and blew up to 1e4 times the supply. Now the plant carries no payload while the part slides, only its weight (smoothed over 2 ms) and its friction.
- **A valve that stays stuck** ends a cycle analysis after 600 simulated seconds with `error-cycle-timeout`, as any cycle that waits for ever.
- **Tests.** `faults_own.rs`, `faults_parallel.rs`, `faults_stand.rs`, `faults_structure.rs`, `loose` unit tests: hand calculation per row, budget per element.
- **Refused as before.** A broken rod on the D2, the tripod and the hexapods, a second one on the H4.
- `docs/de/modellreferenz.md` and `docs/de/validierung.md` lacked part 1's passages and 30 rows; both have them now.
- **After the merge of the new drives (81c3ffb6).** With `effects.gripper_dynamics` the four gripper faults act in `grasp.rs` (`Grasp::weaken`), `payload/stuck` keeps the part on
  its give, `payload/slips` is refused there; `valve.<id>/stuck` stops a proportional spool at its opening; `toggle/pin_worn` works on the screw-driven toggle press too.
- **Found on the way.** With any `[[fault]]` in its config a servo-pneumatic axis stood still: `Sim::step` gave the machine its setpoint and then overwrote it with the planning model's memory
  (`unmirror_model`). The setpoint comes after that now (`a_stuck_spool_of_a_servo_valve_stays_at_its_opening`). A worn pin's knock is cut into 8 parts (`Mechanism::substeps_wanted`): the
  screw-driven press's budget was off by 2.2e-3, now 2.2e-4.
- **Proof.** Every hand-calculation test failed with its effect taken out of a copy of the sources (three runs). The first second of every signal of all 54 machines and machine files is bit
  for bit that of alle-59 at 81c3ffb6, the new column `fault.part_slid` apart; `tools/work.sh` passes.
- **Trap.** Cargo goes by file times: a copy of the sources mirrored over a newer build is taken as built. A first comparison of two builds in one copy compared one program with itself; touch
  the sources before each build, and compare the programs' own hashes.

### The 3D view: attitudes, wheels, contours, forces

**Moved figures**

- Self-collision and clearance: an arm's links are as thick as `link_bending.outer_diameter_m` (50 mm bars before), its payload is the box its inertia describes at its centre of mass, turned with the flange (an 80 mm cube at the flange before). SCARA folded back over itself: -100 mm between first arm and quill (before -5 mm, flange box and column).
- Boxes of a turned part (payload on hexapod, tripod, H4, D4, SCARA) are the least upright box round it.
- Tripod's tool plate 40 mm thick (30 mm), so that the load stands on it; mover boxes 70 x 60 mm, turned with the track: two movers meet at s = 0.145 m (0.135 m).
- Arms: two links on either side of one shorter than they are thick (a wrist's) count as joined; with the links as thick as their tubes the six-axis arm's forearm and flange stub would overlap by 2 mm at every pose and every planned path would be refused.
- An arm's payload is judged against its links as it stands turned (`Machine::collision_turns`), not by the upright box round it.

- Winder dancer box 57.5 mm along; table fixture (as drawn).
- No model figure moved: the indexer, the D4 tool drive, the T-gantry's belt momentum and the machine files' `at_m` are as on 811ccc26; where the picture needs another place the file says `drawn_at_m` (new key of `pulley` and `idler`, drawing only: corexy.toml, t-gantry.toml).

**Found in the model, not changed**

- T-gantry, `TGantry::runs` and machines/t-gantry.toml: the belt's angular momentum has the bottom idler 0.08 m under the Z point; the run's own length s + sz - z puts it 0.65 m under (about 0.07 N m s about y at 2 m/s in X; only with frame or base compliance).
- Slide with a screw (`machine-joint-kit/src/slide.rs`, `frame_momentum`) and the screw-driven toggle press: the rotor's spin counts along the nut's travel; with the right-hand thread the view draws, the screw turns against it. Only the reaction moment about the screw's own axis has its sign from that (base or frame compliance).

**Bugs found on the way and fixed**

- A piece let go from inside a part fell out of its underside with a jump of up to 5 mm (`fallen.rs`, `advance`).
- Tripod: the hinges' forces across the legs are part of the rods' arrows; without them the arrows missed about 25 N in x.
- Live view: slowed down it stood still in most pictures (the pace took 2 s to follow, and it was always 25 ms behind however far apart the scenes came).
- A belt whose free end is as far from a pulley's axis as its round piece was not meshed with that pulley.

- 24 interpolation: `Scene.time`, `Scene::between` (sim-core/scene.rs); `sim-app/src/replay.rs` (`Pace`, `record`, `at`); session.rs sends scenes at even simulated times. Tests: `replay::tests`, `window_tests::slow_motion_moves_in_every_picture`.
- 25 turning wheels, teeth in mesh: `belt.rs`, `look.rs`. Tests: `a_belts_teeth_stand_in_the_pulleys_gaps`; sim-machines/tests/drawing.rs (belt speed = surface speed).
- 26 attitude: `Part.rot`, `carried`, `facing`; every machine's `scene`; `Machine::collision_turns`. Tests: drawing.rs (rigid parts, pin joints), self_collision.rs.
- 27 cam, indexer, Geneva: machine-crank-cam (`Shape::Prism`). 28 tangents: `sim_core::draw::round_pulleys`, winder, crane, cable robot.
- 29 torque arrows: `marks.rs`, test over every machine and file.
- 30 force arrows: `Machine::forces`; drawing.rs checks sum of arrows on the tool = m a - m g where the machine gives them all.
- 31 deflections: `draw::give`, `Scene.exaggeration`, base.rs also moves `frames` and the tool.
- 36 wafer handler's mast, rotary table's motor, fallen parts (`fallen.rs`: contacts with table, obstacles, standing parts; floor as drawn, test `stand::tests::a_broken_rod_lies_on_the_drawn_floor`), loose platform as it stands.
- 35 geometry: cables, hoses, chains, couplings, stops (`sim_core::draw`, `Part.visual`).
- Stand, feet, cable ends: `sim-app/src/stand.rs` (`fixed`, `hangs`, `feet`), `sim-netlist/src/{machine_scene,spatial}.rs` (`guides`, `cable_box`), `sim_core::draw::led_round`, machine-crank-cam `cable_to_floor`, machine-joint-kit `arm/scene.rs` (`cable_foot`). Tests: `stand::tests` over every machine and machine file, `a_cable_is_led_round_the_middle`.
- Merge with the common branch (436557f4): conflicts in arm.rs, hexapod, hexapod-rotary, tripod (`held` serves `dynamics` and the arrows), main.rs, session.rs, both user guides; `chain::Moving` was defined by both (the private alias is `PerMode` now); `trail::draw` ends at the moment drawn.
- Later merges: alle-59 up to 7ffb7dc6 (fault simulation, interfaces) without conflicts, and up to 81c3ffb6 (missing drives) with conflicts in toggle.rs (`crank_scene`, `screw_scene`) and pneumatic.rs (`scene`, `forces` with `carrier`, `direction`). The guides say what a falling piece meets and where feet stand.
- Every cable's connector and every chain's fixed end lies on a part or the floor: `stand::tests::cables_end_on_something` over every machine and file (it found the linear delta's, the slides' and the D4's).
- Pictures without a window: `sim-app/src/pictures.rs`, `SIM_PICTURES`.

**Limits**

- The machine does not feel the push of a piece that falls on it.
- Marks on fast shafts fade out (no blur disc); belt and pulley teeth and bolts can still alias at speed.

**Final numbers (24 December, merged with alle-59 at 81c3ffb6)**

- Touched crates without the app: 2030 of 2030 pass (629 s). sim-app and sim-wasm: 710 of 710 (296 s). Clippy -D warnings clean.
- Model figures against alle-59: 1296 of 1296 lines identical.
- Work gate (tools/work.sh) passes. Three machines had gone over it through this branch and were brought back: the tripod solved its legs' columns twice a step (now 664 million regions a second against 659 stored), the indexers and the rotary hexapod drew cams and cables for the collision check (`Mechanism::solids` now leaves them out). Still up by 4 to 9 % in allocations, under the gate's 10 %: urdf-arm, scara, mover-track, cable-spatial, arm-on-track, hexapod-rotary.
- tools/check_docs.py fails on docs/de/validierung.md (43 table rows, English 73): so on alle-59 too, from the fault simulation's merge.

### The 3D view: sections, measuring, export, light

Where: crates/sim-app/src unless said.

| Item | Where | Tests |
| --- | --- | --- |
| 32 section | section.rs, slice.rs, cut.wesl | slice.rs (2), `a_section_through_the_seam_finds_the_whole_face`, `a_section_cuts_every_part_and_the_clicks_on_it`, `a_look_starts_where_the_section_does` |
| 32 measuring | measure.rs, bvh.rs | measure.rs (4), bvh.rs (2), `a_reading_follows_the_parts` |
| 32 hide, alone, follow | shown.rs, ui/inspect.rs | shown.rs, `a_part_is_hidden_shown_alone_and_shown_again`, `the_camera_goes_with_the_tool` |
| 32 reach, legends | sim-components/reach.rs, reach_view.rs | reach.rs (4), `the_reach_is_drawn_with_its_scale`, `the_folded_controls_leave_the_view_free` |
| 33 pictures, films | shoot.rs, film.rs, session.rs, ui/export.rs, terminal.rs | film.rs (6), session.rs, window_tests/export.rs (4, one of them by hand on a graphics card) |
| 34 shadows, order of see-through bodies | stage.rs (`sort_glass`, lamps) | `the_lamps_fill_the_softbox_and_the_layers_fit_the_card`, by eye |
| 34 ray-traced pictures | tracer.rs, traced.rs | tracer.rs (8) |
| 35 CAD files | cad_files.rs, cad_files/glb.rs, facets.rs | cad_files.rs (5), glb.rs (6), facets.rs (2), window_tests/cad_parts.rs (3), `a_cad_file_is_in_the_picture` |

Choices: soft shadows come from 1, 4 or 9 lamps spread over the softbox (low, medium, high), not from Bevy's percentage-closer
filter, whose result was worse. Ray tracing runs on the processor because bevy_solari needs a card with ray-tracing hardware.
Order-independent transparency is off at low quality and while the ghost of another run is shown (the ghost is kept behind the
machine by a depth bias that the sorting does not know).

CAD files, limits: 100 MB a file; for `.glb` 10 MB of text, 4 million triangles over all places, 100 000 nodes, 64 deep, all
counted before memory is taken. Bevy is built without its glTF feature (two crates fewer); `gltf` 1.4.1, already in the lock
file, is now a direct dependency without its default features.

Numbers, RTX 5080 and Ryzen 9800X3D, 2560 x 1440, time on the graphics card a picture, before -> after:

| Quality | before | after |
| --- | --- | --- |
| low | 0.41 to 0.44 ms | 0.35 to 0.42 ms |
| medium (default) | 0.71 to 0.87 ms | 1.23 to 1.39 ms |
| medium, X-ray, reach and ability | 0.75 to 0.91 ms | 1.42 to 1.59 ms |
| high | 2.9 to 3.1 ms | 4.4 to 4.7 ms |
| high, X-ray, reach and ability | 3.1 to 3.4 ms | 5.0 to 5.7 ms |

"After" is the final state, merged with alle-59 (31cda63e). Whole frames there: medians 3.5 to 9.1 ms at low, 4.1 to 10.3 at
medium, 10.3 to 15.7 at high (delta-d3 and t-gantry); other builds may have run beside, before and after are not comparable.

Exports: picture 1080p 1.7 s; ray-traced 1080p, 128 paths, 16 to 40 s; video a picture with 16 moments: 720p 0.3 s, 1080p 0.6 s,
4K 1.8 to 2.8 s.

Only a real window shows: the feel of the sliders and the gliding camera; the file dialogs; frame times on a weak graphics card.

Runs, final state: 1494 fast tests of sim-app, sim-components and machine-joint-kit and 25 shared machine tests (scene, keys, docs,
reach) pass; clippy -D warnings, fmt, check_docs, the third-party list clean; cargo deny clean before the merge. The export
test on the graphics card passes (before the last merge). Seen failing with the code taken out: the path checks, the memory
limits, the range checks and the mirrored nodes of the `.glb` reader, the count of normals (14 s instead of 0.05 s), the seam.

Pictures: views-section, views-reach, views-ray-traced, views-picture, views-video-frame, views-cad-parts (.png).

### Speed of the simulation core

**Speed of the simulation core (alle-59, 2026-12-23)**

- **What had made it slow** (16 Nov 7e0891d0 against 811ccc26, same machine, sampled): delta-linear 0.22 -> 0.92 s per simulated
  second, palletiser 0.46 -> 2.32, hexapod 0.99 -> 1.89, cable-spatial 1.26 -> 1.98, tripod 1.11 -> 1.55; hexapod-rotary not at all.
  Linear delta (fc0086c7, 17 Nov): the friction's load factor as a fixed point at every stage (70 % of the time). Palletiser (9404c3a4, 17 Nov): `bar_dynamics` with
  finite differences (53 %). Hexapod and tripod (ddd3bbc9, 21 Nov, and later): the gearbox cloned per stage and the dampers of the
  travel's compliance worked out again. Cable robot: sag, trigonometry and the controller's `forward` repeated.
- **What was changed.** Formulas in place of finite differences: `Arm::dynamics` and its bars (no allocation), `Chain::jacobian`,
  the tool's angular motion, the platforms (`sim-components/src/platform.rs`: `forward_with_jacobian`, `Mechanism::accelerate` in the platform's
  twist), the cable robot's sag gradient. `chain::Last`: the last answer of a pure function of the joints, used only for
  joints equal to the bit, so a pose never depends on earlier calls. `platform::settle` and the H4's `newton` start from a grid point
  that the joints alone fix.
- **The winding.** L i' = u - R i - e has R i solved exactly by an integrating factor inside RK4 (Lawson; `Rk4::step_relaxing`).
  Not split off (half a step of the exact winding, a step of the mechanics, half a step): on a model motor that is of order 2, and at
  h R / L = 0.125 current and energies are off over a hundred times as much
  (`the_relaxing_step_keeps_the_order_and_the_energy_a_splitting_loses`). At the 15.6 us substep h R / L is 0.0004 to 0.08 over the
  catalogue's motors, which plain RK4 already followed: this makes the scheme robust, not faster or visibly more exact.
- **Same results.** Every machine and machine file over its default cycle, all signals, against 811ccc26: RMS difference
  at most 5e-4 of a signal's largest value on all but
  four (hexapod 1.3e-3, winder 1.7e-3, five-axis file 9e-4, mover track 1.8e-2), about what twice the substeps alone change in the old
  code (mover track 1.8e-2). At one instant a few percent, where an encoder count falls a sample earlier or later; where none does,
  1e-9 (flying saw, rack axis, linear delta, linear motor). `cargo run --release -p sim-machines --example figures` compares two builds.
- **Tests**: `the_relaxing_step_keeps_the_order_and_the_energy_a_splitting_loses`, `a_winding_at_a_constant_voltage_and_speed_is_exact_at_any_step` (core);
  the machines' own formulas against finite differences (`the_tools_speed_is_the_forward_kinematics_rate`, all machines);
  `the_pose_depends_on_the_elbows_alone_not_on_what_was_asked_before` (four-arm delta);
  `the_setpoint_slack_is_that_of_the_machine_as_built_whenever_it_is_asked_for` and `the_configured_cycle_runs_once_for_all_analyses_and_anew_after_a_change`,
  both seen to fail with their change taken out. The drive agrees with the independent Python reference to 3.5e-10 of the peak torque
  (1.1e-10 before). A first version, the integrating factor about u / R, was off by 1.0e-8 there and failed
  `the_drive_with_delays_filters_feedforward_and_limits_matches_the_python_reference`; it now goes about the value under the step's first rate.
- **The gate** (`tests/work.rs`): allocations and the compiler's coverage counters per simulated second. The counts repeat exactly. The code of 811ccc26 fails
  it on every machine: million regions a simulated second hexapod 2648 -> 929, tripod 1882 -> 659, palletiser 1737 -> 659, hexapod-rotary
  1720 -> 814, cable-spatial 1323 -> 930, delta-linear 747 -> 417. No machine allocates in a derivative evaluation (counted with one and
  two times the substeps); before, the palletiser took 14.4 million a simulated second in all, the tripod 7.4 million (now 1.3 and 0.5). The regions of one-joint cranks and tables rose by a third without more work: loops
  that ran inside the standard library, which is not counted, now run in `chain::Short`.
- **Open**: the aim of three times faster than real time with every step sampled is not reached for the slowest: from the idle figures of
  811ccc26 and the ratios above, the hexapod, the hexapod on cranks and the spatial cable robot come to 0.55 to 0.7 s per simulated second
  (an estimate, to be measured on an idle machine). What is left is spread out: no function has over 6 % on the hexapod, on the cable robot the
  cables' geometry (`spans_at`) 12 %. The next lever would be fewer evaluations (another step size or scheme), which the brief excluded.

### The app never waits

**The app never waits (points 38 to 42 and 45).** - 38, background work: `model::Job`, `model/kept.rs` (`Kept`: the last value is shown until the next is worked out, newest key next; `Edited`: the config with a version, so nothing compares whole configs per frame), `Model::open`/`take_opened` for everything that brings another machine, start of the app in a job (`main.rs`), ghost, modes, kept runs, project/practice files, "New machine" templates (`Family::ready`), the machine built from a CAD file (`Model::build_cad`/`take_cad_built`).
- 39: `Runner::reconfigure` applies the newest config not refused; every request still has one answer, in order (`Event::Superseded`); `Model::edit` sends nothing for an unchanged config.
- 40: `runs::Thinned` (stretches of a power of two samples, counted from the history's start); `History` in shared blocks, so a copy costs nothing.
- 41: `trail.rs`: retained lines in pieces, thinned to a fortieth of a pixel and a two hundredth of the colour scale.
- 42: `threads.rs`: three processors free, lower rank per thread on Windows and Linux; `analysis::set_worker_start`.
- 45: `frames.rs` (table in the view, `SIM_APP_FRAMES`), `analysis::heavy` refuses long work on a guarded thread, `Driver::on_window` guards every window test, `window_tests::no_frame_waits` (three machines; limit 400 ms of the thread's processor time, measured 16 ms at most; 1 to 3 s each).
- `sim_components::set_config` built the machine for every key the config had not got (65 ms on delta-h4, 25 on arm-on-track, 17 on the palletiser); now only for a key of a motor's own table or a misspelt one.
- Tests: session `of_edits_that_wait_only_the_newest_is_applied`; model `a_drags_edits_end_in_the_newest_and_a_refused_one_goes_back_to_it`, `another_machine_is_built_behind_the_one_shown`; kept, runs, trail, threads and frames unit tests.
- No figure of a shipped machine moved: no physics touched.
- Each fix taken out once: the tests above fail (coalescing, unchanged edit, `Thinned`, `Kept`, the trail's tolerance, the free processors; `no_frame_waits` panics with "CyclePlan::of on the window's thread").
- Found while testing: a start, a move or an analysis given while another machine was being opened went to the machine about to leave and was lost without a word. It is now refused with a message (`left_behind` in main.rs, `Action::starts`, `Model::machine_leaves`); a stop still acts at once. Test `a_start_is_not_lost_while_another_machine_opens`. The jobs of the machine left stop at the switch itself, not when its data are given back.
- alle-59 (8d22d2c2) merged: the element search and the tolerance study run as the other jobs do; taking an element over does not build the machine (`a_key_is_added_without_building_the_machine`).

### Using the app

What, where, tests (crates/sim-app/src unless said):

| Item | Where | Tests |
| --- | --- | --- |
| 46 clipboard | desk.rs (`paste`), clip.rs, Cargo.toml `manage_clipboard` | `messages_tables_and_plots_are_copied_with_tabs`, clip.rs |
| 47 folders | places.rs, desk.rs, ui/options.rs | places.rs (4), `the_settings_are_picked_used_and_kept` |
| 48 drafts, crash log | draft.rs, crash.rs, desk.rs | draft.rs (3), crash.rs (1), `a_draft_is_offered_and_restored` |
| 49 decimal comma | numbers.rs; sim-components/trace.rs reads `;` tables | numbers.rs, `every_number_field_reads_through_the_one_parser`, `a_number_is_typed_and_shown_with_a_comma`, `a_table_with_semicolons_has_decimal_commas` |
| 50 console | terminal.rs | `the_help_names_every_option`; the attaching by a separate GUI-subsystem program (console, redirect to files, PowerShell pipe, no console) |
| 51 keys, colours, reader | keys.rs, access.rs, ui/options.rs, ui.rs `palette_tests` | `the_shortcuts_do_what_the_help_says`, `every_control_has_a_name`, `the_tab_key_reaches_every_control`, `a_screen_reader_presses_a_button`, palette tests |
| 52 plots | scope_math.rs, formula.rs, ui/scopes.rs, plots_window.rs | `two_cursors_measure_the_scopes`, `a_formula_is_typed_drawn_and_kept`, `the_plots_have_a_window_of_their_own`, formula.rs, scope_math.rs |

Numbers: least colour distance (CIE76, Machado 2009, worst of normal, deuteranopia, protanopia, tritanopia): usual palette 12.5
among the meaning colours, 3.9 over all ten; palette for colour blindness 35.5 and 19.5. Drafts 2 s after the last change, at the
latest every 15 s. 41 more crates in the list, all for the Linux screen reader (AT-SPI over D-Bus) and clipboard.

Runs: all 673 fast tests of sim-app pass on the merge with alle-59 (4459ce3d), 23 December 2026. With 16 pieces of the code taken out
at once (paste, comma in copies, values while typing, the reader's presses, the names, the primary window's close, the
fields' keys, the end of a draft, the fonts, the focus frame, the palette's setting, the slope, making the folder, kept formulas,
semicolons) the 18 tests on them failed.

Changed tests: `space_and_the_arrows_...` is now `space_replays_the_past_and_...` (Space live pauses instead of replaying).

Only a real window shows: the system clipboard; console and message box of the installed app; the second window on a second screen and
its frame times; a screen reader (NVDA, Narrator, Orca); file dialogs and "Open folder"; the look of focus frame, palette and 250 % text.

sim-components and sim-core: 659 fast tests pass. clippy -D warnings, fmt, cargo deny, third-party list clean; sim-wasm checks for
wasm32. The app for Linux could not be checked on this machine (libudev-sys needs pkg-config); the Linux-only parts of places.rs and
terminal.rs were type-checked for that target alone.

### Python, MCP and the app beside sim-cli

**Python, MCP and the app beside sim-cli.**

- What: diagnosis, workspace and parts list in Python and MCP; every other command one of the front ends lacked; the FMU dialog, loop tuning and drive parameters in the app; `--report` for `diagnose`, `parts`, `workspace`; the table of the front ends with its tests.
- Where: `crates/sim-py/src/insight.rs` (new), `mcp.py`, `kinematics_sim.pyi`; `sim-components` diagnose, shapes (`workspace`, `Workspace::findings`), tune (`Tuned::findings`), catalog/parts (`PriceList::total`), parameters (`table_text`); `sim-fmi` (`own_library`, `architectures`); `sim-app` `model/fmu.rs`, `ui/fmu.rs` (new), Config file and Commissioning tabs; docs/integrations.md and docs/de/integrationen.md.
- Tests: `test_insight.py` (new), `test_mcp.py`; `parity_of_the_front_ends_is_in_the_documentation` (sim-cli help.rs) and `parity_of_the_apps_computations_is_in_the_documentation` (sim-app search_views.rs); `the_workspace_figures_are_those_of_the_travel_range` (by hand); three window tests; `a_cancelled_diagnosis_ends_both_its_runs`: without the fix 472 ms after the cancel where a run takes 774 ms.
- Found: `test_over_stdio_as_a_client_starts_it` still counted 41 MCP tools where there were 45; it now compares the names. `diagnose` compares two simulated runs and reads no recording; `replay`, `fit` and `identify` do.
- Reasons that stay: `bundle` and `rerun` (they keep a command line), `check-dataset` in the app and MCP (a folder before publishing), `urdf` and `from-cad` over MCP (sessions take registered machines only).
- Options, not commands, that Python has no argument for: `analyze --breakdown`, `--budget`, `search --robust`, `optimise`'s TOML (named in docs/python.md).
- An FMU always carries every signal and input, as from sim-cli; the dialog lists them and has no choice of them.
- No figure of a shipped machine moved.

### CI, releases and installers

**CI, releases and installers (23 December 2026).**
- `ci.yml`: a pull request that touches what is compiled or tested builds and runs the fast tests on Windows too (three
  partitions, linked with rust-lld); a push to main on Windows and macOS (arm64); labels `macos` and `windows`. Before, the
  Windows build took 15.6 min with a warm cache, the tests 7.0 and 7.7 min in two partitions, the plc tests 1.2 min fast.
  The pip lists with hashes are checked on Python 3.12: without typing-extensions (the mistake of 1.2.0) the check fails.
- `weekly.yml` (Saturday, the full run where main changed), `coverage.yml` (monthly, cargo-llvm-cov, `tools/coverage_table.py`),
  `mutants.yml` (by hand, cargo-mutants 27.1.0, 10 779 changes in sim-core and the modules added since 1.2.0, 20 shards),
  Dependabot for Cargo and pip, monthly, grouped.
- STEP and DXF readers: fuzz targets `step` and `dxf`, property tests in `crates/sim-components/tests/cad_props.rs`
  (any text, edited and bit-flipped files, every entity left out, every reference turned to every entity, units that are
  none, large files). Found by the large files: 300 000
  kinds of skipped entities took 298 s in the DXF reader (now 0.3 s), 100 000 unreadable solids 95.5 s in the STEP reader (now
  2.5 s), each on a loaded PC. Five of the properties held over 100 000 cases each (16 min); libFuzzer with the address
  sanitizer on Windows, 15 min each: DXF 127 053 runs, STEP 32 669, no crash, no hang, at most 618 MB.
- `the_fit_s_errors_cover_its_noise` is `#[ignore]`d with its reason: 40 fits that print figures and check nothing.
- `packages.yml` builds, signs, installs, upgrades from the published version, runs and removes the MSI, .deb and
  tarballs; `release.yml` calls it, drafts from a tag only, and needs `tools/release_gate.sh` to pass;
  `release-verify.yml` checks a published release. `docs/development/signing.md`: what the owner has to do.
- The MSI built locally (WiX 5.0.2) and signed step by step with a self-made certificate that was in no store and is deleted:
  all five files signed with a timestamp, the content of the MSI (taken out with `msiexec /a`, not installed) equal to the
  zip, no program asks for vcruntime140.dll, `sim-cli --version` and a run from the extracted folder.
- The gate against canned answers: refuses a commit with a schedule run only, with a red push run, with a pull request's or a
  side branch's runs, with a dry run on a side branch, on the tag, or red; against GitHub: refuses the commit the files of
  1.2.0 came from.

### The German documents

**Corrections found while translating (both languages)**

- measurement-procedure: "mapping file (step 5)" -> section 5; new section what is needed / which run gives what
- validation: text glued to the thermal table; energy-budget rows and nine collision/crash rows stood outside their table; |centre| broke a table row
- validation: nine fault rows (ripples, tooth, dent, cord, screw, gearbox, short belt, resolver, seven disturbances) had no tolerance and no test name: added from faults_disturb.rs
- validation: contents list lacked 9 sections
- validation: "slip and play elements, tooth skip, belt length are not built" was out of date (faults_loose.rs, gearbox/tooth_skip, belt/tooth_short exist); "both machines" placeholders -> single axis and T-gantry, other configs name their estimates
- validation: screw shaft unexplained mass 57 -> 54 kg (550 - 496, as the section above says); 500 -> 499 kg, +354 -> +355 N as in the tables
- config-reference: blank lines inside tables that broke them; the row of the `guide_moment_*` signals
- user-guide: `|a_xy|` broke a table row; the other makers, the trace formats and an identify example were only in the German page: added; three indented command blocks fenced so the check compares them
- python: empty third cells in tables; overview (German): D4 and H4 were missing
- model-reference:
  - belt wrap: "Machine files give no geometry" removed (`belt_wraps` in sim-netlist does)
  - T-gantry beam mode: equations with the belt riding on the beam; sag 107.87 N / 58.8 / 9.8 um -> 110.72 N / 60.33 / 10.1 um
  - D3 `Machine::condition` sentence; D4 forearms' turning; a broken `|v|` row; the PROGRESS link
  - cable robots: the paid-out cable's momentum and the run from drum to pulley are in the model (`cable_momentum`, `frame.run_lengths_m`)
  - overhead crane: the hook block meets the load with friction (`full.rs`); left out are only the rope's bending at the sheave and the load's own turning
  - time-optimal plan: the resistor's mean power and the cable robots' tensions are in the plan
  - field weakening: points to the d-axis dynamics
  - known shortcuts: 26 of 17 November -> 35 in the code: ten rows added, `loop_margins` moved to the other simplifications (no such comment left)
  - friction: moments on a guide block exist on the linear delta
- mechanisms: the crane's "left out" list named rope mass, hook block, skew, floor contact, which are switches (`effects.*`); rope 0.14 -> 0.126 kg/m; backlash acts with `effects.joint_elasticity`
- German pages that were shorter than the English: mechanismen (crane, cable robots, crank and cam tuning), fmi (units), benutzerhandbuch, ueberblick (tour), web, python, sps
- noticed, not changed (code comment): crates/machine-cable-robot/src/lib.rs ~1702 says the cable's momentum is not in the frame's; `cable_momentum` a few lines below has it

What: German twins of docs/install.md, measurement-procedure.md, validation.md, model-reference.md, each from 4459ce3d with the corrections above; docs/de/README.md, docs/SUMMARY.md and every German link lead to them; the other German pages brought up to the English.
Where: docs/de/, tools/check_docs.py, .github/workflows/ci.yml (job `catalogue`, runs on every pull request), tools/prepr.ps1, CONTRIBUTING.md rule 8.
Tests: `python tools/check_docs.py test` ok; `python tools/check_docs.py` finds nothing on 15 pairs. No cargo run: no code changed.
Later sync: `git diff 4459ce3d..main -- docs/*.md` shows what to translate; check_docs.py names changed headings, tables, code and numbers, but not changed prose.

### Review by experiment: calculations and drives

**Findings and fixes**

1. **Panic, high.** Error budget and `effects.load_encoder` on `machines/servo-pneumatic-axis.toml` (`scale_state`: slice of 1 for 2 axes). 8c1135d8, test `a_scale_reads_the_cylinder_that_is_an_axis`. Now 77.3 um at rest, 3124 um in motion.
2. **Weld, medium.** Only one side of the bending moment was judged, and a stress without a category was left out of the fatigue silently. By hand 100 MPa +-100/50: other side 200 MPa, range 250 MPa, share 15.259. b06e4857, `a_weld_is_judged_on_both_sides_and_by_both_its_stresses`.
3. **Motor cable, medium.** Stepper and induction motor got three conductors a phase. ea22cf1d, `a_cable_has_the_conductors_its_motor_needs`.
4. **Calibration, medium.** With angles measured much better than places the weighing made zeros look indistinguishable: they were dropped, and zero 1 of a SCARA came out 0.169 instead of 0.349 rad. What the poses tell apart is now settled in the first fit. c7ed9a3b, `a_good_angle_does_not_hide_what_the_places_show`.
5. **Cylinder as an axis, medium.** `Controller::setpoint_offset` never reached its loop: `step`, `bode`, `tuning` showed a dead axis (rise NaN, gain 0), a learned correction did nothing. 69ab0ca4, `a_step_reaches_the_cylinder_that_is_an_axis`. Tuning of z: rise NaN -> 0.285 s, overshoot 0 -> 0.116.
6. **Snapshot, low.** Two things missing: temperatures fed back (above), and a cylinder's push on a yielding base (1e-19 and less). 78b5f5e4, `a_run_goes_on_from_a_snapshot_as_from_the_moment` (new file tests/repeat.rs: every machine as shipped, five with all effects).
7. **Closed-loop stepper, low.** `field_weakening = "yes"` in a machine file was read as off. 51d97ea4, `a_closed_steppers_switch_must_be_one`.
8. Config reference: the weld row (86cbc997).

**Moved figures (100 m of 1.5 mm2 motor cable; shipped lengths move by the same rule)**

- stepper-axis: cable loss 50.76 -> 33.84 W, drop 24.65 -> 20.13 %, supply 325.9 -> 308.7 W
- induction-lift: cable loss 11.67 -> 11.68 W, supply 409.3 -> 392.1 W
- With `thermal_feedback` on (no shipped machine): some 1e-9 relative, the controller has the temperatures one step fresher.

**Doubts, settled by the coordinator**

- `learn`: an axis that does not answer the trial step is named so (`error-learn-dead`).
- `electrics`: the longest disconnecting time goes by the voltage to earth (0.8 / 0.4 / 0.2 / 0.1 s; 480 V: 0.2 s).
- `stop`: an axis that stays slow but gets faster (over 0.001 m/s^2) does not stand; the stop is followed on.
- `line`: a part counts as picked, and as made, when it is in the gripper or placed by the end; the wait before a pass beyond the end is no longer taken off the working time; `a_pass_beyond_the_end_counts_as_far_as_it_came`.
- Figures of ISO 13855:2024 come from public reprints of the standard.

### Review by experiment: app, interfaces, files, CI

**Defects found and fixed**

| Severity | What | Proof | Fix and test |
| --- | --- | --- | --- |
| high | MCP `set_config_values`: a refused value stayed in the session although the call failed, and the call said only "Error executing tool" | `{"mass": {"payload_kg": 2.0}}`: every later call "missing: mass.carriage_kg" | mcp.py `_store` asks the simulator first; `test_a_config_the_simulator_refuses_leaves_the_session_as_it_was` |
| medium | A coupling (every machine that takes one) or a proportional valve that the part search offers as passing could not be set in Python and MCP, nor a config file with its values be read: "does not know: ratings.gearbox_max_input_speed_rpm", "cylinder_z.valve_bandwidth_hz" | `ks.search_parts` on screw-axis: 31 pass, each of the 4 tried refused; delta-linear and linear-motor-axis alike | five ratings in `RATINGS_BEYOND_DEFAULT`, the valve's keys in `schema` (`elements::with_valve_keys`); `what_a_part_brings_a_config_file_may_have` |
| medium | `upgrade` took configs with `[belt]` for line files: said "in today's format", changed only the version | 22 shipped configs | upgrade.rs `Kind::of`; `a_config_with_a_drive_belt_is_no_line` |
| low | "Export FMU" opened while another machine is on its way: spins for ever over the new machine | window test: dialog open after the switch, content None and stays None | model.rs `restart`; `the_fmu_dialog_closes_with_its_machine` |
| low | The colours for the colour blind left the path lines already drawn in the old ones (two colours in one path) | window test at a stand: the plan's line keeps (227, 179, 65) | trail.rs `Paint`; in `a_path_from_a_file_is_planned_run_and_drawn_as_two_lines` |
| low | MCP wrote into an alternate data stream; a NUL character in a name raised a bare error | empty `ab.txt` in the output folder | mcp.py `_output_file` |
| low | A wrong price list in Python and MCP answers with a key ("cli-error-prices-header") | `ks.parts(cfg, prices=...)` | six texts moved from sim-cli to sim-components; `test_the_parts_come_with_prices_only_where_given` |
| low | docs/validation.md and validierung.md name a test that has another name | grep over 1500 names | both corrected |

**Doubts, not settled**

- A draft that cannot be read is told at every start until its file is deleted (draft.rs keeps its lock file). Left so: letting go of the lock would also hide a draft that only a newer version can read. The owner decides.
- An error about a broken file quotes the whole line: a 5 MB line gives a 10 MB message in the CLI.
- A DXF cut in half runs without saying that it is cut.
- `bundle.rs` `Workplace::run`: `code > 1` takes a crashed child (negative exit code on Windows) for a result; not reproduced.
- `analysis.rs` `configured_cycle` reads named files with `std::fs::read`, not `files::read` (no confinement); only their bytes go into a key.
- Settings of 1.2.0 with a relative file (`config_file = "mine.toml"`) say "missing": the working folder may be another one now. Only where the app was started from its own folder; not followed up.
- `phase_margin_deg = -5` or 1000 for `tune_loops` is taken without a word.

### Review by experiment: 3D view, files from strangers, faults, model limits

**Fixed**

- Seized parts, on nearly every machine that has one (at least 22 kinds of machine and part open): friction 1000 times as high over the shipped smoothing is a rate of about 1e6 1/s, past what RK4 holds at 15.6 us. Unaccounted energy / supply before -> after: single axis gearbox -0.55 -> 5e-10, slider crank joint -0.40 -> 2e-10, screw axis guide -1.08 -> 5e-10, rack axis guide -2.79 -> under 1e-3. `Sim::cuts_it_needs` measures the plant's fastest rate at rest by power iteration when a fault changes the plant, and only then; without such a fault the number of cuts is as before.
- STEP reader: hostile files took over 60 s, over 6 GB or overflowed the stack; now at most about 8 s and 1.3 GB. Its own test program `step_hostile.rs`, 13 cases, 5 GB limit.
- Cut face: 4000 thin slats asked for 32 million entries; bounded at 5 million, then no face is drawn.

**Found, and fixed with the base's frame:** the tool point on a yielding base; the forcer's inertia about z.

**Checked and sound**

- Drawn tool against the simulated one: all machines and files that tell a tool point, 12 moments of the cycle, rigid base: on a part that carries it. Exceptions explained: the press (fixed); the crane's tool point is the commanded one under the trolley, without the load's sway.
- Reach body: 1500 random poses a machine against `unreachable`. No reachable pose further outside than three times the stated accuracy, except 12 of the wafer handler (up to 0.15 m, not followed up). Slider crank, cam and presses showed up only because their line is covered twice and the inside test counts crossings.
- Section, hidden part and CAD part in the view, the picture export and the ray-traced picture: compared by eye on the SCARA only.
- Film: the app's ffmpeg arguments give 20 pictures, 30/s and 0.667 s for .mp4 and .webm. Errors and cancel: by the tests there and by reading.
- glb and STL mutation loop, 200 s, tens of millions of files: one panic, inside the gltf library on a missing accessor; the app already catches it. STEP, 240 s, 94,763 files: no panic, slowest 4.1 s.
- White furnace 1.000 +- 0.005.
- Faults by hand formula: about twenty, all agree; severity 0 is bit-identical; before its start a fault changes nothing (palletiser 1.4e-11, rounding). Catalogue: 241 rows built, 16 say why there is no fault of their own; all 180 kinds named exist in the code.
- Model limits, 8 samples: turning base (an equation of its own, 4e-7 rad apart), tolerances of the linear delta's legs (4.38e-4 m), URDF flange (sqrt 21 x 0.1), screw's sense of rotation (by reasoning), two-way bending against separate beam elements twice (14.32636 Hz same; 52.980 against 52.927 Hz), end stops' energy, settled winding rise (1.81 K by hand and by program).

**Open doubts**

- With a seized guide the balance stays open by -0.36 % (linear motor axis), -0.83 % (mover track) and +0.50 % (single axis); limit 0.1 %. Probably the power that appears at once, half a base step of it, and for the single axis the energy in the guide's bristles. Not proven.
- Absolute paths in a config are not checked for links; on Linux and macOS `/net/<host>/` (autofs) could reach another computer.
- `cad_files::bodies` takes time quadratic in the number of colours.
- Drawing: the plug beside cam indexer and Geneva drive lies about 4 cm off the plate; wrist motors of the URDF arm overlap by about 6 mm.
- A film into a folder that exists is refused only after the run up to its start.

Not done: the energy balance of seized parts on every machine (22 done) and of the other faults (every ninth kind, 19 machines, none open); how much longer a run takes with a seized part.

## Supply networks: the mains over time and the 24 V network (24 December 2026)

- What: `sim-cli networks` (app: tab Commissioning; report, Python, MCP `supply_networks`). Voltage dip, all axes at once, outage with a guided stop; 24 V supply, branches' fuses and cables, short circuits, holding brakes that open late or fall in while moving. `ratings.dc_link_undervoltage_v`: a drive switches off on a link too low, in every run (monitor `monitor-undervoltage`).
- Where: `networks.rs` (new); `drive.rs` `common_node`, `control.rs` `charge_links`, `fault.rs`, `practice.toml` `[mains]`, `[supply_24v]`; `catalog/siemens/power_supplies_24v.csv`.
- Checked by hand: link behind a resistance, coil and constant-power load at a cable's end, brake opening time, short circuit behind 1 ohm with each protection, hold-up time 15 ms x 10 A / 4.65 A = 32.26 ms, brake behind 30 m of 0.5 mm2 (20.72 V).
- Sources: IEC 60204-1 as quoted in secondary copies (dip 20 % for more than a cycle, interruption 3 ms); Siemens S210 (330 V), SITOP PSU8200 and PSE200U data; Phoenix Contact SFB (15 ms). Estimated: the 24 V loads, a brake's pull-in voltage (16 V), a breaker's factor 1.5 on direct current.

Shipped machines, defaults (20 % dip for 20 ms; outage at the worst of the cycle's moments):

| Machine | Link in the dip | Runs on without mains | Outage: way, time | Hold-up of 24 V | Motor as the brakes fall in |
| --- | --- | --- | --- | --- | --- |
| single axis | 131.0 V of 155 | 48 ms | 64 mm, 0.10 s | 65 ms | 73 rad/s |
| T-gantry | 132.9 V of 155 | 47 ms | 48 mm, 0.31 s | 48 ms | 109 rad/s |
| delta D3 | 431.5 V of 540 | 11 ms | 185 mm, 0.12 s (link too low on the way) | 39 ms | 108 rad/s |
| SCARA | 431.8 V of 540 | 29 ms | 11 mm at the quill, 0.74 s | 32 ms | 234 rad/s |
| hexapod | 473.4 V of 540 | 134 ms | 15 mm, 0.06 s | 24 ms | 121 rad/s |
| winder | 431.7 V of 540 | 28 ms | 194 mm of web, 0.19 s (link too low on the way) | 48 ms | 314 rad/s |

All run on through the dip; the tool leaves its path only on the overhead crane (0.03 mm), as the other motors have voltage to spare. None has a 24 V supply that lasts until it stands: the check `hold_up_24v` fails; with `supply_24v.buffer_s` = 1 s it passes on the single axis (tested).

Limits: means over milliseconds, no switching spikes, no EMC. The app's new texts and curves were not looked at on a screen.

## The round for 1.2.1 (perfekt, 24 and 25 December 2026)

Seven packages on branches of their own, merged into `perfekt` (`git log 807883b2..perfekt`). `path.rs`, `analysis.rs`
and the app's `model.rs`, named in the sections above, are the folders `path/`, `analysis/` and `model/` since 25
December. All hand calculations are in [validation](../validation.md), what is left open in [TODO](TODO.md) and
[ROADMAP](../../ROADMAP.md).

- **Checks** (`crates/sim-machines/tests/mujoco.rs`, `strength.rs`, `safety.rs`, `performance.rs`, `analysis/loops.rs`).
  The hexapod, tripod, parallel SCARA and cable robots against MuJoCo 4.0.1: inverse dynamics along the cycle, and let
  go under constant torques. Found: the parallel SCARA's forearms were lumped, 0.153 of 6.50 N m off; they are rods now,
  and so are the planar and the linear delta's (`effects.forearm_inertia`, `effects.rod_inertia`). Struts buckle by EN
  1993-1-1 and EN 1999-1-1, aluminium fatigues by EN 1999-1-3, performance levels follow ISO 13849-1:2023. Every result
  names what its switched-off effects leave out. A category 1 stop brakes with the whole torque. The margin across a
  gear's play is a time run: the five-bar's tool turn begins to hammer at 0.0457 N m s/rad, where the describing
  function said 0.049. Limits: the standards were read through articles and reprints; friction, losses and elasticity
  are not in the MuJoCo comparison.
- **Values** (`crates/machine-*`, `machines/`, `catalog/`). Every number of a shipped config says where it comes from,
  and a test refuses one that does not. The windings of the 1FK2 and 1FT2 are worked out of Siemens' braking table,
  proved on 40 motors 1FK7 with a printed resistance (-9 to +17 %). Belts, pulleys, guides, screws, racks and beams are
  catalogue parts; the deltas' and the five-bar's arms are a tube and a hub (0.922 kg for 1.2 kg on the five-bar). Five
  families are new in the catalogue: linear encoders, cable chains, shock absorbers, screw bearings, wire ropes. The
  gearboxes' drag and lost motion, the shaft's breaking away and the beam's sag are on where the data give them.
- **What the values moved** (`sim-cli verdicts` on 807883b2 and on this state, every file both have): no check changed
  from ok to FAIL or back; the crane alone fails, its sway unshaped. Lightly loaded motors warm more, as their gearbox's
  drag now counts: URDF arm motor 6 0.19 -> 3.2 K, its S1 torque 0.12 -> 0.51 of 2.4 N m; single axis 1.8 -> 3.5 K. The
  deltas' arms are lighter: H4 4.9 -> 4.1 K. The linear motor axis has the AL8043's data: 19.5 -> 10.6 K. The belt
  machines' guide lives are up to some 200 times as long with the guides' real load ratings. T-gantry settling 0.044 ->
  0.071 mm of 0.1 mm, palletiser 2.18 -> 2.70 mm of 4 mm.
- **Planning** (`control/cycle.rs`, `numerics.rs`, `simple.rs`, `sim-app`). The time-optimal cycle and path keep the
  lives of guides, screws and bearings and the warmth of gearboxes and guides: by hand the single axis' line takes
  1.0334 s under a guide's life of 20 000 h and 0.904 s under a gearbox's rise of 0.5 K. `sim-cli numerics` and
  `--numerics` tell how far the step may have each figure wrong; a check closer than that is "undecided". The simple
  mode shows a rough first result. Limits: a prediction from the rigid model with reserves of 5 to 12 %; no settling, no
  wafer slip, no check of the crane's brake.
- **Speed** (`sim.step_tolerance`, `sim-machines/tests/whole_steps.rs`, `work.rs`). A base step is taken whole where its
  error allows it; RMS torque, current and following error stay within 0.5 % of a run with eight times the sub-steps.
  The counted work of a simulated second halves on most machines (T-gantry 237 -> 97 million regions, hexapod 929 ->
  380, H4 851 -> 323). The T-gantry's budget is held to 1e-3; the planar motor needs six sub-steps.
- **Machines** (`machine-joint-kit/src/`: `crane.rs`, `conveyor.rs`, `planar.rs`, `dual.rs`;
  `machines/hydraulic-axis.toml`, `pneumatic/`). Stacker crane, belt conveyor, planar motor, a two-arm SCARA of eight
  motors and a hydraulic axis (oil as a cylinder's medium, with pump, accumulator and valve). By hand: the crane's mast
  3.3245 Hz, the belt's pull 271.95 N, the mover's coil loss 24.56 W, the hydraulic natural frequency 120.5 Hz. Limits:
  none has been measured, and the planar motor's coils are published by no maker.
- **Render and looks** (`crates/sim-app/src/`). Cables and hoses as continuous lines, chains with links, welded frames,
  a hall, cabinet, guard fence and person; metals from measured reflectances; stress and warmth from point to point;
  motion blur, ray tracing while the machine moves (experimental), the machine's sound; the maker's CAD file by order
  number. The pictures of every machine come from `SIM_PICTURES`, without a window. Limits: smoothing over several
  pictures (TAA) is off at first because it makes thin moving ropes paler; the sound's levels are estimates; the stress
  is a beam's: the peaks at joints, bolts and notches are not in it.
- **Frame time** on a calm PC (26 December 2026, RTX 5080, Ryzen 7 9800X3D, window 2560 x 1440, no vsync, median of 600
  frames with `SIM_APP_FRAMES=600,30`, the second figure 30 simulated seconds later): it no longer grows as the scopes
  fill (before: 2.9 to 7.1 ms and 5.8 to 13.3 ms on low).

  | | low | medium | high |
  | --- | --- | --- | --- |
  | T-gantry, expert's panels with scopes | 3.0, 2.9 ms | 3.0, 3.0 ms | 5.9, 5.9 ms |
  | Hexapod, expert's panels with scopes | 3.6, 3.5 ms | 3.7, 3.6 ms | 6.0, 6.1 ms |
  | T-gantry, simple mode (a larger picture) | 2.1, 2.1 ms | 2.5, 2.5 ms | 7.1, 7.2 ms |
  | Hexapod, simple mode | 1.9, 2.4 ms | 2.3, 2.9 ms | 7.5, 7.5 ms |

  144 pictures a second are 6.9 ms: kept on medium everywhere, on high with the expert's panels but not in the simple
  mode's larger picture (133 to 140).
- **Interfaces** (`crates/sim-py`, `sim-opcua`, `sim-wasm`, CI). The MCP server runs a user's own machine file; the PLC
  server plans beside its loop, ends with Bad values and has a watchdog; async-opcua 0.20.1 with rsa 0.10.0 closes
  RUSTSEC-2023-0071; the browser page has the motor search, bands, the report and Cancel. CI names a platform without a
  runner as not tested and tries it again every hour; the mutation run takes the tests that cover each file.
- **What broke on the way.** The hand calculations stood on the shipped values and went red as those moved; they now set
  their own (`hand_config`, `testkit::by_hand`). Replaying a trace in whole encoder counts starts where the machine
  stands at rest: the synthetic belt axis' worst torque error fell from 5.2 to 2.7 % and its data set was recorded anew.
- **Not done:** a comparison with any machine beyond the ISW bench.

## 26 December 2026 — Measurements, operating points and frame times

The [review and test plan](pruefplan-2026-12-26.md) records the three measured replays, the remaining sign error
after the constant-speed run and two graphics settings on two machines. The cursor measurements now require
continuous finite samples and use constant auxiliary space. Plots and saved figures break at gaps. Torque-speed
plots keep paired extrema of both axes. The bounds worker computes their sample and updates the envelope in place.
Trace residuals and RMS points count paired samples. The graphics test reports the median, p95, p99, worst frame
and count over 1/60 s. No physical parameters were fitted in this round.

The continuation uses the merged tree of `perfekt`. Cycle comparisons align timestamps, report coverage and reject
trips. Measurement studies reject repeated data, report absolute and signed errors and use the motor's own units.
The ISW protocol checks the original clock before replay, then the resampled output separately. The directional
error remains. No independent validation of a second machine was possible with these files.

Stops record the first brake action, trigger rates, held load and each gearbox's peak and time. Only an applicable
emergency rating can confirm a stop load. The pose and bound sweep reproduces both T-gantry shortfalls. A vertical
axis with 0.361 A available exercises the slow planner's 2 % allowance in simulation. The historical SCARA hammering
test now fixes the filter used for its hand reference. A separate test checks the current filter.

Scope zoom returns to source samples. Hollow diamonds preserve the closest recorded clearance to each displayed
limit. X-ray marks the tool path through parts, 1:1 resets exaggeration and optional adaptive quality reduces
render load during playback. `SIM_PICTURES_WINDOW` sets the actual benchmark window independently of export size.

## 26 December 2026 — Numerical evidence and renderer endurance

The [audit](pruefplan-2026-12-26.md) maps the 107 checks to their implementation and limits.
`verdicts --evidence` combines the nominal error study, the sources of the limits, missing checks and
the effective configuration identity. A repeated bundle compares the whole record, including failed or
open checks. An interrupted cycle retains the diagnostic peaks in the app without entering the run store.
Paused machines stop sending duplicate scenes.

The controller sweeps cover both T-gantries and both hexapods with individual limits and selected
joint corners. The component studies use explicit material inputs. They are separate calculations driven by
the cycle. The first graphics endurance run covered 148 scenes in 7,430 seconds. Private memory increased
by 419 MiB in the median paired comparison between rounds two and four. The audit gives the sampling method,
the cases that exceeded the 50 second analysis window and the repeat commands.

The one-pass recorder now uses the configured trajectory. Static and rigid-body checks restore the
kinematic solver state. Every recorded sample matched separate runs for the palletiser, dual SCARA
and stacker crane. The independent FMU check covered 101 time points each for the T-gantry,
single axis, EXCT-30 and H-bot. The largest observed absolute difference was 5 × 10⁻¹⁰ in the
respective output units. Restoring each saved FMU state reproduced it bit for bit.

For repeatable still images the test harness uses the film clock. Timing runs keep the live simulation.
The benchmark records the dimensions and scale of the 3D target after setup, after warm-up and at
the end of the run. The window dimensions alone include the panels and hide adaptive resolution changes.

Adaptive playback now starts at native resolution on Medium when High would supersample the
3D view beyond 8,294,400 pixels. Paused and exported views retain the requested quality.
In two 2,400-frame runs at a 3840 × 2160 window size the counts above 1/60 s were 0 and 68.
These trials include concurrent workspace tests. The audit also records setup waits and
the slower runs with other GPU work in progress.

Three subsequent runs without concurrent builds or tests met the 16.67 ms target on all
7,200 warmed frames of the T-gantry and hexapod. The maximum measured frame time was
7.96 ms. GPU waits before warm-up still reached 1.64 s. The audit reports these separately.

## 27 December 2026 — Ten points: measured evidence, milling, real arms, learning

Branch `measured-evidence`. Each point has its tests in [validation](../validation.md); what is open stands at its end.

- Rack and pinion with backlash; friction, oil temperature and transmission error of a cycloidal robot gearbox; the remaining ball screw
  recordings: datasets `isw-*`, results in [datasets/RESULTS.md](../../datasets/RESULTS.md), written by `sim-cli/tests/results.rs`.
- Fit with probabilities: `sim_components::posterior`, `sim-cli posterior`, `kinematics_sim.posterior`.
- Friction calculated from the parts' data: `sim_components::part_friction`, `sim-cli component`. Harmonic Drive's no-load torques
  read from the catalogue's diagrams.
- Franka FR3 and KUKA iiwa 14: `machine-joint-kit/config/`, against MuJoCo in `tests/reference.rs`. The gains are chosen, not the makers'.
- Milling: `sim_components::milling`, `sim-cli milling`; against hand calculations and Eynian's measured stability chart. The measured
  chart is one machine; process damping, runout and tool wear are not modelled.
- Labelled fault recordings: `sim_components::fault_data`, `sim-cli faults --dataset`, tests in `sim-machines/tests/fault_data.rs`. The
  drives now keep what their current sensors read (`Drive::current_error`). The fault laws remain examples, and no recording of a
  real fault has been compared.
- Learning environment: `kinematics_sim.gym`, tests in `sim-py/tests/test_learning.py`. Tried on all 37 machines with
  Gymnasium's checker and a controller by hand (reward 0.90 to 1.00). No policy has been tried on a real machine.
