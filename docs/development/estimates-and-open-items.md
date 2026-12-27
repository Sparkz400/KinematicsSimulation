# What is estimated, chosen, left out or unverified

State: 25 December 2026, the round for 1.2.1 (branch `perfekt`). First written on 17 November 2026 after the physics
audit; dates in the text say when a figure was taken. This file lists everything that is **not taken from reality or not
derived**: values without a source, rules somebody chose, what the models still leave out and how large that is, and
what no run has checked. Sections 9 and 10 and the lists headed "Fixed" are history.

Words used: **estimate** (a value with no source, chosen to be plausible), **chosen** (a rule that is
defensible but not derived from physics or a standard), **left out** (the model knowingly omits it;
the size is given where it was measured or worked out by hand), **unverified** (written, not run or
not checked against the source).

Vendor facts with document and page are in [vendor-facts.md](vendor-facts.md).

## 1. What code cannot close

These need data that no vendor publishes, or a measurement on hardware.

| What | Where | Why it stays |
| --- | --- | --- |
| No measured trace of one of this project's own machines | `docs/validation.md` | The only measured data is the external ISW ball-screw set under `datasets/`. Everything else in "validation" compares the program with a hand calculation, an independent script or itself. |
| S3 duty line in the torque-speed chart | `charts.rs` | No catalogue the simulator reads prints S3 data. |
| Standstill values of Yaskawa and Mitsubishi motors, rated torque of SEW CMP | `catalog.rs` | The makers print only one of the two; the other stands in (overstates what the motor carries at speed by a few per cent). |
| Winding resistance of motors whose maker prints none; base-load current of drives | `catalog.rs` | The 1FK2 and 1FT2's is worked out of the braking table (`winding_derived.csv`, within -9 / +17 %); for other makers' motors without one the config's stays, and the S210's share of the rated current stands in for the base load. |
| Winding resistance and inductance of the Siemens 1FK2 / 1FT2 | `siemens/winding_derived.csv` | Siemens prints them nowhere; the configs and a motor by name have the same values worked out of the braking table (2.66 Ω and 34.9 mH for the 1FK2105-4AF). Closing it: the per-motor data sheet from Siemens' data-sheet service. |
| The split of a motor's iron loss into eddy and hysteresis parts (one exponent 1.5 for both) | `drive.rs` | No maker prints iron loss over speed. |
| The magnets' temperature (eddy heating of the rotor) | `drive.rs` | No maker gives the rotor's loss. |
| The shape of a gear's hysteresis loop at a reversal, its presliding stiffness | `mech.rs` | Not published; both default to the gear's stiffness K1 (keys `gearbox.hysteresis_stiffness_factor`, `gearbox.mesh_stiffness_factor`). |
| Motor-specific adapter plates and shaft lengths for a named axis | `catalog/mechanics.rs` | Needs the makers' configurators. |
| Bearing life factor below κ = 0.1 | `analysis/life.rs` | ISO 281 gives no factor there; 0.1 is taken. |
| The Beckhoff XTS mover's centre of mass | `machine-mover-track` (`mass.centre_offset_m` = 0) | Not published; needs the vendor's CAD or load diagrams. Mass 651 g is sourced. |
| A planar motor's coils: force constant 3 N/A, 1.8 Ω, field over the gap e^(−2πz/30 mm) | `planar-motor.toml` (`[coils]`, `[motor]`) | No maker publishes them. Scaled from one figure, the 54 W Beckhoff names for a standing XPlanar mover of 155 mm. |
| What a drive does with its setpoint on a late fieldbus frame | `control.rs` | No primary text found (SINAMICS documents only the tolerated number of missed sign-of-life counts). The model extrapolates the old frame. |
| Fanuc's feed rule for a block with rotary axes | `program.rs` | No primary source found. |
| Whether Festo's stepper currents are amplitudes or RMS | `festo/stepper_motors.meta.toml` | Festo's documents do not say; its own voltage constant and torque fit amplitudes, which is what the model takes. |
| What an S210 or a Motor Module loses at part load and at rest | `electrics::drive_losses` | Siemens' catalogue prints one loss, at the rated current, and the data sheet of the 6SL3210-5HE11-5UF0 none at the operating points of IEC 61800-9-2 (looked up on 25 December 2026; the operating instructions were not read). A named drive therefore counts with its rated loss whatever the load, in the energy too: 3 x 114 W on a D3 with its drives named, most of a light cycle's energy. |
| How loud a machine is | the app's sound | Frequencies come from speeds, teeth, pole pairs and the pulse frequency; the levels are estimates. |
| The text of ISO 13849-1:2023, the 2024 edition of ISO 13855, FEM 9.851 | `safety`, `performance`, `stacker-crane.toml` | Not at hand; taken from public articles and reprints, FEM from memory. |
| The 1FT7085-7WF7's data sheet (the measured dataset's motor) | `datasets/isw-ball-screw-axis` | Siemens' service did not answer on 17 November; the values rest on the repository's earlier fetch and an independent data sheet copy of the same motor size. |
| RAPID's `v_ori` in speeddata and KRL's `$VEL.ORI1` | `program.rs` | Not read; the config key `program.orientation_speed_rad_s` (500 °/s, ABB's default) is used for every move. |

## 2. Estimates in the shipped files

Every shipped machine is a generic machine: its proportions are made up unless a part is named from the
catalogue. Since 24 December 2026 every number of a shipped config says where it comes from (`[catalogue]`, `[cad]`,
`[derived]`, `[requirement]`, `[chosen]`, `[estimate]`) and a test refuses one that does not; about 4,600 marks in 126
files are `[estimate]`. The ones that matter most:

| What | Value | From |
| --- | --- | --- |
| Motors of the planar motor and the mover track, `stepper-axis` (a NEMA 23) and `induction-lift` | as in the files | No catalogue row fits; marked in the config comment. The other machines name catalogue motors since 26 December 2026. |
| Spatial cable robot's settling tolerance for turns | 2 mrad (0.28 mm at the platform's corners) | A requirement, not physics. The backlash floor is about 0.25 to 0.6 mrad; the default rule's 0.2 mrad cannot be held with this gearbox. |
| Cable mass per metre | 3 g/m (planar), 10 g/m (spatial) | Rope diameters 2 mm and 4 mm. |
| Stacker crane: masses, mast section, hoist belts, wheel adhesion 0.3 | `stacker-crane.toml` | Sized to the speeds of makers' miniload cranes; no maker's article. |
| Belt conveyor: DIN 22101's f 0.02 and C 4.5 at 8 m, lagging friction 0.35, belt 400 kN | `belt-conveyor.toml` | Typical values; C is far below the length DIN 22101 tabulates it for. |
| Hexapod and tripod leg parts (mass, centre, inertia) | rod 0.35 m bar, body 0.5 m bar, m l²/12 | Bar model of the actuator and tube sizes in the config. |
| H4 upper arm | carbon tube 60 × 2.5 mm, 100 GPa, with a hub 110 × 25 mm: 0.992 kg (1.4 kg until 24 December 2026); bending damping 2 % of critical; elbow twist inertia 2.9e-4 kg m² | The D3's tube scaled; no maker publishes one. |
| D4 tool gearbox output inertia | 1e-4 kg m² | Steel disc 50 × 15 mm (7.2e-5) plus the carrier's share. |
| Five-bar arm | carbon tube 60 × 2.5 mm and hub: 0.922 kg, centre 0.0607 m (1.2 kg and 0.2 m until 24 December 2026) | Tube 0.280 kg, aluminium disc 110 × 25 mm 0.642 kg. |
| Crane's gains: velocity gain 0.15 N m s/rad for bridge and trolley, integral time 0.1 s, position gain 10 1/s on all three drives | — | Chosen from measured sweeps so the loops are stable with the elastic drives on and off: the bridge's rotor drives 38 times its own inertia through the gearbox, and the old gain of 2.0 crossed at about 2.4 kHz on the rotor alone and ran away. In November 2026 the lowest phase margin across the bounds without friction was 45.7° (40.3° at a position gain of 15, 28° at 30). The rigid bridge loop now crosses at 4.5 Hz; settling is 0.57 mm (was 0.036) against a 50 mm limit. |
| Five-bar tool turn's velocity gain | 0.038 N m s/rad, Tn 20 ms, speed filter 1.2 ms | Chosen for the loop's margin: 71.1° and 17.7 dB as shipped, 5.00 dB across the play; 36.3° and 6.4 dB at the least over the bounds without friction. It follows to 4.2 Hz and is up to 0.91 mrad off in the dwell, of 5 allowed. 0.08 hammers across the play (`sim-cli margins`). |
| Linear delta belt | 1500 J/(kg K), 15 W/(m² K), 60 K allowed rise | Polyurethane with steel cords; a moving belt in still air. |
| Linear delta rod-joint offsets from the slide | 0 | The ball studs' standoff is not in the sources; given one, the guide moments are judged against Festo's ratings (shipped since 23 December, My and Mz at the lower end of the data sheet's 97 to 228 N m). |
| T-gantry beam | 1 % damping | A bolted structure. Stiffness, section and mass are item's profile 8 80x80 light since 24 December 2026; the EXCT-30's are worked out of Festo's outline and mass per metre. |
| Cam indexer's cam radius | 0.10 m | Gives a pressure angle of 35° at the fastest point (peak contact force +2.1 %). |
| Disc cam follower: roller width, contact damping, guide friction | 14 mm, 0.5, 5 N | A KR 30 track roller. |
| Crane: hook block, sling, gauge, wheelbase, wheel lateral stiffness, skew damping, floor friction, floor height | 15 kg, 1 m, 5.6 m, 2 m, 2e6 N/m, 5 %, 0.3, 0.5 m | A crane of this load class. Rope mass 0.126 kg/m is sourced (EN 12385-4 tables: 0.125 to 0.129 at 6 mm). |
| Gantries' yaw inertia including the belt's share | 2.657 and 1.339 kg m² | The belt loop taken symmetric about the bridge centre, as the files' spans have it since 21 November (strands of 1.0 and 0.7 m). |
| Rotary hexapod's clearance of rods to platform and base | 0.02 m | Rod radius plus the plate's half thickness. |
| Joint kit: the worm rotor's axis on the rotary table | along x | No layout given. |
| Pre-existing: tooth-jump factor, brake deflection and slip times, the efficiency fade's 0.5 W | `mech.rs`, configs | Never judged against a source; measure or mark. |

## 3. Rules somebody chose

| Rule | Where | What it costs or assumes |
| --- | --- | --- |
| Retuned velocity gain keeps the config's crossover over the rotor-side inertia; a linear motor by the whole moving mass | `catalog.rs` (`bounded_gain`, `retuned`) | Fitted on a sweep of 12 cases; knows inertias only. Motors with an inertia ratio above about 25 (EXCT-30, 360 candidates swept) get no stable gain and are rejected by the verdicts. The integral time and position gain did not follow the gain until the fix of 17 November (see section 8). |
| Iron loss: the shaft's drag is the printed gap k_t·I_N − M_N less the motor's friction; the winding's heat is the thermal split R(I0² − I_N²); both scale with (n/n_N)^1.5 | `drive.rs` | Backed by the printed efficiencies of 144 1FK7/1FT7 rows (the gap is a median 2.9 times the thermal split). The friction subtracted is the config's estimate. |
| The field-weakening d current uses the unsaturated back-EMF | `drive.rs` | With the saturated one braking beyond the curve ran away; costs 3.6 % torque at 380 rad/s on the test motor. |
| The current controller's back-EMF feedforward uses the cold magnets' flux; the winding's own back-EMF follows the magnet temperature | `drive.rs` (`current_control`) | A drive does not measure its rotor's temperature. With `effects.magnet_temperature` on, the current integrator makes up the difference (the flux change, about 0.1 % per kelvin, of the back-EMF). The field-weakening d current does use the warm flux: an idealised controller there. |
| Without `motor.stall_current_a` (and no printed S1 curve) no `motor-s1` verdict is given and the torque-speed chart draws no S1 line | `drive.rs` (`s1_torque`), `analysis/judge.rs`, `charts.rs` | The motor is then judged by its thermal model alone. |
| The loop measurement steps below 10 Hz, at the same spacing, until the loop gain exceeds 1, to 1 Hz at the lowest (`LOOP_FLOOR_HZ`) | `analysis/loops.rs` | The floor is chosen. The old 10 Hz floor hid a hoist loop crossing at about 8 Hz with 29° to 31° at the bounds. A test that asked every machine for 4 Hz of position-loop band now asks for the smaller of 4 Hz and 0.8·Kv/2π: the crane has 1.6 to 1.9 Hz. |
| Overmodulation carries the fundamental only (2√3/π three-phase, 4/π stepper bridges) | `drive.rs` | No harmonic loss. |
| S1 curve of a Siemens S210 motor: the vendor's graph, scaled to the printed table when within 4 %; beyond its last point the last torque | `catalog/siemens/s1_curves_s210.csv`, `drive.rs` | 74 curves as read, 14 scaled by 0.985 to 1.036, 8 motors keep the straight line. |
| A duty mix runs each duty in the order given, repeated; S1 and the thermal figure go through the motor's one node | `search.rs` | In the middle regime the order matters. Without `ratings.drive_overload_time_constant_s` the drive current of a mix is the time-weighted RMS. |
| Planner shares: 0.3 of the jerk for the binormal; ½ of the acceleration limit for a slerp's bend; 0.8 torque and tension reserve; 1 % of the speed kept back at least (`speed_kept_of`); 32 grid steps for the tops; interpolation allowance 0.0851·J·h (C2) or 2/3·J·h (Hermite) | `path/` | A torsioned corner runs 9 % slower than a planar one; the tension reserve costs 1.9 % (planar) and 5.6 % (spatial) of the cable robots' time-optimal cycle; a fitting range narrower than 1/32 of the span can be missed. |
| Friction is not counted as helping while braking | `path/motors.rs` | Conservative. |
| Fit statistics: `PER_AXIS_SPREAD` 0.05, `REPEATABILITY` 1e-3, the larger of two error estimates, a non-central window only when 10 times smoother | `identify.rs`, `trace.rs` | The row-wise error is conservative (about 8 times the seed scatter on the elastic arm). |
| Sweep fit: the stated error's exponent is measured over one whole probe step (a factor 1.1); S1 curve tolerance 2 % or half the last printed digit | `identify.rs`, `catalog/tools` | Half a step measured the sweep's resolution (0.23 where the T-gantry's belt mode moves as k^0.37). |
| Input shaper on a machine that changes (a payload gripped or let go): the delays go from the old to the new period along a quintic smoothstep, none changing faster than 0.1 of elapsed time (`SHAPER_RAMP_RATE`) | `control.rs` | The rate is chosen, not derived. During the ramp the shaper is tuned between the two resonances; a higher rate shortens that but lets the delayed copies run further off the plan's speed (now 0.9 to 1.1 of it). A period that follows the pose alone does not ramp. |
| An arm's rest-sag allowance (`rest_sag`): the largest sag over 5 places per axis in every combination, times 1.1 | `chain.rs` | Corners and centre alone missed the largest sag (3.75 mrad on the URDF arm against an allowance of 3.05; now 4.08). |
| Self-locking worm: Coulomb friction on both flanks; in the rigid model the overhauling flank takes the statically held torque (a Painlevé regularisation); stick below 1e-3 rad/s over 1 ms | `sim-netlist/src/worm.rs` | Rigid and elastic models agree at steady speed and differ in a transient: the elastic worm jams within milliseconds when a lowering load is left to stop. |
| Mesh friction of a gear with no back efficiency of its own gives 1/(2 − η) driven back, the loss factor η | `mech.rs` | About (1 − η)², 1 % at 0.9. |
| Behind a converter Dahl's law acts on the combined twist | `transmission.rs` | Only the small-amplitude stiffness and the sliding level are exact. |
| The linear delta's guide friction scales its bristles' stiffness and damping with the load, as its levels | `machine-delta-linear` | Needed for the friction and the acceleration to have a fixed point. |
| Guide load law `preload + |tilt|` | gantries | Has a corner at zero acceleration; preloaded carriages stay flat until the preload is exceeded. |
| Joints that turn on (crank, knife, cam disc, indexer driver) have no end stops unless the config gives them | `machine-crank-cam` | A limit switch that trips the drive is not modelled. |
| Cam follower: Palmgren's line contact, a constant Coulomb guide friction | `machine-crank-cam/src/disc.rs` | The contact ignores the curvatures (logarithmic). |
| Crane: the free rope's speed varies linearly along it; the shaper uses the double pendulum's lower root | `machine-overhead-crane` | The rope's mass in the shaper's frequency is ignored (about 0.05 %, an estimate). |
| Cable robot: the winch's spin axis horizontal and square to the winch direction | `machine-cable-robot` | No layout given. |
| A strain wave gear's rotor turns against its output; a rack's pinion rides above the fixed rack; an idler's positive speed follows its section's first pulley | joint kit, `sim-netlist` | Conventions for the frame's reaction. |
| The cylinder check refuses every rotary axis that carries the cylinder | `pneumatic.rs` | Conservative. |
| Modes shown at 5 evenly spaced poses of a run; a refused start push keeps the last start | `sim-app` | The tool is then up to one sag off, on the envelope only. |
| A machine-file table's reach box | `sim-netlist` | Conservative: a pose outside it may be reachable. |
| The DC-link account switches to 257 passes after 131,072 stretches | `analysis/tally.rs` | Error at most 1/512 of the link's room. |
| The torque-band monitor expects the model's own friction state | `control.rs` | An idealised observer; a real controller would drive the same model from measured speeds. |
| OPC UA tests read the end of a path 1 s after it; timing tests assert the pacing's books, not wall time | `sim-opcua/tests` | — |

## 4. What the models still leave out

What each result leaves out because its switch is off is named with the result itself, with its size where it can be
worked out (`sim-cli analyze`, `verdicts`; since 24 December 2026). Sizes here are measured by a run where it says so, otherwise worked out by hand.

| Left out | Machine | Size |
| --- | --- | --- |
| The sag model is a shallow parabola | cable robots | 8.7e-5 to 1.7e-4 N from the exact catenary (measured). The exact catenary is not worth its cost: a Newton solve with sinh/asinh per cable and evaluation, likely above 10 % of a cycle, for 1e-4 N (judged 25 November). |
| An obstacle does not rub: its push is square to the face it touches, without friction along it. Since 23 December the push acts at the part that touches on every machine (`every_part_is_pushed_at_its_own_speed`), and a compliant base is two-way wherever an obstacle can push | obstacle contact | A sliding contact's force along the face, up to some 0.1 to 0.3 of the push, is left out. Contact needs a load above c·h/2.79 (about 56 g) to stay stable. |
| Waves along a belt conveyor's belt, its tracking and flexing beyond C | belt conveyor | Not sized; the shipped belt is short (8 m). |
| Force ripple over the tiles' seams, single coils' currents, the drives' voltage over the height, several movers | planar motor | Not sized; no maker publishes the coils. |
| Bending across the aisle, the mast's second shape, the belts' pull on the mast's top, the top guide's play | stacker crane | Not sized. |
| The time-optimal search slows a cycle whose gearing's life binds by lowering the whole torque, not only its peaks, which cost the life most | stacker crane, gearing of the travel | 12.46 s against 11.78 s within the axis limits (27 December 2026). A peak torque per gearbox as a further knob would close it. |
| Buckling beyond single members (a frame's sway) and an imperfection measured on the part | `sim-cli strength` | Members buckle by the curves of EN 1993-1-1 and EN 1999-1-1, whose imperfection is the standard's. |

Fixed since (22 November), each was a row of the table above:
- Joint kit, the bend-mode overestimate (1.2 to 2.6 % with tip masses, measured now up to 15.7 % with a tip inertia):
  one-way each bend is a Ritz pair over the static shapes under a tip force and a tip moment (w = a ξ² + b ξ³, turned
  into the pair's modes at zero joints), its lowest frequency within 0.48 % of the exact beam over tip masses 0 to 3 m
  and tip inertias 0 to 0.3 m L² (+0.475 % bare, at most +0.11 % loaded), the sag under a tip load or the link's weight
  exact (`the_bend_modes_lowest_is_the_exact_beams_over_tip_masses_and_inertias`,
  `a_level_link_sags_under_its_weight_as_a_cantilever_does`). The brief's pair (the exact mode with the static shape)
  would stand 1.4 to 3.9 % high with a tip inertia. Two-way since
  23 December: the second shape follows the first (`Arm::lean`, an improved reduced system without a state of its own),
  at most +0.475 % for one link, +0.143 % for two against both beams' exact boundary conditions
  (`two_bending_links_ring_as_the_exact_beams_at_every_elbow`), the fastest rate of the arm at rest 8.0e4 1/s of the
  1.78e5 a 15.6 µs step holds.
- Joint kit, the forearm rocking on its parallelogram rod's spring as a motion of its own (`effects.bar_rocking`, off
  as shipped; `arm.bars_axial_damping_n_s_m`): a passive joint whose column is the carried motor joint's, the crank
  turning with the motor joint alone; the two-mass modes by hand to 1e-6, the rest sag by hand to 1e-6, energy and loss
  budget (`the_rocking_forearm_rings_as_the_two_masses_by_hand`, `the_palletisers_forearm_sags_on_its_rod_by_hand`,
  `the_rocking_forearm_keeps_the_energy`). Since 25 November also in the tool pose, the trains and an arm's held modes
  with the rod's damping (`the_rocking_forearm_moves_the_tool_pose`,
  `an_arms_held_modes_and_trains_take_the_rocking_forearm_free`).
- Joint kit, a four-bar on bending links (refused before): its pins move with the mode, its bars turn by the loop's
  Jacobian at the deflected pins; the parallelogram limit gives the parallel bars' modes to 1e-9, energy with the bend
  acting back (`a_four_bar_on_a_bending_link_has_the_parallelograms_modes_in_its_limit`). A loop at a dead point at
  zero joints (where the modes' masses are taken) is refused with bending.
- Joint kit, loops other than the parallelogram: a planar four-bar of unequal links (`arm.four_bar_*`), its point
  from the loop's closure and its bars' rates from the loop's Jacobian; mass matrix by hand to 1e-7 at two poses and
  energy (`a_four_bar_of_unequal_links_closes_and_carries_its_bars_mass_by_hand`).
- Cable robots, the weight's mass against the first moment's (the row said rho L against rho l): a wrong reading, both
  take rho l (the elastic weight on the free length, a state; rigid l = L); now held to rounding, V + g . c the same at
  two states with other free lengths to 1e-12 (`the_cables_run_along_with_the_drums`).
- Joint kit, a parallelogram rod's own stiffness: not in series with the link's bend (the forearm, pinned at the tip,
  is turned by the rod alone, which the bend does not stretch to first order) but with the gearbox of the joint the
  rod carries, k c^2 (`effects.bar_elasticity`, off as shipped; `arm.bars_axial_stiffness_n_m`, `bars_carries`):
  the palletiser's motor 3 train 0.9948 times as high (`the_parallelogram_rod_stretches_in_series_with_motor_threes_gearbox`).
- Cable robots, the run from the drum to the pulley and the cables in the frame's momentum (with
  `effects.cable_inertia`, off as shipped): the drums' places as config keys (`frame.run_lengths_m`, [estimate]
  0.15 m along each winch's direction, replacing `winch.drop_m`); the run's mass runs at the drum's speed (spatial
  0.4944 -> 0.4959 kg at the cable), the lift from drum to pulley follows from the place, and the frame carries the
  cables' mass (planar +0.0618 kg), first moment and momentum, against a hand sum to 1e-9 and testkit's momentum
  and weight checks, rigid and elastic (`the_cables_run_along_with_the_drums`). Left: the row above.
- The crane's hook block against the payload: its sides (the top's contact on d_x, d_y: resting row, plastic landing
  at the common momentum's speed, booked), a payload set down on the floor and let go staying as a box the hook
  block rests on until the next pick (it dropped through), the rigid rope's landing tested; found on the way: a
  rigid rope coming taut dragged the standing payload up with the hook block by the span (2 mm), and a set-down on a
  slack rope placed the hook block at the rope's end (28 J made). Tests: `the_hook_block_meets_the_payloads_sides`,
  `a_hook_block_on_the_payload_stays_on_it_when_the_payload_is_let_go`,
  `a_hook_block_on_the_rigid_rope_lands_on_the_payload_and_lifts_off_alone`,
  `a_hook_block_inside_the_payload_at_a_pick_is_neither_pushed_out_nor_held`. Since 25 November: a pick at the grip with the hook block
  inside the payload is refused (`Sim::pick_refused`); the hook block rubs along the payload's faces
  (`crane.hook_block_friction_coefficient`); a payload let go is a free body that falls, lands and rests on the floor
  or on or under the hook block's faces, its energy in the machine's books, picked again where it lies
  (`a_payload_let_go_in_the_air_falls_to_the_floor`, `the_hook_block_rubs_along_the_payloads_top`,
  `the_energy_closes_through_pick_release_fall_rest_hook_block_on_top_and_re_pick`). A pick out of the sling's
  reach is refused too (`error-pick-out-of-sling-reach`): in the config where the hook block would hang higher over the
  floor than the sling is long, at the grip where the payload let go lies within the sling's circle but out of its reach.
- The rotors' gyroscopic coupling with the legs' swing. Hexapod: in the equations (`effects.rotor_gyroscopic`, off
  as shipped, kept off on 28 November 2026: its 0.08 % on the peak torques is far inside the estimates' bounds, so it
  stays a switch for the frame's reaction; on, the platform no longer misses the moment the frame's reaction had): the leg passes h u' (h = J i q')
  to the platform as a couple, F = h (u x u') / L at its joint, no work; to 1e-7 against the rate of the rotors'
  momentum in `frame_momentum` (0.030 N, 1.3e-3 N m at the test's twist), the bias -J^-T of it
  (`the_rotors_turning_with_their_legs_push_the_platform_as_their_momentum_turns`, fails with the term out of the
  dynamics; J i = 0.185583 N m s per m/s, the chain's own h on a rigid state; at home moving along x at 0.1 m/s leg 1
  gives its rotor 1.410e-3 N m by hand, about a tenth of the 0.015 N m estimated; the energy holds with it on); on,
  the default cycle's peak torques +0.078 % (motor 2) and -0.067 % (motor 4), the rest under 0.04 %. h takes the
  rotor's speed as i q'. Tripod: none to add (premise): the leg swings in its plane, the
  moment lies square to the trunnion's axis and its bearing carries it; passed to the platform it would be a force
  along e_i, a constraint force (`the_rotors_turning_with_their_legs_do_not_push_the_platform`). Rotary hexapod:
  none (premise): its rotors turn about the base's fixed crank axes, their momentum never turns. The rods' faces
  against platform and base, read as the rods' bodies touching the plates: no plate or joint housing in the configs,
  so not modelled; sized by a run over the hexapod's box (5^6 poses): the steepest leg 41.4 degrees from the base's
  normal and 47.0 from the platform's, the joint-angle refusal (40 degrees) keeps accepted poses at least 50 degrees
  from either face.
- `mode_shape` of the five-bar (parallel SCARA; it had none, the app showed no mode): the lowest plane mode's
  eigenvector of (K - lambda M) v = 0, the rotors held, scaled to 1 m of the plate along x. Tested against the
  linearised machine: moved by 1e-7 times the shape, both arms accelerate by -w^2 times it to 1e-5
  (`the_mode_shape_is_the_linearised_machines_eigenvector`, at two poses).
- The T-gantry belt's angular momentum about y, crate against file (1.29e-3 N m s over the default cycle, held by
  a bound): the crate now takes each run between the wheels' tangent points as the file draws them (carriage idlers
  0.032 m above and below and 0.042 m to the sides; since 24 December the bottom idler 0.65 m under Z's point and the
  clamp 0.15 m over it, where the runs' lengths have them; `TGantry::runs`), and neither counts the belt lumped on each motor pulley as spin (energy at pulley speed, no
  momentum of its own). Crate and file now agree to 1.1e-16 N m s over the run, the test at 1e-12
  (`the_t_gantry_file_has_its_crates_angular_momentum`, `the_belt_angular_momentum_is_the_sum_over_its_runs`).
  On the beam's mode the tilting runs now meet the carriage at its idlers too (xc -/+ d): the (2/3) mu d (sx - 2 x) w'
  (2.8e-3 N m s per m/s at x = 0) that test held is gone, equal to 1e-12
  (`the_t_gantry_files_tilting_runs_turn_with_the_beam_as_the_crates`). The dynamics are unchanged (momentum only).
- Run files recorded before the signal `setpoint_age` (`sim-components/src/charts.rs`): the age is worked out from
  the run's own timing (`charts::setpoint_age_of`: the profile cycle from the setpoints' changes, the ticks at its
  multiples of the simulation's time), within 1e-13 s of the recorded column on the T-gantry sampled every 1 and every
  0.25 ms; the tool error without the column is the one with it (peak 0.082 mm over the cycle's first second, 0.446 mm
  as held). Cannot be read back: a file sampled at or above its profile cycle does not hold the cycle (every sample
  changes, so the changes' common divisor is the sample period); only the `setpoint_age` column does. No code in the repository reads such files back; the function serves `charts::tool_error` on
  any columns.
- The stepper's detent while disabled (`stepper.rs`, `drive.rs`, `control.rs`): the magnets' detent acts with the
  drive disabled too, and its potential is never stored: its work is the shaft's and the magnets' share is booked as
  the step's change of U (`Drive::detent_moved`, the row "emf"). On the stepper axis without its losses, moved,
  disabled 50 ms and enabled again, the books are open by 2.3e-6 J (2.1e-6 J with the detent off), against 9.8e-5 J
  before (`the_steppers_detent_neither_appears_nor_vanishes_at_a_disable_or_an_enable`). After a trip's pulse stop
  too since 6e9510c3 (`a_tripped_stepper_coasts_on_its_detent_while_the_others_ramp`).
- The arm tube's single mode (D3, D4, H4 with `arm_tube_inertia`): sized against the exact Euler-Bernoulli cantilever
  with the elbow at its tip (`beam::cantilever_first_frequency`), the first exact mode's shape with the static
  stiffness read the modes 0.82 to 0.98 % low and the sag under the arm's own weight 2.1 to 2.3 % high. The tube now
  takes the static deflection shape, consistent with 3 E I / L (Rayleigh): modes +0.15 to +0.25 % (from above), the
  sag exact (`the_tubes_mode_and_sag_are_the_exact_cantilevers`). The switch is off as shipped; the D3's cycle with
  bending arms and the tube reads the same tracking (2.32 mm) and dwell (0.235 mm) errors.
- Belt-to-pulley heat conduction (linear delta): modelled in the belt's node, `effects.belt_pulley_conduction` (on
  as shipped; it moves no figure while `part_heating` is off): 2 pi r w k / (t / 2) through the half wrap on each of
  the two pulleys, 0.2316 W/K beside the air's 1.0422 W/K (22 %), R 0.960 -> 0.785 K/W
  (`a_belt_gives_heat_to_its_pulleys_through_the_wrap`). Left: the pulleys held at the air's temperature, the
  contact resistance; `belt.thickness_m` and `thermal_conductivity_w_m_k` are estimates.
- Cable robots: the cables' own inertia along them (`effects.cable_inertia`, off as shipped: it moves the figures):
  the whole of the drum's capacity, rho x 5 m, runs at the drum's speed, a mass at the cable beside J / r^2 (0.05 beside
  0.444 kg spatial), in the equations, feedforward, energy and the frame's momentum (`the_cables_run_along_with_the_drums`);
  on, the spatial cycle's peak torque 2.4541 -> 2.4578 N m, the tracking error unchanged. The sag's weight changing
  with the pose: modelled (`sag_pull`, always with the sag): 1.9e-5 N on the planar test pose, up to 3.6e-3 N on a
  cable hanging nearly slack, far above the at-rest tensions' 1e-11 N (`the_sagging_cables_pull_is_the_gradient_of_their_energy`,
  1.2e-9 N against 1.9e-5 N before). The lift from drum to pulley: modelled with the new `winch.drop_m` (since replaced by `frame.run_lengths_m`; 0 as shipped,
  the frame's data do not give it), sized by a run above. Left: the row above. Since then: the sag's pull from its
  gradient in closed form (the spatial run 6.5 s, 9.4 s by differences), and the spans' swing across themselves under
  `cable_inertia` (rho l_f / 3 at the anchor with its velocity terms; the spatial tracking error 0.2045 -> 0.2055 mm
  with the switch on).
- Joint kit: the palletiser's rod and crank as shipped bars ([estimate] 8 and 6 kg; 0.2023 N m off motor 3 by hand,
  the turret's held mode 8.30 -> 8.21 Hz), and bending links carrying parallelogram bars (refused before): a bar holds
  the turn of the bodies beyond a bent link it spans, in the joints' plane; the palletiser's upper arm by hand
  53.626 Hz, the exact beam 52.980 Hz, 35.17 Hz without the bars. Left: the row above.

## 5. The 36 `shortcut:` comments still in the code

`git grep -n "shortcut:" -- crates catalog/tools tools` lists them (32 in the Rust crates, 4 in Python); the
[model reference](../model-reference.md#known-shortcuts) has each with when to upgrade.

- **Need data (section 1):** standstill values, base-load current, adapter plates (`catalog.rs`, `catalog/mechanics.rs`);
  the S3 line (`charts.rs`); the rotor's temperature (`drive.rs`); the bearing factor below κ 0.1 (`analysis/life.rs`); a
  self-compensating shock absorber's force over its stroke (`mech.rs`).
- **Limits of the fixed-step solver:** bristles faster than the step (`mech.rs`); the last 0.5 % of the pneumatic flow
  law (`pneumatic.rs`); the last 0.1 % of a conveyor drum's grip (`conveyor.rs`); the speed curve's sweeps to 1e-7
  (`path/by_motors.rs`); a chain's drag on an axis without a guide below 1 cm/s (`sim-netlist`).
- **Small, conservative or without effect on a figure:** the thermal image after it tripped (`analysis/tally.rs`, the
  verdict fails anyway); the swing joints' unit inertia without a payload and the planar mover's one landing tilt
  (`machine-joint-kit`); a balancer spring's rate in the held modes (`chain.rs`) and a counterweight's frame momentum
  (`sim-core/src/balance.rs`); a torn belt section's mass (`machine-t-gantry`); a tall part's own inertia (`gripper.rs`);
  the shared cycle times and DC link of per-motor parts (`catalog.rs`); neighbours in a line looked at every 5 ms
  (`line.rs`); an axis of no range in the router (`route.rs`).
- **App, memory and tooling:** three display heuristics and an untried schematic node (`sim-app`); what a liquid felt kept
  per millisecond (`liquid.rs`); 20,000 edges in a drawing (`dxf.rs`); bold text widths (`report.rs`); a machine file's
  text kept for the life of the process and no loss-free configs for the suite (`sim-netlist`); the GIL and a hand-kept
  summary (`sim-py`); the PDF reader, the Onshape helper and the validation dashboard.

## 6. New effects and their switches

Effects that add states are behind a switch. Those of the table are off in every shipped file (checked on 25 December
2026). "Fit" means the reviewer verified the model by hand values and runs and found it ready to switch on.

On in the shipped files since 24 December 2026: the gearboxes' drag (`gearbox_drag`) and lost motion
(`gearbox_lost_motion`), the motor shaft's breaking away (`motor_stiction`), the gantries' beam sag (`beam_sag`), the
parallel SCARA's and deltas' forearms as rods (`forearm_inertia`, the linear delta's `rod_inertia`) and whole base steps
where the error allows them (`sim.step_tolerance`). Lost motion and drag stay off where a file has no gearbox or no
figure for it, and lost motion in the crank and cam family. On in one or a few files only: `gripper_dynamics` (gripper
portal), `shaft_torsion` and `telescope_friction` (D4), `input_shaping` (EXCT-30, stacker crane),
`gearbox_stiffness_curve` (strain wave gears), `shared_dc_link` (planar motor, mover track).

| Switch | Machine | State |
| --- | --- | --- |
| `effects.tool_gearbox_body` | D4 | Fit (tool mode 41.07 Hz, a second overdamped motion). |
| `effects.arm_bending`, `effects.arm_tube_inertia` | H4 (and the corrected tube model on the D3) | Fit; gearbox modes 1800 to 1812 Hz at the centre with the tube on (`sim-cli modes delta-h4 --set effects.arm_tube_inertia=true --set effects.arm_bending=true`, 25 December 2026, with the arm as tube and hub; 899 to 919 Hz with the heavier arm before). |
| `effects.table_twist` | cam and Geneva indexers | Fit. |
| `effects.follower_lift_off` | disc cam | Fit; adds 5 N of guide friction that the model without it does not have. |
| `effects.beam_vertical_mode` | T-gantry, its machine file | Fit; the beam's damping is an estimate. Since 21 November the belt rides on it in the crate and the file (58.776 Hz in the middle). |
| `effects.belt_run_offset` | T-gantry and its machine file (`machine.lean`'s `belt_offset_m`) | Verified by its hand test, energy and budget (21 November); off: it lowers the lean's mode by some 6 % (18.75 to 17.55 Hz at x = 0.9, z = 0.05 m), so the shipped shaper tunings and the tests with recorded lean modes would move. The offset `tool_flex.belt_offset_m` is an estimate. |
| `effects.rope_mass`, `effects.hook_block`, `effects.joint_elasticity`, `effects.bridge_skew`, `effects.floor_contact` | crane | Verified by their own tests. `effects.joint_elasticity` is fit to switch on since the gains of section 2 (least over the cycle's poses, 25 December 2026: bridge 48.2° and 9.0 dB, trolley 47.5° and 9.2 dB, hoist 78.0° and 19.5 dB), and its cycle verdicts match the rigid ones. |
| `drive.overmodulation` | every drive | Off; verified. |
| `effects.rotor_gyroscopic` | hexapod | Verified by its hand test against the frame's momentum (22 November); off as shipped: on, the default cycle's peak torques move by up to 0.078 % (motor 2). |
| `effects.bar_elasticity` | palletiser (joint kit) | Verified by its hand test (22 November); off as shipped: motor 3's train -0.52 %. The rod's stiffness is an estimate. |
| `effects.cable_inertia` | cable robots | Verified by its hand tests, energy and power (22 November); along-motion and swing; off: it moves the cycles' figures (spatial peak torque +0.09 %, tracking 0.2045 -> 0.2055 mm) and doubles the spatial run's time. |

Always on since November 2026 (they changed shipped figures): the legs' bodies on the hexapod and
tripod; cable weight and sag; the elastic Z screw and tool turn of the five-bar and the wafer handler's
lift; the linear delta's friction load with the acceleration; the pressure angle in the cam indexer; the
indexer's ring on the table's own inertia; the rectifier's loss in the supply energy (about +2 % energy
per cycle with a DC link); the shaft drag from the iron loss on three machines; printed S1 curves for
named S210 motors; back-drive efficiency of screws and of the table's worm; gravity in the guides'
commanded acceleration.

## 7. The catalogue against the vendors' documents

- **New on 24 December 2026, each read by its script and checked by the catalogue's own rules, not by a second reader:**
  linear encoders of HEIDENHAIN (15 rows) and Renishaw (6), cable chains of igus (1387), shock absorbers of ACE (40),
  screw bearings of SKF (46), wire ropes (Certex, EN 12385-4, 87), Siemens' dynamic braking table of the 1FK7 (40).
  `siemens/winding_derived.csv` (66 rows) is worked out, not printed: the method gives the resistance of 40 motors 1FK7
  that have it printed, and a printed torque curve, within -9 and +17 %.
- **HIWIN's ball screws** carry since 24 December 2026 the preload at which their stiffness is printed.
- **Checked row by row against the PDF, none wrong:** Bahr 23 rows, Festo DSBC 7, Harmonic Drive SHG
  44, Rexroth CKR 11, Siemens S210 8 (shaft height 40). The Rexroth extraction script reproduces the
  CSV from the vendor's PDF.
- **Checked against the vendor's current PDF on 2026-12-22, none wrong (catalogue round of 1.2.0):**
  Apex AF 243 and PEII 368 rows, Neugart PLE 108, PLN 75 and PLFE 64, WITTENSTEIN SP+ 304 and TP+ 351.
  The extraction scripts were run again on the files the sources' urls serve today (editions unchanged:
  Apex 2025-02 and 2025-06, Neugart 05.2026, WITTENSTEIN files of 2025-11-26 and 2026-05-29) and give
  every cell of the shipped tables; every printed value was also found in the text. Only the PDF's text
  layer was compared (no page images), so a column shift that keeps the value count would pass. Each
  table's notes name this.
- **Harmonic Drive CSF / CSG: not checked against TI-26108** (harmonicdrive.net serves only a "Website
  Update" page, every document URL answers 404 on 2026-12-22 and again on 2026-12-23). Cross-checked against Harmonic Drive
  SE's "Harmonic Drive Gears" (EN, 1053522, 2025-09), CSG-2A/HFUC-2A tables: all 44 CSG rows agree in
  torques, speeds, inertia, mass and stiffness; of the CSF rows 29 have an HFUC counterpart (agree) and
  the stiffness of all 73 agrees; the torques of the other 44 CSF rows stay unchecked. One disagreement
  between the two documents: hysteresis loss at ratio 50 (2 arcmin here, "< 1.0" in the SE table; 7 CSG
  and 13 CSF rows), unresolved until TI-26108 is back.
- **Checked on 22 December 2026 against the vendor's PDF by a second reader, none wrong:** Gates 46 rows
  (catalog 20166, 2025), Megadyne 43 belt rows and 126 tooth-load rows (MEGALINEAR 02.2026), HIWIN 203
  ball screws, 4 mountings and 22 guide carriages (S99TE22-2009, G99TE24-2410; the page numbers in the metadata were
  one too high and are corrected), Festo EGC-TB 5 and ELGA-TB 16 rows (2026/06, 2026/02). The EGC's
  merged cells (speed, repeatability) were looked at on the rendered page 11.
- **Not checkable at the moment:** THK (59 rows): tech.thk.com answers 503 (maintenance; on 2026-12-23 a
  time-out or 503) and the full catalogue
  on www.thk.com needs a login; the rows come from the script alone.
- **Motors and drives checked on 22 December 2026 against the vendors' own documents** (each file's
  `notes` say which edition and what; the extraction scripts were run on fresh text and reproduce the
  files): Beckhoff AM8000 300 rows and its 10 shafts (rendered drawings), AL8000 30, AX5000 16, AX8000 12; B&R 8LS 109, ACOPOS P3 34; Lenze
  MCS 54, m850 15, i950 18; Mitsubishi J5 motors 57, amplifiers 44; SEW CMP 57, MOVIDRIVE 30, CMP
  shafts 7; Yaskawa Sigma-7 motors 37, SERVOPACKs 25, shafts 22; Rexroth ctrlX 59. Found wrong and
  corrected: the paired SERVOPACK of the SGM7A-10D (400 V) was SGD7S-3R5D, the catalogue says
  SGD7S-5R4D; four SGD7S minimum external resistances (210D, 260D: 18 ohm; 280D, 370D: 14.25 ohm) were
  empty; both seen on the rendered pages 9 and 109. Nothing else differed.
- **Not checked, document not obtainable:** Kollmorgen AKM, AKM2G and AKD (kollmorgen.com answers
  with a Cloudflare bot check, again on 2026-12-23), Rexroth MS2N (the manual R911347583 is behind a
  Rexroth sign-in, again on 2026-12-23). Of the MS2N the public product information (ctrlX DRIVE MS2N, EN,
  05.2021) gives ranges per frame size: the standstill torques of our 155 rows lie in them, but for the
  newer length A0 of the MS2N03; its maximum torques are about 9 % above ours throughout, a difference
  between the 2021 and the 2026 edition that only the manual could settle.
- **New on 23 December 2026, each compared with the text of its PDF a second time:** Festo EMMT-ST and
  EMMS-ST stepper motors 14 rows with 7 torque curves, vacuum cups 53, ejectors 16, valves 35; mayr
  ROBA-ES and ROBA-DS couplings 52, ROBA-stop brakes 22; Neugart PK1 pinions 28 and racks 16; Schaeffler
  deep groove ball bearings 302; iwis roller chains 47; Siemens 1LE1003 induction motors 49. Misprints
  that were found are kept and named in the tables' notes. Not used because their sites refuse
  automated reading or have no edition of their own: Beckhoff, SMC, Kollmorgen (403), Nanotec (404),
  Oriental Motor (a price list only), KTR ROTEX GS (a copy without an edition).
- **Known disagreement inside Siemens' documents:** catalogue D 21.4 prints 5 pole pairs for all
  sixteen 1FT7 High Dynamic motors; the per-motor data sheets say 8 poles (6 for the smaller sizes).
  The catalogue code takes the data sheet's.
- **Harmonic Drive efficiency:** read off the vendor's graphs (0.699 to 0.800), about 1 point of
  reading error.
- **The shipped motor blocks** are tested against their catalogue rows (`shipped_motor_blocks_have_their_catalogue_motors_values`).

## 8. Verification state

- **The round for 1.2.1** (24 and 25 December 2026): each package ran its own crates' tests; the ones red on the merged
  state were settled one by one. The slow tests (`--profile full`, label `full-tests`) have not run as a whole on it, nor
  has "Packages". Before the release both must.
- **Verdicts of every shipped file on it** (25 December 2026, 79 runs of `sim-cli verdicts`): all pass but the crane, whose
  residual sway (0.339 m against 0.05 m) is what it ships to show without input shaping.
- **No platform without a runner** is tested: GitHub does not always give one, the run then names it. The macOS programs
  run on GitHub's runner only, the macOS FMU nowhere.
- **Mutation runs** (`mutants.yml`) are made by hand for the files named; no run covers the whole workspace.

The state of November 2026:

- The audit's fixes: one full run of the suite on 17 November (2,265 tests; 2,255 passed at once, the
  other ten fixed or passing alone), plus format, clippy, doc tests, the web view's and the Python
  package's tests and the catalogue checks.
- The modelled effects: written by implementers who ran nothing, then reviewed item by item by
  reviewers who redid the derivations and ran each group's tests. The reviews found and corrected,
  among others: the iron loss's definition, the cable's sag law, the belt runs' geometric stiffness,
  the rope's kinetic energy, the parallelogram bars, the duty mix's thermal model, a transposed matrix
  in the machine files' lowest mode (existing code: the five-axis file's resonance was 71.3 Hz, is
  43.6 Hz), the D3's tube inertia (existing code: gearbox modes about 40 % low), a config helper that
  silently dropped all but its first line.
- The final full run after all of this (17 November): 2,493 tests; 2,472 passed at first, 18 failed
  and 3 timed out. After the fixes a second full run: 2,488 passed, 2 failed, 3 timed out (the app's
  optimiser test on three machines, which passes alone in under five minutes). The two failures were
  the input shaper's and were closed afterwards by reading the plan itself between cycles and by the
  ramp of section 3; their fix ran the shaper's tests of every machine (40 of 40) and the shared
  components' tests (394 of 394), not the whole suite again. Format, clippy, doc tests, the web
  view's and the Python package's tests and the catalogue checks pass.
- What the final run corrected in the models: thermal values not passed on through the base mount
  (the linear delta on a base lost its belts' thermal resistance); the tool turn's gain of the
  five-bar (section 2); the arm's sag allowance and the sweep fit's error (section 3). The measured
  ball screw comparison moved in one figure: the constant-speed run's worst sample is 3.62 N m (was
  3.65) since the screw is driven back at its own efficiency (0.98963 against 0.98972 forward); the
  S-profile RMS stays 0.368 N m. Since the damping in series it is 3.65 N m again (section 10).
- The synthetic belt dataset was recorded by an older model (its stiffness fitted as 1.027 ± 0.006
  of the config's) and was regenerated; a test now checks a fresh trace fits its own config.

## 9. Documents: what was regenerated and what was not

Regenerated on 17 November from runs on the merged build, or checked against the code:

- `docs/config-reference.md`: every key the program reads (about 105 keys added; the defaults of
  field weakening, iron loss and resistor heating corrected).
- `docs/model-reference.md`: the whole file; every machine has a section; the "Known shortcuts" table
  lists the 26 `shortcut:` comments; five verdicts that were missing are in the verdict table.
- `docs/fmi.md`: output counts and a fresh check log of all five FMUs.
- `docs/user-guide.md` and `docs/de/benutzerhandbuch.md`: every section except the blocks below.

Re-run on 21 November 2026 on the build of main 59a2aff7 (after the screw and rack damping in series and
sourced, the screw stiffness that follows the nut, the T-gantry's belt runs' weight, the XYZ portal's Z belt loop,
the planner's train allowance and exact run join, the retuned tripod and wafer Z gains, the crane's slack sling):

- `docs/user-guide.md` and `docs/de/benutzerhandbuch.md`: every `$ sim-cli` block and the figures
  quoted from them, among them those the list of 17 November left out: the clearance (2.344 s, 2.228 s
  nominal) and box (3.052 s) optimiser runs, the EXCT-30 optimiser and its pareto front, the worst
  corner (3101 cycles), Morris, Sobol', the duty mix (on a reconstructed `exct-30-empty.toml`:
  `exct-30.toml` with `effects.payload = false`), the swing fit (`swing.csv` rebuilt from the guide's
  description reproduces the printed fit to the last digit), the band count (139 cycles, 69 bounded
  values), the tripod's and hexapod's margins and gains, the thermal-feedback figures, the EXCT-30's
  worst-corner optimiser (8 steps back to 2.048 s, 5371 corner runs) and its result at the worst
  corner (settling 0.24 mm, belt 33 N), the D3's and D2's worst corners (they pass now: 0.37 and
  0.496 mm), the linear delta's and the EXCT-30's margins across the bounds.
- `docs/overview.md`, `docs/mcp.md`: every block.
- `docs/validation.md`: the friction feedforward table, all rows and machine files; the EXCT-30 worst
  corner; the wafer, tool-space and tripod rows.
- `docs/model-reference.md`: the base table's T-gantry, screw, rack, parallel SCARA and hexapod rows;
  the robust optimiser; the warm-start rises; the energy budget's tolerance; the wafer column's and the
  parallel SCARA stroke's modes (at the nut); the corner path's motor speeds.
- `docs/config-reference.md`: the tripod's, hexapod's and EXCT-30's margins (the T-gantry's unchanged);
  the linear delta's integral time (0.012 s, as the config has it, not 0.02 s).
- `docs/machine-files.md`, `docs/mechanisms.md` and their German twins: the H-bot block, the rack
  gantry's and dual gantry's figures, the yaw path errors, the wafer lift's screw, the crane's cycle,
  the arm's rest offset; and the claims the program contradicted (a screw's stiffness at the softest
  place, the parallel SCARA's rigid stroke and turn, the crane's failing warm start).

Not re-run on 21 November 2026 (the figures stand as dated in the text):

- The T-gantry's `optimise --worst` (some 5000 corner runs, over an hour on 4 threads) and `--robust`
  in the guides; the two-box height profile (4.72 s against 3.87 s, a test's figures).
- The D3's Morris figures (36 values, 370 cycles; the D3 is unchanged by the changes above).
- The base table's rows other than the five above (17 November).
- Done (21 November): `docs/machine-files.md`'s dual gantry yaw mode (155.0 and 149.5 Hz with J raised to 20 kg m²).
  The file machine had no `Machine::modes`: the trait's default gave `resonance_hz`, the lowest mode alone, with
  damping 0, so `sim-cli modes` showed the Y belt (96.4 Hz in the middle, 124.5 at y = 0.8) and, with J = 20, the yaw
  only where it was lowest (151.7 Hz at y = 0, coupled with X). The 155.0 Hz was the test's, which also stiffened the
  belt (EA 5e8) to make the yaw the lowest; the 149.5 Hz was not reproduced. Now every mode with its damping: as
  shipped the belt 96.40 Hz (0.033), X 262.95 Hz (0.088) and the yaw 425.37 Hz (0.144) in the middle, at y = 0.8 the
  belt 124.45 Hz and X with the yaw 256.12 and 395.01 Hz (since its Y belt is a loop, below: 82.21 Hz (0.039), 262.34 and
  425.37 Hz; 71.56, 255.60 and 394.83 Hz); with J = 20 the yaw 155.04 Hz in the middle, 151.65 Hz at an
  end (`the_dual_gantry_reports_its_yaw_among_its_modes_by_hand`, a hand 2x2 of x and the yaw; the T-gantry file's modes
  and damping its crate's to 1e-9).
- `docs/web.md`: the CoreXY path's sizing check (1.661 s, 14 November) names no path, and none of twenty lines and arcs
  tried on the build of that day gives it. The page now names one, the page's default path moved into the CoreXY's
  range, with its figures of 21 November 2026 (1.748 s within the axis limits, 1.641 s time-optimal, every check
  passing; `sim-cli analyze`, which the page's sizing check equals); the 1.661 s stays as the session's, its path unknown.
- The T-gantry budget named in the list of 17 November: no such table is in `docs/validation.md`.

Re-run on 26 and 28 November 2026 on the branch that finished the audit (stops on every machine, two-way bending's
static coordinate, the crane's free payload, the T-gantry's push on its coordinates, the retuned six-axis arm, arm on a
track and linear motor axis, margins per payload state without encoder rounding):

- `docs/user-guide.md`, `docs/de/benutzerhandbuch.md`, `docs/overview.md`, `docs/mcp.md`, `docs/mechanisms.md`,
  `docs/machine-files.md` and their German twins: every `$ sim-cli` block and the figures quoted from them, among them
  the T-gantry's `optimise --worst` (3.382 s, 3769 corner runs) and `--robust` (all four candidates fail
  `thermal-warm-start` at their worst corner, since 8ee76bb9; since 24 December 2026 the warm start reaches its balance
  there, and they fail `settling` and `pulley-bearing-life`), the two-box height profile, the D3's Morris figures, the
  margins of every machine with `--bands` where the docs quote them.
- `docs/model-reference.md`: the whole base table, the arm's link bending table, the worst-corner optimiser.
- `docs/validation.md`: the friction feedforward table; `docs/config-reference.md`: the margins of the hexapod, tripod,
  rotary hexapod, parallel SCARA and the arms.

Not re-run then (the figures stand as dated in the text): the D2 gearbox's 233 N m (from lines the text does not name),
the SCARA's fit of its links (a Rust test's figures), `docs/fmi.md`'s fmpy and OMSimulator logs (the FMUs' counts of
outputs, inputs and parameters checked unchanged), the arms' hand calculations, gear twist and modes quoted from tests,
and every wall time.

## 10. Reported by the document agents

Figure shifts between the documents of 17 November and main 59a2aff7 (21 November), attributed by building sim-cli at
the merges between (d0e28a32, 1a2f8873, b3f0da0d, 3fca3070, 9590fa82, c4aa156d, e8d75ee9, 59a2aff7, and 60e59797
alone) and running each figure's command; none is a defect:
- Hexapod margins (`sim-cli margins hexapod`, all six legs alike) 147.3 Hz, 87.2°, 10.53 dB on d0e28a32 (the docs' 145
  Hz, 89°, 10.6 dB date from the hexapod's introduction, f567532b, 14 November, not re-run on 17 November): 60e59797 alone 252.5 Hz, 63.8°, 7.62 dB, the coupling's
  damper bridging its own spring instead of coupling and screw together (it had overdamped the screw's mode); with
  e78913f3's screw damping, b3f0da0d, 246.1 Hz, 66.8°, 7.71 dB; the screw's stiffness at the nut (ddd3bbc9, 3fca3070)
  127.6 Hz, 100.1°, 7.76 dB (the crossover moves to the lower lobe); the screw damper's ratio along the stroke
  (783849a5, c4aa156d) 127.7 Hz, 100.0°, 7.78 dB. The new figure is the better physics: the damper's place is the
  correction of a model error, and the nut's place is the start pose's.
- Wafer handler settling 33.4 um -> 47.2 um on b3f0da0d (60e59797 alone: 93.1 um, the column's mode no longer
  overdamped; its Z velocity gain lowered 0.0443 -> 0.02 for it, 2400ebc6), 47.5 um with the nut (3fca3070). The
  column's mode 320.9 -> 432.3 Hz is the nut's place at the start pose (ddd3bbc9): the far end's stiffness was the
  safe-side stand-in. Both the better physics.
- The EXCT-30 with the 1FK2104-5AF at Kv 50 (`verdicts ... --motor 1FK2104-5AF --set drive.kv_1_s=50`): 3.547 mm and
  winding 28.45 K up to 3fca3070, 22.81 mm and `inf` from 9590fa82 on: the T-gantry's belt runs weighing on Z
  (cb5f0a40, 0.16 kg). The loop is at the edge: on both builds Kv 49.9 stays calm (1.22 and 3.85 mm) and 50.1 swings
  (22.0 and 21.9 mm, `inf`), so neither figure is robust; the guide's point (the edge of stability) holds and now says
  so. The `inf` is no artefact: swinging, each motor draws 5.15 A RMS (over the drive's 5.0 A, `motor-s1` 5.3 of 2.4
  N m, the belt slack at times), and at that current the winding's copper loss grows with its temperature faster than
  it sheds it, so it has no steady rise (`Drive::settled_rise`); the run is then measured from cold.
- The default T-gantry's shared DC link 224.45 V (no resistor) -> 224.65 V at the threshold, 0.38 J in the resistor:
  9590fa82, the same belt runs' weight on Z (cb5f0a40): Z holds and lowers 0.16 kg more, so it gives back more. The
  better physics (the runs had momentum and no weight; V + g · c drifted 0.47 J per cycle).

Fixed (second audit, 21 November):
- The lumped forearms (planar delta, D3/D4 with `forearm_inertia` off, parallel SCARA) had their momentum and
  first moment at the inertia's split, their weight at the middle: V + g · c drifted (D2 0.060 N s, 2.6 N of
  vertical reaction). The frame momentum now takes them as rods (a sixth at each end, two thirds at the middle);
  after the fix 2e-11 N s and 1e-6 N on the audit's probe. The kinetic energy stays the split's (the model's).
- The T-gantry's belt runs moved in the frame momentum but had no weight: the vertical runs' 0.16 kg now weigh on Z
  (`z_weight`; hold 2T₂ − T₁ − T₃ = 70.216 N, not 68.647), in the crate and, from its spans, in the machine file
  (`runs_height`, which weighs every file's runs where its momentum has them).
  V + g · c drift over the default cycle 0.4708 J before, 1.3e-7 J after.
- `config-reference.md`'s beam mode "59 Hz in the middle" is the stiff belt's; on the default belt it couples
  with Z's mode to 51.5 and 140.1 Hz.

Fixed (after the second audit, 21 November):
- The crane's shaping optimiser took its second shaper from the second mode of `Machine::modes`, and a shaper following
  the pose its second mode there: since the bounce along the rope is in the crane's modes, without the hook block that
  was the bounce (8.30 Hz at the start pose) where it should be none. Both take `Machine::sway_modes` now (by default
  `modes`; the crane's swings alone): with the hook block the upper swing (2.55 Hz), without it no second shaper
  (`the_cranes_second_shaper_is_its_upper_swing_not_the_bounce`).
- A margin figure for a loop across a backlash (was in section 4): `sim-cli margins` prints the describing function's
  margin across the play (`play_margin_db`, model reference, hammering across a backlash), with the rotor's friction
  faded. Since 25 December 2026 it is a time run, as the describing function was 5 to 8 % too kind (its flanks could
  pull). Five-bar's tool turn: +5.31 dB at the shipped 0.025 (onset 0.047 without friction, between 0.06 and 0.07 with
  it: the friction still damps the swing, which the figure leaves out on the safe side). Told, not judged (the run at the
  shipped gain stays the verdict). Since 21 November (review fix) the
  margins, the margin across the play and the kicks run at every pose the cycle stops at (`margin_poses`; model
  reference, hammering across a backlash), the bounds at the start pose only. The five-bar's tool turn at 0.1 hammers
  hardest with the payload on (2.4 N m); its margin across the play is least at the start pose (5.31 dB). The T-gantry's
  motor A has its least margins at [0.1, 0.05]: 46.4° and 8.44 dB (54.9° and 9.19 dB at the start). `sim-cli margins`
  on 4 cores: five-bar 26.8 to 99.4 s, T-gantry 8.6 to 31.8 s. Each pose is measured in the payload state the cycle has there
  (`margin_payloads`, since 25 November: `effects.payload` off where the cycle has released it; a pose reached in both
  states is measured in both). Every loop stays stable (`ok`) at every
  cycle pose; these fell below the tuning's 35 degrees at a pose other than the start (as shipped / motor and guide
  friction off; start pose in brackets) and are retuned for at least 35 degrees over the poses (22 November):
  URDF arm motor 1 at [0.8, 0.45, -0.55, 0.3, 0.5, 1] 21.7 / 16.6 degrees (52.7 / 41.5), crossover 8 Hz against the
  integrator's corner: its own gain 0.15 -> 0.4, 49.0 / 36.0 degrees, 8.8 / 8.3 dB, crossover 190 Hz (0.45 hammered
  across the play at its upper bound); arm on a track motor 2 the same, 24.2 / 16.7 (59.4 / 63.0) -> 53.7 / 46.8
  degrees at 0.4; T-gantry friction off motor A at [0.1, 0.05] 33.0 (43.6), motor B at [0.9, 0.05] 34.0 (42.3): 0.04
  -> 0.037, at least 35.5 / 36.6 degrees, 50.9 degrees with friction; rotary knife friction off at pi 34.0 (52.5):
  0.18 -> 0.20, 36.6 degrees, over the bounds 35.5. Their cycles' verdicts all pass before and after (settling: T-gantry
  43.36 -> 42.96 um, arm on a track 24.49 -> 24.41 um, URDF arm 1.968 -> 1.974 mrad, rotary knife 71.7 -> 60.8 urad).
  The retunes first tripped sim-cli's tuning check (the position loop's band under 20 Hz): the T-gantry's x closed
  loop stayed above 1/sqrt(2) up to its 19 Hz mode (0.708 at 11.7 Hz, a band of 20.5 Hz), the arms' base turns
  overshot a 1 mm step by 22 to 24 % at Kv 50 (20.0 and 20.6 Hz on the arm's mode). Retuned too: the T-gantry's Kv 50
  -> 45 (x 8.75 Hz, 5.5 %; the velocity loops at least 35.7 degrees and 7.7 dB over the poses friction off), the URDF
  arm's and the arm on a track's base turn Kv 30 (3.8 and 2.6 %, 7.5 and 7.8 Hz; 42.1 and 47.4 degrees friction off).
  The palletiser, after its rod and crank (af529961): motor 2 at [1.6, 0.5, 1.3, pi/2] 30.2 / 23.8 degrees (73.0 /
  68.7 at the start), motor 3 29.7 friction off (45.2), crossover 8 Hz with 19 dB of gain margin unused: the arm's two
  0.35 -> 1.2, at least 54.0 / 51.0 and 53.1 / 50.2 degrees, 8.9 / 8.7 dB over the poses; and its position gains, whose
  1 mm steps overshot 42 % in x and y at Kv 50; the base turn's loop over its bounds read 20.9 degrees friction off at
  the gear's stiffest (230000 N m/rad, 8 Hz crossover): base turn 0.4 -> 1.2 (49.8 degrees, 8.6 dB there), Kv 20, the
  arm's two Kv 26: x 7.7 % (4.2 Hz), y 5.3 % (9.8 Hz). Settling 2.232 -> 2.185 mm of 4 mm, every verdict passing. The
  turret ring test's loop model now runs against a ring with the rotor linear (motor and joint friction and the gear's
  efficiency off): 5.636 against 5.628 Hz at the shipped Kp 1.2, Kv 20 and 5.351 against 5.345 at Kp 0.4, Kv 50; with
  the friction on the rotor and the joint and the gear's efficiency it rings stiffer (5.774 and 5.340 Hz); since 23
  December the rotor's own friction is in the model by its describing function (5.638 against 5.635 Hz). Not run since: the
  palletiser's bounds sweeps (`across_the_bounds::palletiser::with(out)_friction`). `sim-cli margins` on 28 November
  (the least over the poses the cycle stops at, as shipped / friction off), after the URDF arm's [drive.2] and the arm
  on a track's [drive.3] velocity gains went 0.15 -> 0.3: URDF arm 55.8 / 39.7 degrees, 8.82 / 8.25 dB; arm on a track
  54.4 / 37.5 degrees, 8.53 / 7.97 dB; palletiser 53.1 / 38.9 degrees, 8.66 / 8.47 dB (its flange motor friction off;
  settling: URDF arm 2.053 mrad, arm on a track 24.14 um, palletiser 2.185 mm). The T-gantry machine file has the
  crate's 0.037 and 45 since 22 November (its two netlist comparisons pass). The T-gantry's analyze, verdicts, tuning, margins, step and
  Bode blocks of the guides are re-run with the new gains; its optimise, sensitivity, stop, accuracy and path blocks
  are from Kp 0.04 and Kv 50 and not re-run. The shipped margins test is one per
  config now (`across_the_bounds::<config>::as_configured`). Time of `sim-cli margins` over the poses on 4 cores, as
  shipped / friction off: mover track 769 / 359 s, rotary hexapod 456 / 678 s, spatial cable robot 361 / 1059 s,
  hexapod 182 / 200 s, tripod 203 / 167 s, the rest under 160 s. No machine's extra poses were left out as adding
  nothing: where the rigid machine's torques per acceleration, holding torques and modes are the start's at every pose
  (mover track, rack, linear motor, rotary table, rotary knife, flying saw, disc cam, Geneva drive, cam indexer), the
  loops differed on the mover track, the linear motor and the rotary knife. Looked into on 26 November: the mover
  track's and linear motor's test swing above some 270 Hz is under one 1 um encoder count, so each mover read the
  count's rounding (21.0 to 26.8 dB). `loop_point` now measures with unrounded, noise-free encoders and keeps the speed
  as the position difference per cycle (an ideal encoder drops its half-cycle lag and reads 11.39 dB): mover track
  16.96 to 17.29 dB with the payload (the +-0.17 dB is the +-2 % force ripple at each mover's place in its pole pitch,
  predicted within 0.01 dB), 13.2 to 13.6 dB without it; linear motor 22.10 dB at both poses with the payload, 19.44
  dB without. The rotary knife's difference is physical: at pose 0 the blade stands in the cut, whose force brakes
  the forward swing above 0.05 rad/s and damps the low-frequency crossing (77 against 49.7 degrees); the gain margin,
  read at the high crossing, is the same. Current noise and the load-side scale's rounding are still in the loop.
- The hexapod's lowest held mode (183.2 Hz) lies below its planner trains (289.6 Hz, each leg's M_kk with the others
  held), and the trains are right for the allowance's jerk term: with one motor driven and the others held the twist
  rate is [K^-1 M]_kk j = M_kk j / K_k, the modal sum of its column over the held modes (model reference, the planner's
  speed ratings). Only the cap after a step of the acceleration would see the lower modes; on the tripod's, hexapod's,
  wafer handler's and joint-kit SCARA's default cycles the jerk term is taken by a factor 130 to 3600, so no figure
  moves and the train is left as it is.
- A cam changed by a reconfigure while it runs (was in section 4 as an unmerged fix): the fix is on main since
  dc454002 (17 November), each stored plan keeping its cam's curve (`Plan::cam`, `Machine::cam_curve`). Checked on 21
  November: `a_cam_changed_under_way_leaves_the_shaper_the_plan_as_it_ran` fails with the delayed copies read off the
  machine's cam (2.16e-3 rad off the copies of the plan as it ran) and passes with the fix; the shaper tests of every
  crate and the control tests pass (41 tests, 30 s).
- The XYZ portal's Z belt is a loop: its section z2 is 0.9 m (0.5 m from the motor to the far idler and 0.4 m
  back to the clamp), its span z_2 0.5 m, so the falling run is as long as the two rising with the slide. Its Z
  holds 3.5 kg again, 0.0686466 N m (before 3.54 kg, 0.0694311 N m); its belts weigh 2T / mu = 3.1 vx² + 1.8 vy² +
  1.0 vz² (2.7, 1.4, 0.6 before). Its X and Y belts are loops the same way since (they shared their lengths out, 0.1 m
  from the motor to the far idler): sections x2 2.3 m and y2 1.3 m, spans x_2 1.2 m and y_2 0.7 m (0.1 + stroke + 0.1),
  so 2T / mu = 4.8 vx² + 2.4 vy² + 1.0 vz² (the belts 2.4, 1.4 and 1.0 m; on X 0.32 kg beyond the pulleys' lumps, was
  0.207). The return sections are longer, so the belts are softer: X's mode with the pulleys held 39.23 Hz at its far
  end (73.91 before), 45.1 Hz in the middle (53.5), 97.8 Hz at its start (100.1); Y's 69.83 Hz in the middle with X at
  its start (`the_portals_x_and_y_belts_ring_on_their_loops_by_hand`). The cycle passes every verdict as before:
  settling 27.5 um (22.7), belt tension 376.0 N (330.9), least 170.0 N (179.6), X motor RMS 0.3691 A (0.3669);
  following error 159.4 um (107.3), with the friction feedforward off 189.0 (142.7).
- The drive's current circle holds the q reference with the d reference, i_q,ref ≤ sqrt(I_max² − i_d,ref²), as a
  drive limits its current reference vector, not with the d current that is there. 1FK2205-4AF single axis at
  200 m/s²: 10.944 A against 10.9 A (0.41 %, above it for 8.75 ms), was 10.980 A (0.74 %). The rest is the q
  loop's lag behind its falling reference: 10.926 A (0.24 %) with twice the current gain. No shipped config's
  cycle reaches field weakening (the d current stays 0 on every registered machine's, machine file's and the
  conveyor, EXCT-30, flying, cam and joint-kit configs' cycles), so their figures do not move.
- The H4's lumped model (`forearm_inertia` off; on as shipped) put the forearms' weight and momentum at the
  inertia's split (2/3 at the elbow); now the weight at their middles and the frame momentum as rods, as on the D3:
  hold at the centre 850 mm down −18.58980 N m per gearbox (−18.60312 before), the vertical mode under constant
  torques −4.71 N m/rad at 975 mm down (−4.30), +5.45 at 1175 mm (+5.66).
- The modes' damping behind a screw whose stiffness follows the nut took the far end's dampers with the stiffness at
  the nut (`chain.rs` held and coupled modes, the parallel SCARA's stroke and turn): now both at the nut
  (`Gearbox::at`). Against the linearised machine with its rotors held (effects
  `the_modes_are_damped_as_the_linearised_machine_at_the_nut`): tripod 0.01946, 0.02134, 0.02444 (was 0.01574,
  0.01726, 0.01977), hexapod 0.01047 to 0.0480 (was 0.00872 to 0.0401), parallel SCARA's quill at z = 0.18 m 0.0399
  (was 0.0216), joint-kit SCARA's stroke 0.0271 (was 0.0228), also with its links bending two-way. Only the printed
  damping moves: the shaper takes the frequencies. With the links bending two-way the SCARA's pair of link modes at
  680 and 737 Hz was damped 0.0756 and 0.0844 against 0.0741 and 0.0860 linearised (the sum kept), each mode's damping
  taken on its undamped shape: since 21 November it is the damped problem's, -Re lambda / |lambda| of the eigenvalue of
  M lambda^2 + C lambda + K at the mode, C iterated to |lambda| (`chain::matrix_modes_at`), 0.074087 and 0.085952 against
  0.074087 and 0.085952; the test checks every mode now (it stopped below 650 Hz). `Mode::hz` stays the undamped
  frequency (the shaper's); the pair's |lambda| is 687.4 and 729.7 Hz against 680.1 and 737.5 undamped.
- The hysteresis behind a screw whose stiffness follows the nut (b253b9b5) picked its Dahl branch at the anchor by
  rounding: `at` rebuilt the anchor's twist as (x r) / r, an ulp to either side of x, and at the anchor the branch also
  went by x' where the state lives on y = r x. The torques were right, the slope and so the loss power wrong exactly
  where `Sim::step` takes it (87 of 400 anchors off by more than 0.1 %, worst sign flipped; a nut travelling at a
  standing twist got a negative loss). The anchor's twist now stays y0 with r beside it (`Gearbox::twist_scale`), the
  branch compares x r with y0, and at the anchor goes by y' / r (`the_hysteresis_loss_at_the_anchor_goes_by_the_move`).
  Nut held at 0.3 m under 7 Hz load cycles: 9.1e-5 J of 7.4e-4 J lost left open before, rounding (1e-13 J) after, and
  as little with the nut running from 0.8 to 0 m (9.3e-5 J before)
  (`the_hysteresis_behind_a_screw_closes_its_budget_over_load_cycles`; the review's ~1e-6 J "level without the
  stroke" and its 1.8e-5 J on a running nut were its probe's: it committed at t + dt and started the next step at
  (i + 1) dt, an ulp apart). On the gear itself (r = 1) every number is the same to the bit.
- With effects.beam_vertical_mode the frame momentum's first moment has the beam's own mass moving with the mode
  (−p₀(x) w) but the potential did not weigh it: off the middle, where p₀ changes with x, V + g · c drifted (T-gantry,
  1 s of free pulses: 2.5e-4 J while V moved 0.16 J; 1.3e-8 J with the mode off), and `weight_is_at_the_first_moment`
  checked the middle only. The beam's weight on it, −g p₀ w, is now in the potential and the cross term of its own sag
  with the mode, +g p₀ w, in the beam's elastic energy: they cancel, so the total energy and the dynamics are as
  before. In the crate and the machine file; checked off the middle
  (`testkit::weight_is_at_the_first_moment_at`, `the_beams_own_weight_is_at_its_first_moment_off_the_middle` in both)
  and over the 1 s run (below 1e-7 J with the mode on and off).
- The app's path test (`a_path_is_planned_run_and_analysed_in_the_app`) failed on the crane under load (the bridge
  1.37 mm from home) and passed alone; a 2 mm tolerance for the crane was put in. Cause, measured on the library: the
  load's swing, which nothing but the drive damps, pulls the bridge to and fro by the drive's give, and the app starts
  the path back at the phase the analysis's wall time leaves: over the phase, the bridge stands 0.06 to 1.49 mm (half
  its span over a swing) off and up to 1.55 mm off 0.2 s after the path back; the middle of the span within 0.033 mm.
  In the app with the path back started 1.4 s later: 1.364 mm off at the check after the unreadable line, the middle
  0.001 mm. Not a regression of the crane's commits of 21 November (e4a90405, 074796e0, e9a65662: the library's figures
  are the same to nine digits on 8754d55d before them); the drives' give is the retune of 17 November (389bbac7: 0.3 mm
  either way after the long move where the stiff drives gave 5 um). The test now judges where an axis stands by the
  middle of the span it covers over one period of the machine's lowest mode (`standing`), at the 1 mm it had; the
  swing's amplitude itself is not judged there. (A probe's reversed point list was refused with `error-trajectory`:
  its first time was the plan's end, not 0; the app's file pairs the forward times with the reversed poses.)
- The mover track's modes: the shipped six movers report the held mode everywhere (modes, `resonance_hz` and so the
  shaper, the plan's trains: 694.28 Hz, the plate held), as the convention has it; a track of one mover reported the
  free two-mass mode (1736.39 Hz, the chain's single joint) to the shaper and the modes printout while its train was
  the held one. One mover now reports the held mode too (`the_movers_modes_are_the_held_two_mass_mode`). The 1736 Hz of
  the brief is the plate-free figure.

- The app's mode list (`shapes::mode_views`, also `sim-cli modes --shapes`' linear_hz) paired each reported mode with
  the eigenvalue of the motor-free linearised model nearest it, whatever its kind. For the mover track's held 694.28 Hz
  that was no mode but a real pole, lambda = -639.7 1/s shown as 101.8 Hz with damping 1: the rollers' Coulomb friction
  smoothed over 2 mm/s, (0.1 + 0.005 * 300) / 0.002 + 0.5 = 800.5 N s/m on the 1.251 kg mover (-639.9 by hand); the
  motor-free model has no held mode, only the plate-free one at 1735.8 Hz. Now a real eigenvalue is no partner, and the
  partner is the nearer of the motor-free model's and the model with the rotor states held (`shapes::linearised_held`:
  the states that move a motor's angle or speed held, as `Machine::modes` has its modes): the mover's 694.28 Hz gets
  the held model's 694.28 Hz to 1e-6, one mover and six
  (`the_mode_list_pairs_the_held_mode_with_the_held_model_not_the_friction_s_pole`). Since 25 December 2026 the partner is
  the mode of the reported shape (`Machine::mode_shapes`, `shapes::mode_views`), none where the model has none within
  5 % (`every_listed_mode_has_its_own_shape_or_none`). Open: with the amplifier's play off the H4's `modes` still leave
  the tool out of the arms' modes, and its engaged linearised model has 36.24, 37.26, 58.17 and 174.4 Hz where they
  report 35.82, 36.41, 58.10, 65.58 and the tool's 76.46 Hz: four of the five rows then say they have none.
  The belt conveyor's 64.09 Hz has none either: `modes` fixes the belt to the drum, the linearised belt creeps on it
  (72.4 Hz at a damping ratio of 0.23; with `belt_slip` off 64.11 Hz).
- The mover track and the indexers (Geneva, cam) had no frame momentum (`Machine::frame_momentum` None), so no
  compliant base: they have it, as the joint kit's slide and the knife (`the_frame_momentum_is_the_hand_calculated_one`
  in both crates; the standard suite's first-moment check now judges them). Both are level, so
  `testkit::weight_is_at_the_first_moment` (which asks the first moment to move vertically) has nothing to judge there.
- The crane's hook block lowered by more than the sling's length onto a standing payload passed through it (section 4):
  0.035 m under the payload's point after a lowering 1.2 m past its touchdown. It now lands on the payload's top (the
  scene's boxes, its point 0.28 m over the payload's), a one-sided contact on the sling's span held at rest only and a
  plastic landing booked as the floor's (114.37 J of the fall, no step making energy), the floor then carrying both,
  2598.762 N (`a_hook_block_lowered_beyond_the_sling_lands_on_the_payload`). No new switch or key: it acts with
  `effects.hook_block`; no shipped cycle lowers the hook block that far.

Fixed:
- `fit --sweep` compared the sweep's lowest dip with the belt mode even where that dip is another
  mode (T-gantry × 0.103, EXCT-30 × 0.400 against their own sweeps): each belt mode is now paired with
  the dip that matches; both give 1.000.
- `sim-cli modes` printed a damping of 0 for the wafer handler's modes: the damping now reaches the
  printout. The crane's 0 is right (the pendulum has no sway damping in the model).
- Stale texts: the H4's comment on the D3's tube; `--machine-file` "not for fmu" in the usage text.
- With a jerk limit of 2000 m/s³ the time-optimal corner path's motors reached 420.7 and 423.5 rad/s
  past the drive's 420, though the plan held them to 415.8: the belts' twist (with them rigid 416.5).
  The plan now keeps back the speed an elastic train adds, s j / w², at most the swing after a step of
  the acceleration (`Machine::trains`, `path::train_speed`): 414.4 and 416.7 rad/s. Taken per place since
  25 November (`PlanLimits::kept_at`: each place's train, rigid inertia and jerk); the step's acceleration is still
  the motor's own torque on its rigid inertia, so at a very high jerk limit more is kept back than the overshoot
  needs (T-gantry at 1e5 m/s³, start pose: 28 % kept, 6 % overshot).
- The time-optimal plan ran the single axis past its torque while braking (gearbox efficiency 0.9,
  peak 0.5 N m, jerk 1e5 m/s³, rotor 3e-4 kg m², incline -30°, `drive.max_speed_rad_s = 399.1596`;
  "out and back" 1.00459 of 0.4 N m at -387 rad/s on the current main). Not the torque limits
  (`motor_limits`, the curve, friction, efficiency): where the run from the start met the run from
  the end at their peak of speed (`path::curve_join`), the plan switched at the rise's first knot
  past the meeting and laid a cubic from the rise's acceleration (2.02 m/s²) to the fall's next knot
  (-5.14 m/s²), which ended 1.05e-3 m/s off that knot's speed; the 1 ms differences read that step
  of the speed as braking beyond the ceiling. The acceleration gate (4 × jerk × step) is 100 m/s² at
  that jerk and let it pass; the speed gate (2e-4 of the speed) caught most such joins by chance,
  which is why only some top speeds failed. The switch now lies at the runs' exact crossing (halved
  on the rise's cubic, the fall's state on its own cubic), with the rise's and the fall's state as
  two knots at the same time: same place and speed, only the acceleration steps. Swept over 380 to
  420 rad/s in planned_limits; `path::tests::the_runs_meet_at_the_same_place_and_speed`.
- A screw or rack behind a converter: the coupling's damping acted across the whole series spring (the
  wafer handler's column 1.74): since the gear damper in series (`Converter::apply_back`, a Zener
  solid) it bridges the gear's spring alone, 0.0401 with the screw's own damping. The screw's damper
  held at the far end's value let the column's ratio fall to 0.029 with the nut 0.1 m from the
  bearing: it now keeps `screw.axial_damping_ratio` along the stroke (0.042 there with the coupling's
  share).
- The planner's train (`RotaryJoint::train`, the machine files' `trains`) put a screw's or rack's
  compliance in series twice: K1 holds it already (`Converter::apply_back`) and `band_compliance` is
  the same spring. The joint kit's screw axis's train was 0.73 of its two-mass mode; now equal
  (`the_screw_axis_train_is_its_two_mass_mode`). The wafer handler had no train (`Machine::trains` empty): it has
  one per motor since 21 November, the joints' with the other joint held and the bands rigid, the lift's at the
  screw's stiffness at its height (`the_trains_are_the_held_modes_one_motor_at_a_time`: the column's 438.4518 and
  349.0392 Hz at z = 0.1 and 0.3, the joints' the arm's mode with the other gearbox rigid). The tripod and the hexapod
  (said here to have none) had theirs from `chain.rs` (`JointMachine`: each leg's M_kk with the others held, the screw
  at the leg's length), now tested against the hand's sqrt(K / M_kk) at two poses. Kept back on the default cycles:
  wafer handler 1.0000 to 1.0094 % (trains 63.3, 34.4, 432.2 Hz at the start), tripod 1.0010 %, hexapod 1.0025 %; the
  wafer handler's cycle (axis limits) 7.762 s and its verdicts unchanged, timed time-optimal 6.135 s both ways, its
  motors' peaks 0.01 % lower (188.138 to 188.120 rad/s) and its wafer-slip row failing as before (3.9464 against 2.4517
  m/s^2, a check the plan does not keep).
- The hysteresis behind a screw whose stiffness follows the nut kept the far end's values on the twist through gear and
  screw: a load carried along the stroke wound it up (the twist changes by F dc at a force). It now acts on the gear's
  own twist (y = r x, r = K1 here / K1 at the far end; the friction follows K1, the loop keeps its width), its store's
  change with the place booked as stored (`the_hysteresis_behind_a_screw_acts_on_the_gears_own_twist`). No shipped
  config has a hysteresis there: no shipped figure moves.
- The ISW ball screw's constant-speed worst sample is 3.65 N m (3.6487), not 3.62: the gear damper in
  series (60e59797: 3.6156, the fit's S-profile RMS 0.3716) and the screw's own damping ratio 0.04
  (e78913f3: 3.6487, S-profile 0.3681). The worst sample sits at 14.5 s, the simulated torque -1.1 N m
  against the measured +2.5: a gap the damping moves by 0.03 N m, not one it makes.
- Program reader: an arc through points near f64's range (`MoveL,2145413,-8.4e301` then `MoveC`) had a
  NaN centre and was taken; now refused (`program-error-arc`).
- The crane's sling was a rod (section 4): it is a rope of the main rope's EA and damping that goes slack. With it the
  floor contact under the hook block closes its energy budget: the floor lifted the hook block on the standing payload
  step by step and booked that as made energy (an audit's set-down cycle: `power.other` -1.30 J, 1.30 J of 42.1 J
  unaccounted; now -2.3e-10 J and -9.3e-10 J with the torque ripple, whose work is in that row, off), and the floor's
  push on a body still falling did work (0.21 J in a lift-off test): it now holds a body that stands still only.
- The crane's mode list had the swing alone: it has the bounce along the rope (and the sling) and, with elastic drives,
  the drives' modes, all with the motors held (6.77 Hz bounce at z = 2 m; bridge 10.49, trolley 41.09, hoist 108.2 Hz).
  The brief's 12.14, 66, 88 and 111 Hz are the free-motor figures of the linearised model.
- The crane's warm start with `effects.hook_block` did not converge (3.88 K; 0.019 K without it). Not a defect: the
  unshaped cycle does not repeat itself. The double pendulum carries the swing a pass leaves (0.5 m at the dwells)
  into the next; over 30 warm passes the bridge's winding settled anywhere from 1.3 to 5.1 K, bounded and irregular,
  passes started at about the same rises (3.1 to 3.2 K) settling 1.4 to 4.9 K apart; shaped, the same cycle converges
  (0.015 K). Where the warm start converges neither per pass nor over a period it now measures one more pass from the
  rises the last one started at (on this cycle 0.69 K apart, seven times the tolerance): the verdict row
  `thermal-cycle-repeat` and the CLI's message name the cause. Since 24 December 2026 the warm start goes on until a
  pass starts where the passes balance (0.072 K off here), and that pass is the measured one; from the same rises the
  next settles 2.7 K apart.

- The yaw path errors of `docs/machine-files.md` (H-bot 0.80 → 1.12 mm, rack gantry 0.20 → 0.23, CoreXY 0.06 → 0.02
  between the text of 14 November and 21 November): measured with `sim-cli analyze --machine-file FILE --set
  effects.gantry_yaw=true` on builds of main (and each commit's own files). The 0.80 and 0.20 mm were never the program's:
  b954254b, the commit that wrote them, gives 1.070 and 0.249 mm. The H-bot's 1.070 → 1.120 mm (yaw off 0.060 → 0.063,
  rack gantry 0.2237 → 0.2250) is 024b876a (merged as 124d9120, 16 November), the belt runs' own mass in the files:
  that build's program on the file before it gives 1.070, the program before it on the file after it 1.120, and with
  effects.belt_mass off both give 1.070. The runs put mu (L + 8 (0.65 - y)) of belt on the H-bot's X (0.86 kg at
  y = 0.1 m where the lumps had 0.42, the hand value of `the_belts_runs_keep_the_energy_and_give_the_moved_mass_by_hand`)
  and 2 mu (2 x - 1) between X and Y: the belt's own kinetic energy, so the more correct figure, kept (which of the two
  terms racks the bridge more was not separated). Since 25 November the runs along the bridge follow the
  yaw (`yaw_lever_m`, `yaw_lever_axes` on the H-bot's and CoreXY's spans; runs across it have lever 0); the figures
  above predate it. The CoreXY's 0.063 → 0.020 mm came with d360b7ed (14
  November, the gantry branch merged with that day's other branches), before the 17 November texts. The bisect logs in
  the earlier scratchpad (`bisect-*.log`) were the ISW screw's (worst sample 3.6487 N m), not these.

- The idler signs of the dual and rack gantries' Y belts (section 4: not checked, the drawing not faithful). Neither file
  had an idler: the sections' and spans' signs were right by hand (a positive turn of pulley_y feeds y1, +1, and takes
  from y2, -1; the run from the motor to the far idler moves at -vy; the pulley turns at -vy / r about +z seen from
  above), but y2's route ran straight back from the pulley to the clamp and its spans shared their lengths out (0.1 m
  from the motor to the far idler) where the yaw inertia took the loop's strands. The wheels' check against the belt's
  kinematics cannot check these belts at all: the files draw them in the x-z plane, where a belt along y has no length
  (with the far idler the route's length is NaN, which the check passed as matching before; it now skips non-finite
  rates, so dual and rack report 0 sections checked, the other files as many as before or fewer). Now each file names its far idler on the bridge (`far_y`,
  0.1 + stroke + 0.1 from the pulley, `speed = { y = 1 }`, anticlockwise as the pulley) in y2's route, and its Y belt is
  a loop: y2 1.0 -> 1.9 m and 0.7 -> 1.3 m, y_2 0.1 -> 1.0 and 0.7 m, 2T / mu 1.1 -> 2.0 (vx² + vy²) and 0.8 -> 1.4
  (`the_gantries_y_belts_turn_their_far_idlers_as_they_run`: the far idler's sign from the spans' own speeds relative to
  the bridge and the pulley's rim speed, not from the drawing; fails on the old files). Before/after:
  dual gantry Y belt mode with the pulley held 96.40 -> 82.21 Hz in the middle, 124.45 -> 71.56 Hz at y = 0.8,
  166.97 -> 163.34 at y = 0; X 262.95 -> 262.34 Hz; settling 10.2 -> 16.1 um, gantry-sync 14.15 -> 14.08 um, feed
  forces 110.4 / 95.8 -> 110.8 / 96.2 N, yaw path error 0.143 -> 0.149 mm; rack gantry Y belt 113.46 -> 98.26 Hz in
  the middle, settling 14.6 -> 16.7 um, radial load 207.4 -> 208.0 N, yaw path error 0.2251 -> 0.2262 mm. Every
  verdict passes on both.
  Found and left open: these files' wheels spin about y in the frame momentum (`wheel_axis`: a file draws its belts in
  the x-z plane unless a section changes with both x and y), which a belt running along y cannot turn about; a flat Y
  belt's pulley turns about z. Size: the Y motor's rotor and pulley, J_rotor w + (J_pulley - lump r²) w / i, about
  1.6e-3 N m s at the dual gantry's Y peak of 47 rad/s, put about y instead of z. Which way a belt along y lies (flat
  about z, standing about x) a file does not say; a per-belt plane is needed (also for the XYZ and C portals' Y belts).
  The same drawing places y2's runs for the frame momentum (`run_midpoints`): before, without the idler, none (left out);
  now y_2 midway between the pulley (drawn standing at x = 1.5 m) and the far idler at the bridge's x, y_3 none (its
  wheels meet in the plane). Size: 0.1 kg of belt up to 0.75 m off along x at the Y speed, about 0.014 N m s about z
  at 0.19 m/s; only with effects.base_compliance, off in both files.
  Fixed since (22 November): each section names its belt's plane (`plane`: "x-z" standing along x, "x-y" flat,
  "y-z" standing along y; default as before, so the H-bot, CoreXY and T-gantry do not change; sections sharing a wheel
  share it, else refused), and a pulley may ride on a body (`body`, its `at_m` from it). The wheels' check, the wraps,
  the frame momentum's wheel spin (about the plane's normal, -(along x up) for clockwise) and the runs' places
  (`run_midpoints`) take each section's plane. The dual, rack, XYZ, screw and C portals' and both five-axis files' Y belts
  lie flat (`plane = "x-y"`) with the Y pulley on the bridge, 0.07 m before its y = 0. Dual gantry at x = 1.0, y = 0.3,
  vy = 0.2 m/s: angular momentum [4.0e-4, 2.5e-3, 0.98500] N m s before, [0, 0, 0.997028] after, the hand value to
  1e-16 (`the_dual_gantrys_frame_momentum_with_its_y_belt_flat_by_hand`: the Y carriage's 5 x vy, the pulley's and
  rotor's -(J_p + i J_r) vy / r about z, the runs' -4.72e-4 from their middles' offsets off the wheels' line); the wheels'
  check covers y1 and y2 along y again (dual and rack 4 sections checked, before 0;
  `the_gantries_y_belts_turn_their_far_idlers_as_they_run`). The screw portal's Y wrap with effects.belt_wrap is the flat
  one, pi + 2 asin(r / (y + 0.07)) (3.3774330 rad at y = 0.1, was 3.3419275 from the standing drawing).

- The screw portal's, C portal's and both five-axis files' X and Y belts (section 4: they shared their section lengths
  out, 0.1 m from the motor to the far idler, and drew no far idler) are loops as the XYZ portal's, with their far
  idlers in the routes (`far_x` on the frame at x = 1.1 m, `far_y` on the bridge 0.7 m from the Y pulley, `speed` +1,
  anticlockwise as the pulleys): sections x2 1.2 -> 2.3 m, y2 0.7 -> 1.3 m; the C portal's spans x_2 0.1 -> 1.2,
  y_2 0.1 -> 0.7 m, 2T / mu 2.1 vx² + 0.8 vy² -> 3.8 vx² + 1.4 vy² (on X 0.19 kg beyond the lumps, was 0.105; on Y
  -0.05, was -0.025). Modes with the pulleys held (`the_screw_portals_belts_ring_on_their_loops_by_hand`, fails on the
  old files): screw portal X at its far end 74.48 -> 39.69 Hz, Y in the middle 92.64 -> 80.23 Hz; C portal X 37.42 Hz,
  five-axis X 32.21 Hz (Y couples with the rotaries there). Wraps with effects.belt_wrap at x = 0.3, y = 0.1:
  3.1982802 and 3.2709416 rad (pi + asin(r / D) + asin((r - r_f) / d), was the clamp-and-back drawing's). Cycle
  verdicts all pass; settling, largest and least belt tension before -> after: screw portal 22.1 -> 27.4 um,
  330.5 -> 374.3 N, 181.1 -> 172.9 N; C portal 34.0 -> 34.9 um, 365.7 -> 422.0 N, 168.1 -> 146.8 N; five-axis
  33.6 -> 35.3 um, 351.5 -> 362.7 N, 234.2 -> 210.8 N; five-axis table 30.3 -> 32.2 um, 343.3 -> 360.4 N,
  261.0 -> 248.5 N. The softer return sections raise the following error (validation.md's friction feedforward table,
  re-run: screw portal on 99.5 -> 152.3 um, C portal off 177.4 -> 253.1 um), within every verdict. The screw portal
  and the five-axis files have spans since 25 November.
- The XYZ portal draws its loops so too (section 4: its X and Y belts loops by length without a far idler, its Z pulley
  at its `at_m`, not on the Y carriage): far_x on the frame, far_y on the bridge, far_z on the Y carriage 0.5 m above
  the Z pulley, which rides on the Y carriage (`body`). The wheels' check covers x2/x, y2/y, z1/z and z2/z (18 sections,
  none of the second sections before; `the_xyz_portals_far_idlers_turn_as_their_belts_run`). Frame angular momentum at
  x 0.5, y 0.25, z 0.1, vz 0.2 m/s: [0.17606, -0.34946, 0] -> [0.175, -0.347264, 0] N m s, the hand value to 1e-12
  (`the_xyz_portals_frame_momentum_with_its_z_belt_by_hand`: the slide's y m vz and -x m vz, the Z pulley's and
  rotor's (J_p + i J_r) vz / r about +y, the runs' mu vz (L1 e1 + L2 e2 + L3 e3)). The section lengths, modes and cycle
  verdicts do not change (verdicts identical, base compliance off).

- An obstacle's push at the tool for the linkage, spatial delta and scissor machines (section 4's row: pushed at the
  motors), and with them the D2, D3 and D4 crates, whose arms they are (22 November): `set_tool_force` puts J^T F on
  the arms in their equations of motion only (`push`: the rigid solve and the elastic derivatives; not the feedforward
  or the state at rest, as the machine files' process force and push; the spatial delta P^T F in `joint_load`, with
  bending arms in `distal` on the elbows' angles and moves beyond the tubes; the scissor's h' F), and the push into the
  frame momentum's outside force; the D4 forwards x, y, z to its arms and puts c on its turn. Files
  (`the_linkage_delta_and_scissor_files_are_pushed_at_their_tool`, fails without: planar delta 0.364 mm deep against
  F / k 0.123 mm): depth F / k to 1e-5 (planar delta 0.1219 mm at 1219 N, D3 0.1500 mm at 1500 N, scissor 2.827 mm at
  28.27 kN), the push's power F . v to 1e-7 as shipped, rigid without the gearbox loss and with the D3's arms bending;
  budgets 2.2e-6 (planar delta), 1.1e-6 (D3) and 2.3e-4 (scissor) of the supply, the same moves without contact
  9.1e-6, 3.5e-5, 2.8e-7: on the deltas the brief's 1e-6 is the integration's floor, not the push's. The scissor's
  2.3e-4 is the integration's too: holding 28 kN against the ceiling its gearbox's efficiency changes between driving
  and driven back within 0.5 W (`Gearbox::loss_factor`'s fade), a few mm/s of the platform at that force, which 4
  substeps of 15.6 us do not follow: 1.2e-4 with 8 substeps, 6.9e-6 with 16, 4.2e-8 with 32 and 64, 4.6e-8 with 4 and
  the gearbox efficiency off. The test runs it with 32 and holds every file's budget to its no-contact move's (or
  1e-6); the shipped file keeps 4 (32 makes its verdicts 5.6 times slower: 3.9 s against 21.5 s). Crates (`collision.rs`, no longer ignored): D2 98.07 um at 980.7 N, budget 6.9e-9, D3
  111.5 um at 1115 N, 9.1e-6, D4 111.8 um at 1118 N, 8.1e-6 of the supply and potential energy.

- The T-gantry file's tilting runs on the beam mode (section 4: their angular momentum at the run's middle): a point at
  the share xi of the way from the post's pulley f to the carriage end c goes down by xi w, so the run's angular
  momentum from w' is its weight times w' / 2 at f + 2/3 (c - f), the crate's weighted point; the file now takes it
  there (`run_ends`, the end that rides on the beam's axis is c). Beam mode alone, w' = 1 m/s, x = 0: about y 2.8949 ->
  2.8739 N m s against the crate's 2.8711; what was left was the idlers' spacing d = 0.042 m, which the crate did not
  have, (2/3) mu d (sx - 2 x) w' to rounding at x = 0, 0.5 and 1 (since 22 November the crate has it: equal to 1e-12)
  (`the_t_gantry_files_tilting_runs_turn_with_the_beam_as_the_crates`, fails without: 2.3e-2 off). The belt's angular
  momentum about x and z: the file drew its pulleys and idlers 0.02 m in front of the bodies (clamp at y = 0, wheels at
  -0.02: the belt bent out of its plane), now in the bodies' plane: 1.1e-3 -> 7e-19 N m s about x over the cycle,
  tested to 1e-12. About y 1.29e-3 stayed (the drawing's heights against the crate's path); since 22 November the
  crate takes the idlers' spacing (the tilting runs' carriage end at xc -+ d) and their heights (the horizontal
  runs at h -+ (r + r_idler)): 1.1e-16 N m s (section 4's fixed list).

- The angular momentum of the T-gantry crate against its file (section 4: not compared, different origins and belt-run
  geometry). Compared now over 1 s of the default cycle, every 50 steps, both about the place of the Z axis's centre of
  mass at z = 0 under the carriage at x = 0 (the crate's tool frame, which the file's bodies share). One difference was
  a body's place: the file put the carriage at the Z axis's height, the crate z_com_drop (0.3 m) above it, so the file's
  angular momentum about y lacked 0.3 m x 4 kg x vx and its first moment 1.2 kg m. A body's `offset_m`, before refused
  off rotary axes, may now set a constant offset on straight axes (only the frame momentum takes it: the mass matrix,
  gravity and the drawing do not change), and the file's carriage has [0, 0, 0.3]. With effects.belt_mass off the two
  agree to rounding (1e-16 N m s), the linear momentum and the first moment with the belt too. The belt's angular
  momentum stays counted differently (section 4's row: the file at the runs' drawn places, the crate by its path):
  1.3e-3 N m s about y and 1.1e-3 about x at up to 0.25 m/s. Test `the_t_gantry_file_has_its_crates_angular_momentum`
  (fails without the carriage's offset). Since 22 November the offset names its one source,
  `offset_m = [0.0, 0.0, "geometry.z_com_drop_m"]` (a point's entries may each be the path of a number, as a number
  field's; the crate reads the same key): with z_com_drop moved to 0.45 m crate and file still agree to 1e-16; with the
  literal 0.3 the test fails (first moment along z 3.65 against the crate's 4.25 kg m).

Fixed after the list of 17 November (in main, 20 November):
- The warm start for a motor near its limit (1FK2104-4AF on the EXCT-30) converges; a cycle that repeats
  only every second pass is named by the `thermal-cycle-repeat` verdict.
- A target the machine cannot reach is refused with the segment and the machine's own reason
  (732420e1; the linear delta at +20°: a rod would stand steeper than its joints allow).
- The least belt tension prints as `belt-least-tension`; the optimiser example reads 40 + 834.
- Stale comments: the five-bar's SP100 gearboxes, the palletiser's efficiency torque, the line module's
  loss label (c5fafd68).
- Machine files' `[screw_*]` tables carry `friction_coefficient` (3c0c73b6).
