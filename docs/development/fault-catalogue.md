# Fault catalogue (the column Status says what is built)

Every error, wear and failure that could change what a machine does, collected before any design. The point is
completeness: the next step (sorting, picking what to build) comes after. Written 2026-12-12.

## How to read it

Each row: **fault** | **what happens physically** | **where it would enter the model** (an existing parameter or effect
where there is one, `NEW` where the model has nothing to hang it on) | **what the user sees**.

The last column, **Status**, says what the code has of the row (checked against `crates/sim-components/faults.toml`,
`wear.toml`, `inject.rs` and the machines' `fault_parts`): `built: part/kind` names the fault as `--fault PART:KIND` or
`[[fault]]` takes it (`motor.<id>` is a motor's id; where a row is only partly covered, the rest follows as `not built: ...`);
`refused: key` is a fault the engine deliberately refuses with that message; `not built` is nothing yet, with the phase of
[fault-implementation-plan.md](fault-implementation-plan.md) in brackets where the plan names one (`not built (Phase 4)`), and the
reason where the plan leaves the row out.

Kinds, to sort by later:

- **P** parametric degradation: a number in the config drifts (friction up, stiffness down). Cheap: a scale factor on a
  config key, often over time.
- **S** sudden or discrete failure: a part is gone from one time on (belt torn, arm broken). Needs a state change in
  the model mid-run, usually a new mode.
- **I** intermittent: comes and goes (a loose connector, a belt skipping a tooth).
- **X** external or environmental: not the machine's part (supply sag, temperature, a collision, a bad payload).
- **M** measurement or control: the sensor, drive or PLC lies or lags, the mechanics are fine.

Existing hooks worth knowing (so a fault can reuse them): `effects.*` switches (one per effect, house rule 7),
`drive_monitoring` and fault reactions (`fault.rs`: following-error window, standstill window, motor blocked, torque band;
OFF1, OFF3, STO, current limit), `belt_tooth_jump`, `belt_slack`, `holding_brake`, `crash` and obstacles,
`thermal_*`, `lead_error`, `gearbox_backlash` and `_stiffness_curve`, `hard_stops`, `sensor_noise`, `encoder_resolution`,
`fieldbus_delay` and `_jitter`, `drive_delay`, `dc_link`, the verdicts and the budgets that tell something is wrong.

---

## 1. Belts, pulleys, tensioners (T-gantry, single axis, CoreXY, H-bot, belt portals, delta belt axes, winder web)

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| Belt torn (clean break) | belt force goes to zero at one instant; the carriage is free, the motor runs unloaded | NEW: section stiffness and damping to 0 at time t (the belt-section model already has states per span) | motor overspeed, following error trips, carriage coasts or falls | built: `belt/cut` (all belts of a machine), T-gantry `belt.1`..`belt.3/cut` |
| Belt torn at one end only (hangs from clamp) | one span lost, the other still pulls | NEW: per-span cut | one-sided drive, yaw on a gantry | built: T-gantry `belt.1`..`belt.3/cut` (per section); other machines cut every belt together |
| Belt partly cut / frayed edge | stiffness down a few percent, tooth-load capacity down | `belt` stiffness scale, NEW capacity | more elastic, earlier tooth jump | built: `belt/softening` (stiffness), `belt/tooth_wear` (tooth load capacity) |
| Cord (tension member) broken inside the belt, belt not parted | local stiffness drop, a stiffness dip as it passes pulleys (once per revolution) | NEW: periodic stiffness dip | torque and position ripple at belt-pass frequency | built: `belt/cord_break` (the carriage stands off over that place of the travel: on a clamped belt a spot of the belt comes back at the same place) |
| Belt tension too low (never retensioned, creep) | slack span, tooth jump, backlash up, resonance down | `belt_slack`, pretension scale | jump, lost steps, lag | built: `belt/pretension_loss` |
| Belt tension too high (over-tightened) | bearing loads up, friction up, life down | pretension scale, pulley bearing drag | torque up, bearing life verdict fails | built: `belt/over_tension` (the bearing-load and life part follows from the config) |
| Belt stretch with age / elongation | pretension falls over time, lead of the axis changes | `belt_stretch` (exists), NEW age drift | accuracy loss, tooth jump | built: `belt/pretension_loss`; age through `maintenance.hours` |
| Belt hardening (cold, age) | stiffness up, damping down | stiffness and damping scale | ringing | built: `belt/hardening` |
| Belt softening (heat, oil, ozone) | stiffness down, damping up | same | slower settling | built: `belt/softening` |
| Tooth shear (several teeth stripped) | belt skips and cannot carry torque at that spot, once per revolution | `belt_tooth_jump` (exists), NEW: a bad spot | position steps, bursts | built: `belt/tooth_shear` (teeth stripped everywhere), `belt/bald_spot` (a stretch without teeth: it slips only while that lies on the pulley, at `position_m`; on a clamped belt that place of the travel, not once per revolution) |
| Single tooth jump (random) | belt moves one pitch against the pulley | `belt_tooth_jump` (exists) | position error of one pitch | built: `belt/tooth_skip` (single axis with `belt_tooth_jump`: one pitch at once, from severity 0.5) |
| Belt wears the flanges / side wander | belt rubs on the pulley flange, friction up, dust | `belt_run_offset` (exists), friction | extra drag, heat | built: `belt/flange_rub` (the flange's friction, and the side load on the pulley's bearing) |
| Belt crowned wrongly, rides off the pulley | tracking away until it climbs the flange | NEW | sudden friction, jam | built: `belt/tracking_off` |
| Belt contaminated (oil, dust, ice) | friction on idlers changes; tooth meshing noise | idler friction scale | torque up | built: `friction/lubrication_loss` (idler friction), `belt/foreign_body` (dirt in the teeth), `belt/contaminated` (the torque that swings with every tooth) |
| Belt foreign object between belt and pulley | tooth pitch error spike once per revolution | NEW pulse | position bump | built: `belt/foreign_body` (in the belt, at its place of the travel), `pulley/foreign_body` (stuck in the pulley, once per revolution) |
| Pulley tooth wear (pulley, not belt) | backlash up, tooth-meshing effect worse | `tooth_meshing`, `belt_tooth_stiffness` | noise, lost accuracy | built: `belt/tooth_wear` (tooth stiffness and jump pull), `pulley/bore_wear` (the lost motion) |
| Pulley loose on shaft (set screw / clamp, key sheared) | the motor turns, the pulley slips or lags | NEW: shaft-hub stick-slip with a torque limit | torque limit hit, then position runs away | built: `pulley/slip`, one drive `pulley.<motor>/slip` |
| Pulley bore wear (fretting) | lost motion at reversals | NEW backlash in the hub | reversal error | built: `pulley/bore_wear` |
| Idler seized | one idler stops turning, belt drags over it | `idlers` friction to a stuck value | heat, torque up, then belt wear | built: `idler/seized` |
| Idler bearing worn / rough | friction up, once-per-revolution ripple | `idlers` friction + ripple | torque ripple | built: `friction/lubrication_loss` (idler friction), `idler/bearing` (the ripple at the outer race's frequency) |
| Idler shaft bent / eccentric | belt length oscillates once per revolution | NEW | periodic position error | built: `idler/eccentric` (a torque once per revolution of the idler), `idler/runout` (the belt's length, and with it the carriage) |
| Tensioner spring fatigue or lost preload | tension falls | pretension scale | as slack belt | built: `belt/pretension_loss` |
| Tensioner stuck (cannot follow thermal growth) | tension swings with temperature | `thermal_growth` + pretension | drift | built: `belt/tensioner_stuck` (the strain the tensioner did not follow, on the pretension) |
| Belt clamp (carriage fixing) loosened | belt slips against the carriage, lost motion | NEW stick-slip clamp | position error, bangs at reversal | built: `clamp/slip`, one section's end `clamp.<n>/slip`, `clamp/plate_loose` (the plate slides both ways and bangs at the reversal) |
| Belt clamp pulled out (one end) | one end of the belt free | = torn at one end | | built: T-gantry `belt.1`..`belt.3/cut` (the one end that lets go is a section torn) |
| Wrong belt fitted (pitch, width, stiffness class) | different rate, capacity | belt article swap (catalogue exists) | verdicts | built as its stiffness: `belt/softening`, `belt/hardening`; a wrong pitch does not mesh at all: no kind |
| Belt too short or too long by a tooth (build error) | pretension off, travel offset | pretension scale, offset | | built: `belt/tooth_short`, `belt/tooth_long` (the pretension; the axis is homed afterwards, so no travel offset) |
| Pulley mounted out of line (misaligned) | belt tracking, side load, friction | `belt_run_offset` | wear, noise | built: `pulley/misaligned` (the flange rubs once per revolution; the side load on its bearing, in the bearing's life) |
| Dual-belt axes: the two belts differ in tension (gantry yaw) | uneven drive of a bridge, yaw | `gantry_yaw`, `bridge_skew` (exist) | skew, binding | built: `belt.<section>/pretension_loss` on machines from files (a loop's sections one by one) |
| CoreXY: one belt slack or one motor lost | the other belt drives alone, diagonal error | NEW | path shears | built: `motor.<id>/magnet_loss` (a motor lost), `belt.<section>/cut` and `/pretension_loss` (one belt); an H-bot has one belt only |
| H-bot / CoreXY frame racking | pulleys move relative to each other | `frame_compliance` scale | path error | built: `structure/loosening` (frame stiffness) |
| Winder: web break | web force goes to zero, the roll runs free and the dancer hits its end | NEW: web span cut | dancer slams, roll overspeed | built: `web/break` |
| Winder: web slack / wrinkles | tension falls | `web_stretch`, `tension_taper` | | built: `web/slack` (the tension setpoint's share left), `web/wrinkled` (part of the width carries) |
| Winder: roll out of round, core eccentric | inertia and radius oscillate once per revolution | NEW | tension ripple | built: `roll/out_of_round` (a torque once per revolution of the roll), `roll.unwind/eccentric` and `roll.rewind/eccentric` (the radius itself) |
| Winder: splice passing | a thick spot in the web | NEW pulse | tension spike | built: `roll/splice` (a jolt once per revolution of the roll it is wound on) |
| Winder: web slips on a roller | web speed differs from roller speed | NEW slip | tension error | built: `web/slip` (the dancer's roller; the winder's one roller with an inertia of its own) |

## 2. Gearboxes (planetary, strain wave, worm, cycloidal, belt-driven reduction)

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| Backlash grown with wear | lost motion up | `gearbox_backlash` scale | reversal error, limit cycles | built: `gearbox/backlash_growth`, `gearbox/backlash_onset` |
| Torsional stiffness down (cracked tooth, loose flexspline bolts) | softer drive train, resonance lower | `gearbox_stiffness_curve` / stiffness scale | ringing, settling fails | built: `gearbox/stiffness_loss` |
| Efficiency down (grease thickened, grease gone, wrong grease) | friction and drag up | `gearbox_efficiency`, `gearbox_drag`, `gearbox_mesh_friction` | torque and heat up, thermal verdicts | built: `gearbox/efficiency_loss`, `friction/lubrication_loss` |
| Cold grease (start-up in cold) | drag up, then falls as it warms | `gearbox_drag` + temperature | start-up torque | built: `ambient/drop` (needs `effects.thermal_feedback`; with `effects.part_heating` it warms again) |
| Grease leaked, running dry | friction jumps, runaway wear | step in drag | heat, then seizure | built: `friction/lubrication_loss` and `gearbox/efficiency_loss` with `ramp_s` 0 (a step) |
| Oil level low or overfilled | churning losses | drag scale | heat | built: `friction/lubrication_loss`, `gearbox/efficiency_loss` |
| Tooth broken or chipped (one tooth) | a torque or position dip once per revolution of that gear | NEW periodic lost-motion pulse | position glitch, noise | built: `gearbox/broken_tooth` (sun), `gearbox/broken_ring_tooth` |
| Several teeth stripped | gearbox slips under load | NEW: torque limit with slip | runaway | built: `gearbox/teeth_stripped` |
| Gearbox seized (locked output) | output stops, motor stalls | = hard stop with the gear ratio | motor blocked, trip | built: `gearbox/seized` |
| Gearbox half-seized (rises with time) | friction ramp to seizure | drag ramp | creeping torque rise | built: `friction/lubrication_loss` with `ramp_s` (up to 3 times); `gearbox/seized` is the whole seizure |
| Flexspline fatigue crack (strain wave) | stiffness falls, then fracture | stiffness scale, then S | sudden loss | built: `gearbox/stiffness_loss` (the crack), `coupling/shear` (the fracture) |
| Circular spline wear | hysteresis and lost motion up, once-per-rev ripple | `gearbox_lost_motion` | ripple | built: `gearbox/backlash_growth` (hysteresis), `gearbox/spline_ripple` (the ripple) |
| Wave generator bearing worn | friction ripple up | NEW | noise, torque ripple | built: `friction/lubrication_loss` (friction), `gearbox/wave_generator_worn` (the ripple) |
| Strain wave: input speed above rating | heating, life down | existing life check | `strain-wave-life` | no physics fault: the verdict `strain-wave-life` judges it |
| Strain wave: ratcheting (tooth skip) under overload | output skips a tooth pitch relative to input | NEW | position offset after overload (like belt jump) | built: `gearbox/ratcheting` (every elastic drive with a strain wave gear: over the limit the teeth ride to the next mesh, pi / ratio of the output each), `gearbox/tooth_skip` (the event by itself, on the single axis) |
| Worm: self-locking lost with wear | back-driving becomes possible | `screws_and_worms_driven_back` efficiency | load drops when stopped | built: `worm/self_locking_lost` |
| Worm: wheel wear (bronze) | backlash up, efficiency down | both | | built: `worm/self_locking_lost`, `gearbox/backlash_growth`, `gearbox/efficiency_loss` |
| Gearbox mounting loosened | the case rotates a little, the base compliance goes up | `base_compliance` scale | extra lost motion | built: `structure/loosening` (base stiffness) |
| Output seal worn, contamination | friction up, ingress | drag scale | | built: `friction/lubrication_loss` |
| Coupling between motor and gearbox: jaw or bellows damaged | stiffness down, backlash, ripple | NEW coupling stiffness | resonance moves, lost motion | built: `gearbox/stiffness_loss`, `gearbox/backlash_growth`, `coupling/misaligned` (twice per revolution) |
| Coupling slips (clamp loose) | motor turns, shaft lags | NEW (as pulley loose on shaft) | | built: `coupling/slip` |
| Coupling sheared | motor free, load free | S: torque to zero | motor overspeed, load drops or coasts | built: `coupling/shear` |
| Wrong gear ratio fitted | speed and torque scale wrong | ratio | whole run | built: `gearbox/wrong_ratio` (0.8 of the ratio the controller counts on; refused behind a stepper) |
| Gearbox thermal runaway | efficiency drops with temperature, which heats more | `thermal_feedback` (exists) with fault | heat verdict | built: `cooling/fouling`, `ambient/rise` (the heat); the runaway itself is the existing `thermal_feedback` |

## 3. Ball screws, lead screws, racks, linear guides

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| Screw preload lost (balls worn) | backlash up, stiffness down | `screw` preload, nut stiffness | lost motion, ringing | built: `screw/preload_loss`, `screw/nut_wear` |
| Preload too high (wrong nut or thermal) | drag up | `preload_drag` scale | heat | built: `screw/preload_high` |
| Screw lead error grows (wear, thermal) | position error with travel | `lead_error` (exists), scale or ramp | accuracy | built: `screw/lead_error` |
| Thermal growth of the screw (no compensation) | travel scale drifts | `thermal_growth` | drift | built: `ambient/rise` heats a machine with `thermal_growth`; the growth itself is not a fault kind |
| Ball return tube jam / ball recirculation fault | friction spike once per ball pass, or jam | NEW pulse, or S jam | stick, trip | built: `screw/ball_return` (the ripple at the ball pass), `screw/seized` (the jam) |
| Ball nut seized | the nut locks on the screw | S: hard stop | blocked, trip | built: `screw/seized` |
| Screw pitting (spalling) | drag ripple at ball pass frequency, rising | NEW ripple | torque ripple, life check | built: `screw/pitting` |
| Screw bent | once-per-revolution lateral and axial error, critical speed down | NEW, critical speed scale | speed limit hit, vibration | built: `motor.<id>/eccentric_load` (the torque once per revolution), `screw/bent` (the shaft swings out towards its critical speed and takes the drive's power) |
| Screw support bearing worn | stiffness down, friction ripple, axial play | `screw_stiffness_with_position` scale, friction | | built: `screw/nut_wear` (bearing stiffness), `screw/support_bearing` (the ripple), `screw/bearing_play` (the axial play) |
| Fixed bearing loosened (axial play) | axial lost motion | NEW axial backlash | reversal error | built: `screw/bearing_play` |
| Screw shaft contaminated (chips) | drag spikes, wear | friction noise | | built: `screw/drag_up` |
| Lubrication loss | friction up, then wear | `guide_friction`, drag scale | `screw-life` falls | built: `friction/lubrication_loss`, `screw/drag_up`, `guide/friction` |
| Screw coupling loosened or sheared | = coupling faults above | | | built: `coupling/shear`, `coupling/slip` |
| Screw nut loose in carriage | lost motion | NEW | | built: `screw/nut_loose` |
| Screw cover / bellows torn | contamination → wear | none directly | | no kind of its own: its effect is `screw/drag_up` and `friction/lubrication_loss` |
| Rack: tooth wear, backlash up | lost motion | rack backlash scale | | built: `rack/backlash_onset`, `rack/stiffness_loss` |
| Rack: tooth broken | position glitch at that place | NEW positional pulse | | built: `rack/broken_tooth` |
| Rack: pinion loose | slip | NEW | | built: `pinion/slip` |
| Rack: segment joint misaligned | step in the pitch at a joint | NEW positional error | jolt at a position | built: `rack/segment_joint`; the pitch error along it: `rack/pitch_error` |
| Rack: dirt on tooth flanks | friction and noise | drag | | built as friction at a place: `guide/dirt` |
| Guide: friction up (no lube, dirt, rust) | Coulomb and breakaway up, more stick-slip | `guide_friction`, `slide_presliding` | following error, stick-slip | built: `guide/friction`, `friction/lubrication_loss` |
| Guide: friction very high at one place (dent in rail) | position-dependent friction | NEW positional friction map | trips at one spot | built: `guide/dent`, `guide/dry_zone`, `guide/dirt` (at `position_m`) |
| Guide: carriage seized (one of four blocks) | a block locks; binding and torque | NEW | stall | built: `guide/seized` (the whole guide), `guide/block_seized` (one block of four, as friction) |
| Guide: ball chain broken | friction jumps, play | friction scale | | built: `guide/friction` |
| Guide: preload lost, play | clearance, rocking | NEW play | rattle | built: `guide/play` |
| Guide: rail loose or twisted | straightness error with travel | NEW straightness map | pose error | built: `guide/rail_bowed` (a loose rail's clearance: `guide/play`) |
| Guide: rail joint step | jolt at a place | NEW | | built: `guide/rail_step` |
| Guide: seal dragging (new seal) | extra drag | `seal_drag_n` scale (exists) | torque up | built as the guide's friction: `guide/friction` |
| Guide: sag of a long unsupported rail | `beam_sag` (exists) scale | | | built: `guide/rail_sag` |
| Linear motor: magnet track contaminated by iron chips | attraction force noise, dragging | `linear_motor` attraction scale | | built: `linear_motor/chips` |
| Linear motor: magnet loss (demagnetised or cracked) | force constant down locally | force constant scale, positional | force dips | built: `motor.<id>/magnet_loss` (the motors the track lists); `segment.<n>/force_loss` (per coil segment, by the share of the magnet plate over it) |
| Linear motor: air gap changes | attraction force and force constant | NEW gap | | built: `linear_motor/gap_closed`, `linear_motor/gap_opened` (the attraction on the guide, and the force constant with its root) |
| Linear motor: cable and cable chain stiff / fatigue | `cable_chain` force up, then broken conductor | `cable_chain` scale, S | force, then loss of encoder or power | built: `cable_chain/stiffening`, `cable_chain/snag` (at a place), `motor.<id>/encoder_freeze` and `supply/outage` (the broken conductor) |

## 4. Motors and windings

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| Torque constant lower (magnet demagnetisation from heat or overcurrent) | torque per amp down, back-EMF down | `torque constant` scale, `magnet_temperature` (exists) | tracking error, current up | built: `motor.<id>/magnet_loss` |
| One phase open (broken winding or cable) | torque ripple at electrical frequency, torque down by ~sqrt(3)/... | NEW: phase mask in the winding model | big ripple, current limit | built: `motor.<id>/phase_open` (stepper and induction motor), `motor.<id>/phase_lost` (a servo's, at the torque's level) |
| One phase shorted to another (turn-to-turn short) | local heating, unbalanced torque, ripple | NEW | heat, trip | built: `motor.<id>/turn_short` (the shorted turns' drag and heat; two phases shorted in the drive's own protection: `ground_short`) |
| Winding resistance up (bad solder joint, hot) | voltage drop, power loss | winding R scale (`winding_heating` exists) | limits earlier | built: `motor.<id>/winding_resistance_up` |
| Winding to ground short | drive trips, torque lost | S | ground fault trip | built: `motor.<id>/ground_short` |
| Insulation ageing | not visible in dynamics; failure later | none until S | | no physics fault before it fails: no dynamic effect |
| Cooling failed (no airflow, blocked fins, fan stopped) | thermal resistance up | `motor_thermal_nodes` scale | overheating, derating | built: `cooling/fouling` |
| Ambient too high | thermal margin falls | `temperature` ambient | | built: `ambient/rise` |
| Motor bearings worn | friction ripple, noise, heat | `motor_friction` + ripple | | built: `friction/lubrication_loss` (motor friction), `bearing/outer_race`, `inner_race`, `ball`, `cage` (the ripple) |
| Motor bearings seized | motor locks | S | blocked | built: `gearbox/seized` (the motor's bearing friction) |
| Rotor out of balance | once-per-revolution force | NEW | vibration | built: `motor.<id>/eccentric_load` (as a torque once per revolution) |
| Rotor magnets loose | cogging changes, torque ripple | `detent_torque`, `torque_ripple` scale | ripple | built: `motor/cogging_up`, `motor/commutation_error` |
| Cogging torque up (damaged rotor) | `detent_torque` scale | | | built: `motor/cogging_up` |
| Brake not releasing (holding brake stuck on) | brake drag against motor | `holding_brake` NEW state | motor blocked, heat | built: `brake/stuck_closed` |
| Brake not engaging (worn, oil on pads) | load falls when drive is off | `holding_brake` torque scale to 0 | **vertical axis falls**, big case for Z axes and arms | built: `brake/stuck_open` |
| Brake dragging partly | extra friction | brake drag | | built: `brake/dragging` |
| Brake engage / release delay changed | falls a little before it holds | `brake_delay` exists | stopping distance | built: `brake/engages_late`, `brake/releases_late` |
| Stepper: missed steps | open loop loses sync under overload | `stepper` (exists), NEW fault inject | position error with no sensor | built: `motor.<id>/phase_open`, `motor.<id>/current_limit` (a load beyond the holding torque makes it miss steps) |
| Stepper: resonance band, wrong current setting | stall in a band | `stepper` current scale | stall | built: `motor.<id>/current_limit` |
| Stepper: driver overheat reduces current | torque falls | NEW | | built: `motor.<id>/drive_fan_stopped` (the drive's heat sink warms and takes the current back), `motor.<id>/current_limit` |
| Induction motor: broken rotor bar | slip-frequency ripple | NEW | | built: `motor.<id>/rotor_bar_broken` |
| Induction motor: supply phase loss | single-phasing | `motor.<id>` / `phase_open` (built) | | built: `motor.<id>/phase_open` (induction motor) |
| Motor connector loose (intermittent) | I: torque drops out | NEW intermittent mask | jerks | built: `motor.<id>/current_limit` or `magnet_loss` with `pattern = "intermittent"` |
| Wrong motor phase order | motor runs backward, or wrong direction | NEW sign flip | reversed axis | built: `motor.<id>/phases_swapped` (a stepper and an induction motor run backwards, a servo shakes) |
| Motor and encoder offset wrong (commutation angle error) | torque drop and ripple, current up | NEW commutation offset | inefficient, ripple, could run away | built: `motor/commutation_error` (the ripple), `motor.<id>/commutation_offset` (the torque lost) |

## 5. Drives, power supply, DC link, braking

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| Mains sag (brown-out) | DC link voltage drops, voltage limit lowers, speed ceiling falls | `dc_link`, `voltage_limit` | speed limited, lag | built: `supply/mains_sag` |
| Phase loss on the supply | DC link ripple, power limit down | NEW | power limit | built: `supply/phase_loss` |
| Mains over-voltage | braking chopper active, trips | `dc_link` | | built: `supply/mains_high` |
| Braking resistor failed (open) | regen energy cannot go, DC link rises, trips | `braking_resistor_heating`, `dc_link` NEW | overvoltage trip on decel | built: `dc_link/resistor_open` |
| Braking resistor too small / fouled | resistor overheats | resistor scale | thermal | built: `dc_link/resistor_undersized`, `dc_link/resistor_fouled` |
| DC link capacitors aged (capacity down, ESR up) | ripple, higher bus swing | `dc_link` capacitance scale | | built: `dc_link/capacitor_ageing` |
| Shared DC link: another drive pulls power | `shared_dc_link` | | | no physics fault: an operating state, `effects.shared_dc_link` has it |
| Regen supply failure | = no regen path | `regenerative_supply` off mid-run | | built: `supply/regen_failed` |
| Drive current limit reduced (thermal derating, wrong parameter) | torque ceiling down | `drive_current_limit` scale | accel too high for the drive, trips | built: `motor.<id>/current_limit` |
| Drive overload (I²t) early | `drive_overload` reduced | | | built: `motor.<id>/overload_early` |
| Drive output transistor failure (one leg) | = open phase | motor phase fault | | built: `motor.<id>/transistor_open` (a servo's: the half waves of one sign), `motor.<id>/phase_open` (both transistors of a leg, stepper and induction motor) |
| Drive amplifier gain drifts | current loop gain off | current-loop gain scale | | built: `motor.<id>/current_gain_low`, `current_gain_high` |
| Amplifier dead band / backlash grows | crossover distortion | `amplifier_backlash` scale | small-signal ripple | built: `motor.<id>/amplifier_dead_band` |
| Gate driver glitch | torque spike | NEW | | built: `motor.<id>/gate_glitch` |
| Controller gains wrong (bad parameter set loaded) | velocity or position loop too soft or too stiff | velocity/position gain scale | ringing or sag | built: `motor.<id>/loop_gain_low` (too soft), `loop_gain_high` (too stiff) |
| Cooling fan of the drive stopped | drive thermal runaway | NEW | | built: `motor.<id>/drive_fan_stopped` |
| Safety relay (STO) triggers | STO mid-run, coasting | `fault_reaction = sto` forced | the stop | built: `supply/outage` (drives disabled, brake engages) |
| Fault reaction misconfigured (OFF3 time too long) | stopping distance too long | existing, a user setting | | no physics fault: a config setting |
| Drive-to-drive sync lost (one drive drifts) | different delays | `drive_delay` per axis | path error | built: `motor.<id>/sync_lost` |

## 6. Sensors and measurement (the control sees something else than the mechanics)

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| Encoder offset (slipped on shaft) | measured position off by a constant | NEW offset | whole axis off, homing wrong | built: `motor.<id>/encoder_offset` |
| Encoder resolution lost (dirty, glitches) | quantisation | `encoder_resolution` exists | | built: `motor.<id>/encoder_resolution_loss` |
| Encoder counts lost (noise, unplugged) | position drifts | NEW dropout | | built: `motor.<id>/encoder_freeze` (with `pattern = "intermittent"` a dropout) |
| Encoder signal noise | `sensor_noise` exists | | jitter | built: `motor.<id>/encoder_noise` |
| Encoder eccentricity (disc off centre) | once-per-revolution error | NEW | periodic error | built: `motor.<id>/encoder_eccentricity` |
| Encoder disc cracked or dirty | glitches | NEW | | built: `motor.<id>/encoder_noise` (glitches as noise) |
| Encoder cable cut | position freezes or flies, drive trips | S | | built: `motor.<id>/encoder_freeze` (from severity 0.5 the reading holds) |
| Encoder drops out and back (cable, connector) | I: dropouts | NEW | | built: `motor.<id>/encoder_freeze` with `pattern = "intermittent"` |
| Linear scale (second encoder) dirt | load-side measurement off, `load_encoder` | NEW | | built: `load_encoder/dirt` (lines lost at one place), `load_encoder/offset` |
| Resolver / sin-cos errors (amplitude, phase) | interpolation error, periodic | NEW | | built: `motor.<id>/resolver_mismatch` (twice per electrical revolution) |
| Hall sensor wrong (commutation) | torque ripple | NEW | | built: `motor.<id>/hall_stuck` (one of three sensors), `hall_steps` (the six steps of sound ones), `commutation_offset` (all of them turned) |
| Temperature sensor wrong | thermal protection too late or too early | NEW | | built: `motor.<id>/temperature_sensor_high`, `temperature_sensor_low` |
| Limit or reference switch stuck, lost, or moved | homing wrong, over-travel | NEW | position origin wrong | built: `reference_switch.<axis>` and `limit_switch.<axis>`, each `moved`, `stuck`, `lost` |
| End-stop switch fails | crash (we have `hard_stops` and `crash`) | link to `crash` | | built: `limit_switch.<axis>/lost` (the axis runs on, into its stop with `effects.hard_stops`) |
| Current sensor offset or gain error | torque error, ripple | NEW | | built: `motor.<id>/current_offset`, `current_gain` |
| Force or tension sensor (winder) drifts | tension control off | NEW | | built: `dancer/sensor_drift` |
| Fieldbus delay up or jitter up | `fieldbus_delay`, `fieldbus_jitter` exist, scale up | | lag | built: `fieldbus/latency` |
| Fieldbus frames lost | NEW | | stale setpoints | built: `fieldbus/frame_loss` |
| PLC cycle time too slow | | | | built: `fieldbus/plc_slow` |
| Clock drift between controller and drive | | | | built: `fieldbus/clock_drift` |

## 7. Structure, frame, base, joints (serial arms, SCARA, palletiser, gantries)

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| **Arm link broken** (fracture at a section) | link mass beyond the break detaches, lever lost | NEW: link split into two bodies | arm drops, drive blocked or runaway | built: `link.<n>/link_break` on the joint kit's arms (six-axis arms, SCARA, palletiser, arm on track): what is beyond the break falls, the lever is shorter; an upper arm of the D3 and D4: `arm.<id>/arm_break` |
| Link cracked (stiffness down before breaking) | link bending stiffness down | `link_bending`, `link_elasticity`, `arm_bending` scale | sag, vibration | built: `link.<n>/crack` (needs `link_bending`; breaks through above its strength), `structure/loosening` (arm and tool stiffness keys) |
| Link bent (permanent deformation after a crash) | tool pose off by a fixed error | NEW: link offset | accuracy off | built: `link.<n>/bent` (a kink in the link's middle; the controller does not know). It comes on as a fault, not by itself out of a crash |
| Link tube dented or hollow filled | mass, inertia change | `arm_tube_inertia` | | built: `link.<n>/tube_filled` (mass and inertia), `link.<n>/dented` (the bending stiffness; needs `link_bending`); a delta's `upper_arm/tube_filled`, `upper_arm/dented` |
| Link bolts loose | stiffness down, play, clicks | NEW joint stiffness / play | | built: `structure/loosening` (stiffness), `joint/bolts_loose` (the play on the flange's bolts, about the joint and across it) |
| Joint bearing play (worn) | backlash at the joint | `joint_friction`, NEW play | | built: `link.<n>/bearing_play` (a serial arm's joint tips across its axis), `joint/pin_wear` (parallel SCARA, D2) |
| Joint bearing seized | joint locked | S | | built: `joint/seized` |
| Joint friction up | | `joint_friction` scale | | built: `friction/lubrication_loss` (joint friction) |
| Joint hard stop moved, damaged | `hard_stops` | | | built: `stop/moved`, `stop/damaged`, `joint_stop/moved` (stops given as a joint's range); on the linear delta `stop.<n>`, on the crane `stop.x`, `stop.y` (all need `hard_stops`) |
| Joint cable (hose package) stiff or snagged | torque offset by angle, then snags | NEW joint torque map | | built: `hose/stiff`, `hose/snagged` (a moment by the joint's angle, every arm); on machines with a cable chain `cable_chain/snag` |
| Parallelogram bar broken (palletiser, SCARA-like, delta) | flange no longer kept level | `bar_elasticity` to zero for one bar | tilt | built: `bar.2/bar_break` on the palletiser (needs `bar_rocking`); deltas: `rod.<n>/rod_break`, section 8 |
| Bar joint (ball joint) worn: play | rattle, lost motion | NEW | | built: `rod.<n>/joint_worn` on the deltas (D3, D4, linear: the ball in its socket, across the rod too), `bar.<n>/joint_loose` on arms with a bar, `joint/pin_wear` as play at the arm's or leg's drive |
| Bar joint ball socket pulled out | S: the rod is free | NEW | platform collapses | built: `rod.<n>/joint_released` (D3, D4, linear delta); by itself above what a worn joint holds (`joint_worn`) or its springs do (`springs_weak`) |
| Frame bolts loose, base not rigid | `base_compliance` scale | | | built: `structure/loosening` |
| Frame cracked | stiffness down | `frame_compliance` scale | | built: `structure/loosening` |
| Frame thermal growth | | `thermal_growth` | | built: `frame/warmed` (steel or aluminium; the machine's own warming is `effects.thermal_growth`) |
| Floor vibrates, machine moves on feet | base excited | NEW external base motion | | built: `floor/vibrates` (needs `base_compliance`) |
| Machine not levelled | gravity direction in the frame changes | `gravity` direction | | built: `base/not_level` (about x and y alike) |
| Gantry beam sag grows | `beam_sag` scale | | | built: `guide/rail_sag` (the beam's stiffness; needs `beam_sag` or `beam_vertical_mode`) |
| Gantry crossbeam bolt loose | one side lags | `bridge_skew` | | built: `crossbeam/bolts_loose` (needs `gantry_yaw` or `bridge_skew`) |
| Z axis counterbalance (spring, gas strut, weight) failed | gravity load jumps | `[[balancer]]` | vertical axis load doubles or falls | built: `balancer/lost` |
| Gas spring weaker | | | | built: `balancer/weak` |
| Cable chain jams or breaks | force, then loss | `cable_chain` | | built: `cable_chain/stiffening`, `cable_chain/snag` (jam), `motor.<id>/encoder_freeze`, `supply/outage` (the break) |
| Cable break in a moving harness (power, encoder, brake) | S per cable | NEW | specific faults above | built as its effects: `motor.<id>/encoder_freeze`, `supply/outage` |
| Tool or gripper loose on flange | tool offset, rocking | `tool_flex` scale, NEW | | built: `structure/loosening` (tool flex stiffness), `tool/loose_on_flange` (the rocking play; T-gantry and machines from files, needs `tool_flex`); an arm's tool: `link.<n>/bearing_play` of its last link, the same play across the flange |
| Tool collision (previous crash left damage) | persistent offset | `crash` + NEW persistent | | built: `link.<n>/yields` (a crash, or any load above what the link holds, bends it for good; needs `joint_elasticity`), `link.<n>/bent` (bent already) |

## 8. Parallel kinematics (deltas D2, D3, D4, H4, linear delta, tripod, hexapod, hexapod-rotary, parallel SCARA, cable robots)

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| Rod broken (a delta forearm, hexapod leg) | platform loses a constraint, collapses to a mechanism | NEW: remove a kinematic link | platform sags, tilts, goes unstable | built: `rod.<n>/rod_break` on the D3, D4 and linear delta (the platform a free body on the rods left) and on the H4 (one rod: its plate stays held by seven); refused (`error-fault-unknown-part`, no model): D2, tripod, hexapods; an H4 with a second broken rod (`error-fault-not-modelled`) |
| Rod bent | rod length and stiffness change | `link_bending`, `bar_elasticity`, length error | platform pose error and parasitic motion | built: `rod.<n>/bent` (shorter and softer; D2, D3, D4, H4, linear delta) |
| Ball joint worn / loose | play, rattle, then loss | NEW play per joint | | built: `rod.<n>/joint_worn` (D3, D4, linear delta: play, then the joint comes apart), `joint/pin_wear` (D3, H4, D4: the play at the arm's drive) |
| Ball joint seized (stiff) | extra friction, binding, over-constrained | NEW | | built: `rod.<n>/joint_seized` (D3, D4, linear delta); D2 and H4: `joint/seized` |
| Ball joint released (spring holding the rods fails) | rod pops off | NEW S | platform loose | built: `rod.<n>/joint_released` (D3, D4, linear delta); on the H4 the same as `rod.<n>/rod_break`: a rod off its ball carries nothing |
| Spring pair (holding the delta rods) broken or weak | rods rattle, clearance | NEW | | built: `rod.<n>/springs_weak` (D3, D4, linear delta) |
| Bar parallelogram sloppy (loose joint) | platform tilts | `bar_rocking` scale | | built: `bar.<n>/joint_loose` (palletiser, SCARA with a bar; needs `bar_rocking`); a delta's: `rod.<n>/joint_worn` |
| Telescope shaft (D4) jammed or worn | friction and play | `telescope_friction` scale | | built: `telescope/jammed`, `telescope/worn` (play about the shaft) |
| Cardan joint worn (D4) | backlash, ripple | `cardan` NEW play | | built: `cardan/worn` (play; the ripple is `effects.cardan`) |
| One arm's motor, gearbox or encoder dead | that actuator can't hold; the platform goes off | per-actuator faults above | one-arm collapse | built: `drive.<id>/shear`, `motor.<id>/magnet_loss`, `motor.<id>/encoder_freeze` |
| One leg's drive weak | uneven | per-actuator | | built: `motor.<id>/current_limit`, `motor.<id>/magnet_loss` |
| Zero offset of one arm wrong (assembly) | a systematic pose error | NEW per-axis offset | accuracy | built: `motor.<id>/encoder_offset` |
| Arm length error (production) | | NEW | | built: `arm.<motor>/length_error` (D2, D3, D4, H4), a forearm's: `rod.<n>/length_error` |
| Singularity trouble made worse by a play | | condition number | | no physics fault: a property of the pose (the condition number is reported) |
| Hexapod cylinder: screw faults per cylinder | see section 3 | | | built: `screw/*` wear (all cylinders alike, not one) |
| Hexapod crank: link and crank pins worn | | NEW play | | built: `joint/pin_wear` |
| Tripod / delta-linear belts: per-axis belt faults | section 1 per belt | | | built: `belt/*` wear (all belts alike), `belt.<n>/cut` on the linear delta (one section of one column; needs `belt_stretch`) |
| Cable robot: **cable snapped** | one tension goes to zero, the platform loses control | `cable_stretch` stiffness to 0 | platform swings, other cables overloaded | built: `cable/snap` (all cables together), `cable.<n>/snap` (one cable, needs `cable_stretch`) |
| Cable robot: cable slack (winch pays out too much) | tension 0 transiently | `cable_*` | | built: `cable.<n>/slack` (needs `cable_stretch`) |
| Cable robot: cable stretched / creep | length offset, stiffness down | `cable_stretch` scale | | built: `cable.<n>/stretched` (longer and softer; needs `cable_stretch`) |
| Cable robot: cable frayed | strength down | NEW capacity | | built: `cable.<n>/frayed` (stiffness and breaking load: it snaps above what is left), `cable/frayed` (all cables' stiffness). A crane's rope: `rope/frayed` |
| Cable robot: winch drum spooling wrong (cable jumps groove) | length error | NEW | | built: `cable.<n>/spooling` (needs `cable_stretch`) |
| Cable robot: winch brake failed | cable pays out | brake faults | | built: `brake/stuck_open` |
| Cable robot: pulley seized or detached | cable friction, direction wrong | `winch_friction` scale | | built: `winch/friction` (seized), `cable.<n>/pulley_detached` (the cable runs straight from the drum; needs `cable_stretch`) |
| Cable robot: anchor point moved (frame loose) | geometry changes | NEW anchor offset | | built: `cable.<n>/anchor_shift` (needs `cable_stretch`) |
| Cable robot: cable catches on an obstacle | tension spikes | NEW | | built: `cable.<n>/caught` (needs `cable_stretch`) |

## 9. Crane, winder, indexing, cam, special mechanisms

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| Crane rope snapped (one rope of a multi-rope) | load tilts or swings, others overloaded | `rope_stretch` per rope | | built: `rope/parted` (all ropes together) |
| Crane hook block catches | | `hook_block` | | built: `hook/caught` |
| Crane wheel slip / skew (bridge skew) | `bridge_skew` | | | built: `wheel.bridge/slip`, `wheel.side_b/slip` (one side alone; needs `bridge_skew`), `crossbeam/bolts_loose` |
| Crane brake failure | bridge or trolley slides | brake faults | | built: `brake/stuck_open` |
| Crane load swings after emergency stop | `payload_swing` | | | no physics fault: `effects.payload_swing` has it |
| Winder: dancer sticks (friction up) | `dancer_friction` scale | | | built: `dancer/stuck`, `friction/lubrication_loss` |
| Winder: dancer spring or pneumatics fails | dancer drifts to a stop | NEW | | built: `dancer/pressure_lost` (the cylinder's air is gone), `spring/fatigue` (air spring). The rolls are geared to the line's position, so the web goes slack where a dancer loop would let the dancer go to its stop; one that drifts because its sensor does: `dancer/sensor_drift` |
| Winder: roll core slipping | | NEW | | built: `roll.<unwind or rewind>/core_slip` (needs `web_stretch`) |
| Winder: unwinder brake fails | roll coasts, web slackens | | | built: `brake.<unwind or rewind>/stuck_open` (needs `holding_brake`) |
| Geneva / cam indexer: cam follower wear | lift-off, backlash | `follower_lift_off` | | built: `spring/fatigue`, `indexer/play_growth` |
| Cam surface worn | the curve error | NEW cam error | | built: `cam/worn` (disc cam) |
| Cam follower roller seized | friction up | | | built: `guide/seized`, `friction/lubrication_loss` (follower guide friction) |
| Crank-slider: rod bearing worn | slop at the pins, once-per-rev knock | NEW | | built: `rod/bearing_worn` (the pin at the slider) |
| Toggle press: toggle pin worn | stroke changes, lock-up point shifts | NEW | | built: `toggle/pin_worn` |
| Flying saw / knife: blade dull | process force up | `process_force` scale | | built: `process/force_spike` |
| Wafer handler: band (steel belt) broken | forearm loses coupling | `band_elasticity` NEW cut | | built: `band/cut` |
| Wafer handler: band slack | `elbow-band-slack`, `wrist-band-slack` verdicts exist | band pretension scale | | built: `belt/pretension_loss` (the bands' pretension) |
| Wafer handler: wafer slips on the effector | `wafer-slip` exists; friction down | NEW friction scale | | built: `payload/slips` (any part that stands on its tool, a wafer on its pads) |
| Mover track: one mover loses its magnets | | linear-motor faults | | built: `motor.<id>/magnet_loss` (the motors the mover track lists); `segment.<n>/force_loss` (per coil segment, by the share of the magnet plate over it) |
| Mover track: a track segment dead | | NEW | | built: `segment.<n>/force_loss` at severity 1 |
| Pneumatic cylinder: seal leak | force down, drifts | `cylinder_friction`, NEW leak | | built: `cylinder/seal_leak` |
| Pneumatic: supply pressure low | force down | pressure scale | | built: `cylinder/supply_low` |
| Pneumatic: valve stuck open or closed | | NEW | | built: `valve.<cylinder>/stuck` (in the position it has) |
| Pneumatic: cushion failed | hard end hit | `cylinder_cushion` | | built: `cylinder/cushion_failed` |
| Vacuum gripper: cup torn / leaks | holding force down | gripper | part dropped | built: `gripper/cup_leaks`, `payload/drop` (the part dropped) |
| Vacuum gripper: supply low | | | | built: `gripper/supply_low` |
| Mechanical gripper: jaw wear, spring weak | | | | built: `gripper/jaws_worn`, `gripper/spring_weak` |

## 10. Payload, process, environment, operations

| Fault | Physics | Enters via | Seen as | Status |
| --- | --- | --- | --- | --- |
| Payload heavier than specified | | `payload` | verdicts | built: `payload/mass_error` |
| Payload off-centre | inertia and CoG shift | NEW CoG | tilt, pose error | built: `payload/cog_shift` (tripod only: the one machine with a value to move) |
| Payload dropped mid-move | mass step to zero | `gripper_time` + step | sudden unload | built: `payload/drop` |
| Payload swinging (not rigid) | `payload_swing` | | | no physics fault: `effects.payload_swing` has it |
| Part stuck in the gripper after release | | NEW | | built: `payload/stuck` |
| Process force up (cutting dull tool, press jam) | `process_force` scale | | | built: `process/force_spike` |
| Process force spike (jam, crash into part) | | | | built: `process/force_spike` (with `pattern = "intermittent"` for a short spike) |
| Collision with an obstacle | `crash` exists | | | no physics fault: `effects.crash` has it |
| Obstacle not where it should be | | `obstacles` | | no physics fault: the obstacle list says where it is |
| Temperature low or high ambient | friction, grease, belt, motor | `temperature` | | built: `ambient/rise`, `ambient/drop` |
| Humidity, dust, ice | friction, sensors | multiple | | no kind of its own: its effects are `friction/lubrication_loss`, `cooling/fouling`, `guide/dirt` |
| Vibration from neighbours | | NEW base motion | | built: `floor/vibrates` (needs `base_compliance`) |
| Power outage mid-move | all drives off together | STO forced | coasting, brake | built: `supply/outage` |
| Emergency stop at a wrong moment | stop categories exist | | | no physics fault: `sim-cli stop` and `run --stop-at` do it |
| Wrong program (units, wrong tool offset) | | program | | no physics fault |
| Teach point drift | | NEW | | no physics fault |
| Speed override too high | | | | no physics fault |
| Software limits misconfigured | | | | no physics fault |
| Homing done wrongly | | = limit switch fault | | built: `reference_switch.<axis>/moved`, `/stuck`, `/lost` |
| Maintenance skipped: the aggregate | friction ×, backlash ×, stiffness ×, tension ×, all at once | **one "maintenance level" slider mapped to many parametric faults** | the user's "more friction through lack of maintenance" | built: `[maintenance] level` slider (every wear kind that has values and its effect on) |
| Wear over operating hours | scale factors as a function of hours or cycles | NEW time-dependent degradation model (Weibull-like) | | built: `maintenance.hours` (level = (hours / life)^shape) |

---

## 11. Cross-cutting structure for the later design

Not decided here; the things the list suggests:

1. **Three mechanisms cover most rows.** (a) A **scale factor** on an existing config key (the parametric P kind: around
   half of the rows). (b) A **timed change** of a config key or a switch (the S kind: belt torn = stiffness to 0 at t,
   brake off = torque to 0 at t). (c) A **new element in the model** (NEW rows: a phase mask, a clamp slip, a split link).
   Build (a) and (b) first; (c) one family at a time.
2. **Severity as a number from 0 to 1** for P faults (0 = healthy, 1 = at the end of life) and a trigger time for S
   faults, plus an optional **ramp** (the fault grows between two times) and an **intermittent** pattern (on and off).
3. **A maintenance level** that maps one slider onto many P faults at once, each with its own curve (friction, backlash,
   tension, grease); the user's "more friction through lack of maintenance".
4. **Existing detectors to reuse**: drive monitoring (following error, motor blocked, torque band) are the symptoms
   a real controller would see; the verdicts and the energy budget show the rest; a "fault diagnosis" view could
   compare healthy against faulty runs (`Effect comparison` exists).
5. **Each fault switchable on its own** (house rule 7), configured in the machine TOML (house rule 4), with a
   translation key per name (rule 3), and each with a hand calculation as its test (rule 1): a torn belt on a mass of m
   keeps moving at v with no force, and so on.
6. **Applicability per machine**: the fault applies to a part, so a machine reports which parts it has (belts, screws,
   gearboxes, brakes, rods, cables, bands, ...); the user picks from that list. Rule 5 (no machine name outside its own
   crate) fits: the machine supplies the list.

## 12. Which faults apply to which machine (coarse)

| Machine | Parts that can fail |
| --- | --- |
| `single-axis`, T-gantry, CoreXY, H-bot, belt portals | belt(s), pulleys, idlers, tensioner, guides, motor, brake, gearbox, encoder, cable chain, Z axis lean and counterbalance |
| `screw-axis`, `parallel-scara` Z, wafer-handler lift | screw, nut, support bearings, coupling, guides, motor, brake, encoder |
| `rack-axis`, `arm-on-track` | rack, pinion, gearbox, guides, motor, brake |
| `linear-motor-axis`, mover track | magnet track, coil, guides, cable chain, scale |
| `rotary-table` | strain wave or worm gear, bearing, motor, brake, encoder |
| `urdf-arm`, `scara`, `palletiser` | links, joint bearings, strain wave gears, brakes, motors, encoders, parallelogram bars, cable package |
| Deltas D2, D3, D4, H4, linear delta | arms, rods, ball joints, springs, telescope, cardan, belts (belt deltas), motors, gearboxes, encoders |
| Tripod, hexapod, hexapod-rotary | legs, cylinders or cranks, ball joints, screws, motors |
| Cable robots | cables, winches, pulleys, brakes, anchors, motors |
| Overhead crane | ropes, hook block, bridge and trolley drives, wheels, brakes |
| Winder | web, dancer, brakes, roll, rollers, motors |
| Crank and cam, Geneva, toggle press, knife, saw | cams, followers, pins, toggle, blade, motors |
| Pneumatic axis | seals, valves, supply, cushion |
| Stepper axis, induction lift | missed steps, rotor bars, phases |
