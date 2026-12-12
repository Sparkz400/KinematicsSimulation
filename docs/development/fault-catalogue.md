# Fault catalogue (draft list, nothing built yet)

Every error, wear and failure that could change what a machine does, collected before any design. The point is
completeness: the next step (sorting, picking what to build) comes after. Written 2026-12-12.

## How to read it

Each row: **fault** | **what happens physically** | **where it would enter the model** (an existing parameter or effect
where there is one, `NEW` where the model has nothing to hang it on) | **what the user sees**.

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

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| Belt torn (clean break) | belt force goes to zero at one instant; the carriage is free, the motor runs unloaded | NEW: section stiffness and damping to 0 at time t (the belt-section model already has states per span) | motor overspeed, following error trips, carriage coasts or falls |
| Belt torn at one end only (hangs from clamp) | one span lost, the other still pulls | NEW: per-span cut | one-sided drive, yaw on a gantry |
| Belt partly cut / frayed edge | stiffness down a few percent, tooth-load capacity down | `belt` stiffness scale, NEW capacity | more elastic, earlier tooth jump |
| Cord (tension member) broken inside the belt, belt not parted | local stiffness drop, a stiffness dip as it passes pulleys (once per revolution) | NEW: periodic stiffness dip | torque and position ripple at belt-pass frequency |
| Belt tension too low (never retensioned, creep) | slack span, tooth jump, backlash up, resonance down | `belt_slack`, pretension scale | jump, lost steps, lag |
| Belt tension too high (over-tightened) | bearing loads up, friction up, life down | pretension scale, pulley bearing drag | torque up, bearing life verdict fails |
| Belt stretch with age / elongation | pretension falls over time, lead of the axis changes | `belt_stretch` (exists), NEW age drift | accuracy loss, tooth jump |
| Belt hardening (cold, age) | stiffness up, damping down | stiffness and damping scale | ringing |
| Belt softening (heat, oil, ozone) | stiffness down, damping up | same | slower settling |
| Tooth shear (several teeth stripped) | belt skips and cannot carry torque at that spot, once per revolution | `belt_tooth_jump` (exists), NEW: a bad spot | position steps, bursts |
| Single tooth jump (random) | belt moves one pitch against the pulley | `belt_tooth_jump` (exists) | position error of one pitch |
| Belt wears the flanges / side wander | belt rubs on the pulley flange, friction up, dust | `belt_run_offset` (exists), friction | extra drag, heat |
| Belt crowned wrongly, rides off the pulley | tracking away until it climbs the flange | NEW | sudden friction, jam |
| Belt contaminated (oil, dust, ice) | friction on idlers changes; tooth meshing noise | idler friction scale | torque up |
| Belt foreign object between belt and pulley | tooth pitch error spike once per revolution | NEW pulse | position bump |
| Pulley tooth wear (pulley, not belt) | backlash up, tooth-meshing effect worse | `tooth_meshing`, `belt_tooth_stiffness` | noise, lost accuracy |
| Pulley loose on shaft (set screw / clamp, key sheared) | the motor turns, the pulley slips or lags | NEW: shaft-hub stick-slip with a torque limit | torque limit hit, then position runs away |
| Pulley bore wear (fretting) | lost motion at reversals | NEW backlash in the hub | reversal error |
| Idler seized | one idler stops turning, belt drags over it | `idlers` friction to a stuck value | heat, torque up, then belt wear |
| Idler bearing worn / rough | friction up, once-per-revolution ripple | `idlers` friction + ripple | torque ripple |
| Idler shaft bent / eccentric | belt length oscillates once per revolution | NEW | periodic position error |
| Tensioner spring fatigue or lost preload | tension falls | pretension scale | as slack belt |
| Tensioner stuck (cannot follow thermal growth) | tension swings with temperature | `thermal_growth` + pretension | drift |
| Belt clamp (carriage fixing) loosened | belt slips against the carriage, lost motion | NEW stick-slip clamp | position error, bangs at reversal |
| Belt clamp pulled out (one end) | one end of the belt free | = torn at one end | |
| Wrong belt fitted (pitch, width, stiffness class) | different rate, capacity | belt article swap (catalogue exists) | verdicts |
| Belt too short or too long by a tooth (build error) | pretension off, travel offset | pretension scale, offset | |
| Pulley mounted out of line (misaligned) | belt tracking, side load, friction | `belt_run_offset` | wear, noise |
| Dual-belt axes: the two belts differ in tension (gantry yaw) | uneven drive of a bridge, yaw | `gantry_yaw`, `bridge_skew` (exist) | skew, binding |
| CoreXY: one belt slack or one motor lost | the other belt drives alone, diagonal error | NEW | path shears |
| H-bot / CoreXY frame racking | pulleys move relative to each other | `frame_compliance` scale | path error |
| Winder: web break | web force goes to zero, the roll runs free and the dancer hits its end | NEW: web span cut | dancer slams, roll overspeed |
| Winder: web slack / wrinkles | tension falls | `web_stretch`, `tension_taper` | |
| Winder: roll out of round, core eccentric | inertia and radius oscillate once per revolution | NEW | tension ripple |
| Winder: splice passing | a thick spot in the web | NEW pulse | tension spike |
| Winder: web slips on a roller | web speed differs from roller speed | NEW slip | tension error |

## 2. Gearboxes (planetary, strain wave, worm, cycloidal, belt-driven reduction)

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| Backlash grown with wear | lost motion up | `gearbox_backlash` scale | reversal error, limit cycles |
| Torsional stiffness down (cracked tooth, loose flexspline bolts) | softer drive train, resonance lower | `gearbox_stiffness_curve` / stiffness scale | ringing, settling fails |
| Efficiency down (grease thickened, grease gone, wrong grease) | friction and drag up | `gearbox_efficiency`, `gearbox_drag`, `gearbox_mesh_friction` | torque and heat up, thermal verdicts |
| Cold grease (start-up in cold) | drag up, then falls as it warms | `gearbox_drag` + temperature | start-up torque |
| Grease leaked, running dry | friction jumps, runaway wear | step in drag | heat, then seizure |
| Oil level low or overfilled | churning losses | drag scale | heat |
| Tooth broken or chipped (one tooth) | a torque or position dip once per revolution of that gear | NEW periodic lost-motion pulse | position glitch, noise |
| Several teeth stripped | gearbox slips under load | NEW: torque limit with slip | runaway |
| Gearbox seized (locked output) | output stops, motor stalls | = hard stop with the gear ratio | motor blocked, trip |
| Gearbox half-seized (rises with time) | friction ramp to seizure | drag ramp | creeping torque rise |
| Flexspline fatigue crack (strain wave) | stiffness falls, then fracture | stiffness scale, then S | sudden loss |
| Circular spline wear | hysteresis and lost motion up, once-per-rev ripple | `gearbox_lost_motion` | ripple |
| Wave generator bearing worn | friction ripple up | NEW | noise, torque ripple |
| Strain wave: input speed above rating | heating, life down | existing life check | `strain-wave-life` |
| Strain wave: ratcheting (tooth skip) under overload | output skips a tooth pitch relative to input | NEW | position offset after overload (like belt jump) |
| Worm: self-locking lost with wear | back-driving becomes possible | `screws_and_worms_driven_back` efficiency | load drops when stopped |
| Worm: wheel wear (bronze) | backlash up, efficiency down | both | |
| Gearbox mounting loosened | the case rotates a little, the base compliance goes up | `base_compliance` scale | extra lost motion |
| Output seal worn, contamination | friction up, ingress | drag scale | |
| Coupling between motor and gearbox: jaw or bellows damaged | stiffness down, backlash, ripple | NEW coupling stiffness | resonance moves, lost motion |
| Coupling slips (clamp loose) | motor turns, shaft lags | NEW (as pulley loose on shaft) | |
| Coupling sheared | motor free, load free | S: torque to zero | motor overspeed, load drops or coasts |
| Wrong gear ratio fitted | speed and torque scale wrong | ratio | whole run |
| Gearbox thermal runaway | efficiency drops with temperature, which heats more | `thermal_feedback` (exists) with fault | heat verdict |

## 3. Ball screws, lead screws, racks, linear guides

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| Screw preload lost (balls worn) | backlash up, stiffness down | `screw` preload, nut stiffness | lost motion, ringing |
| Preload too high (wrong nut or thermal) | drag up | `preload_drag` scale | heat |
| Screw lead error grows (wear, thermal) | position error with travel | `lead_error` (exists), scale or ramp | accuracy |
| Thermal growth of the screw (no compensation) | travel scale drifts | `thermal_growth` | drift |
| Ball return tube jam / ball recirculation fault | friction spike once per ball pass, or jam | NEW pulse, or S jam | stick, trip |
| Ball nut seized | the nut locks on the screw | S: hard stop | blocked, trip |
| Screw pitting (spalling) | drag ripple at ball pass frequency, rising | NEW ripple | torque ripple, life check |
| Screw bent | once-per-revolution lateral and axial error, critical speed down | NEW, critical speed scale | speed limit hit, vibration |
| Screw support bearing worn | stiffness down, friction ripple, axial play | `screw_stiffness_with_position` scale, friction | |
| Fixed bearing loosened (axial play) | axial lost motion | NEW axial backlash | reversal error |
| Screw shaft contaminated (chips) | drag spikes, wear | friction noise | |
| Lubrication loss | friction up, then wear | `guide_friction`, drag scale | `screw-life` falls |
| Screw coupling loosened or sheared | = coupling faults above | | |
| Screw nut loose in carriage | lost motion | NEW | |
| Screw cover / bellows torn | contamination → wear | none directly | |
| Rack: tooth wear, backlash up | lost motion | rack backlash scale | |
| Rack: tooth broken | position glitch at that place | NEW positional pulse | |
| Rack: pinion loose | slip | NEW | |
| Rack: segment joint misaligned | step in the pitch at a joint | NEW positional error | jolt at a position |
| Rack: dirt on tooth flanks | friction and noise | drag | |
| Guide: friction up (no lube, dirt, rust) | Coulomb and breakaway up, more stick-slip | `guide_friction`, `slide_presliding` | following error, stick-slip |
| Guide: friction very high at one place (dent in rail) | position-dependent friction | NEW positional friction map | trips at one spot |
| Guide: carriage seized (one of four blocks) | a block locks; binding and torque | NEW | stall |
| Guide: ball chain broken | friction jumps, play | friction scale | |
| Guide: preload lost, play | clearance, rocking | NEW play | rattle |
| Guide: rail loose or twisted | straightness error with travel | NEW straightness map | pose error |
| Guide: rail joint step | jolt at a place | NEW | |
| Guide: seal dragging (new seal) | extra drag | `seal_drag_n` scale (exists) | torque up |
| Guide: sag of a long unsupported rail | `beam_sag` (exists) scale | | |
| Linear motor: magnet track contaminated by iron chips | attraction force noise, dragging | `linear_motor` attraction scale | |
| Linear motor: magnet loss (demagnetised or cracked) | force constant down locally | force constant scale, positional | force dips |
| Linear motor: air gap changes | attraction force and force constant | NEW gap | |
| Linear motor: cable and cable chain stiff / fatigue | `cable_chain` force up, then broken conductor | `cable_chain` scale, S | force, then loss of encoder or power |

## 4. Motors and windings

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| Torque constant lower (magnet demagnetisation from heat or overcurrent) | torque per amp down, back-EMF down | `torque constant` scale, `magnet_temperature` (exists) | tracking error, current up |
| One phase open (broken winding or cable) | torque ripple at electrical frequency, torque down by ~sqrt(3)/... | NEW: phase mask in the winding model | big ripple, current limit |
| One phase shorted to another (turn-to-turn short) | local heating, unbalanced torque, ripple | NEW | heat, trip |
| Winding resistance up (bad solder joint, hot) | voltage drop, power loss | winding R scale (`winding_heating` exists) | limits earlier |
| Winding to ground short | drive trips, torque lost | S | ground fault trip |
| Insulation ageing | not visible in dynamics; failure later | none until S | |
| Cooling failed (no airflow, blocked fins, fan stopped) | thermal resistance up | `motor_thermal_nodes` scale | overheating, derating |
| Ambient too high | thermal margin falls | `temperature` ambient | |
| Motor bearings worn | friction ripple, noise, heat | `motor_friction` + ripple | |
| Motor bearings seized | motor locks | S | blocked |
| Rotor out of balance | once-per-revolution force | NEW | vibration |
| Rotor magnets loose | cogging changes, torque ripple | `detent_torque`, `torque_ripple` scale | ripple |
| Cogging torque up (damaged rotor) | `detent_torque` scale | | |
| Brake not releasing (holding brake stuck on) | brake drag against motor | `holding_brake` NEW state | motor blocked, heat |
| Brake not engaging (worn, oil on pads) | load falls when drive is off | `holding_brake` torque scale to 0 | **vertical axis falls**, big case for Z axes and arms |
| Brake dragging partly | extra friction | brake drag | |
| Brake engage / release delay changed | falls a little before it holds | `brake_delay` exists | stopping distance |
| Stepper: missed steps | open loop loses sync under overload | `stepper` (exists), NEW fault inject | position error with no sensor |
| Stepper: resonance band, wrong current setting | stall in a band | `stepper` current scale | stall |
| Stepper: driver overheat reduces current | torque falls | NEW | |
| Induction motor: broken rotor bar | slip-frequency ripple | NEW | |
| Induction motor: supply phase loss | single-phasing | `motor.<id>` / `phase_open` (built) | |
| Motor connector loose (intermittent) | I: torque drops out | NEW intermittent mask | jerks |
| Wrong motor phase order | motor runs backward, or wrong direction | NEW sign flip | reversed axis |
| Motor and encoder offset wrong (commutation angle error) | torque drop and ripple, current up | NEW commutation offset | inefficient, ripple, could run away |

## 5. Drives, power supply, DC link, braking

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| Mains sag (brown-out) | DC link voltage drops, voltage limit lowers, speed ceiling falls | `dc_link`, `voltage_limit` | speed limited, lag |
| Phase loss on the supply | DC link ripple, power limit down | NEW | power limit |
| Mains over-voltage | braking chopper active, trips | `dc_link` | |
| Braking resistor failed (open) | regen energy cannot go, DC link rises, trips | `braking_resistor_heating`, `dc_link` NEW | overvoltage trip on decel |
| Braking resistor too small / fouled | resistor overheats | resistor scale | thermal |
| DC link capacitors aged (capacity down, ESR up) | ripple, higher bus swing | `dc_link` capacitance scale | |
| Shared DC link: another drive pulls power | `shared_dc_link` | | |
| Regen supply failure | = no regen path | `regenerative_supply` off mid-run | |
| Drive current limit reduced (thermal derating, wrong parameter) | torque ceiling down | `drive_current_limit` scale | accel too high for the drive, trips |
| Drive overload (I²t) early | `drive_overload` reduced | | |
| Drive output transistor failure (one leg) | = open phase | motor phase fault | |
| Drive amplifier gain drifts | current loop gain off | current-loop gain scale | |
| Amplifier dead band / backlash grows | crossover distortion | `amplifier_backlash` scale | small-signal ripple |
| Gate driver glitch | torque spike | NEW | |
| Controller gains wrong (bad parameter set loaded) | velocity or position loop too soft or too stiff | velocity/position gain scale | ringing or sag |
| Cooling fan of the drive stopped | drive thermal runaway | NEW | |
| Safety relay (STO) triggers | STO mid-run, coasting | `fault_reaction = sto` forced | the stop |
| Fault reaction misconfigured (OFF3 time too long) | stopping distance too long | existing, a user setting | |
| Drive-to-drive sync lost (one drive drifts) | different delays | `drive_delay` per axis | path error |

## 6. Sensors and measurement (the control sees something else than the mechanics)

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| Encoder offset (slipped on shaft) | measured position off by a constant | NEW offset | whole axis off, homing wrong |
| Encoder resolution lost (dirty, glitches) | quantisation | `encoder_resolution` exists | |
| Encoder counts lost (noise, unplugged) | position drifts | NEW dropout | |
| Encoder signal noise | `sensor_noise` exists | | jitter |
| Encoder eccentricity (disc off centre) | once-per-revolution error | NEW | periodic error |
| Encoder disc cracked or dirty | glitches | NEW | |
| Encoder cable cut | position freezes or flies, drive trips | S | |
| Encoder drops out and back (cable, connector) | I: dropouts | NEW | |
| Linear scale (second encoder) dirt | load-side measurement off, `load_encoder` | NEW | |
| Resolver / sin-cos errors (amplitude, phase) | interpolation error, periodic | NEW | |
| Hall sensor wrong (commutation) | torque ripple | NEW | |
| Temperature sensor wrong | thermal protection too late or too early | NEW | |
| Limit or reference switch stuck, lost, or moved | homing wrong, over-travel | NEW | position origin wrong |
| End-stop switch fails | crash (we have `hard_stops` and `crash`) | link to `crash` | |
| Current sensor offset or gain error | torque error, ripple | NEW | |
| Force or tension sensor (winder) drifts | tension control off | NEW | |
| Fieldbus delay up or jitter up | `fieldbus_delay`, `fieldbus_jitter` exist, scale up | | lag |
| Fieldbus frames lost | NEW | | stale setpoints |
| PLC cycle time too slow | | | |
| Clock drift between controller and drive | | | |

## 7. Structure, frame, base, joints (serial arms, SCARA, palletiser, gantries)

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| **Arm link broken** (fracture at a section) | link mass beyond the break detaches, lever lost | NEW: link split into two bodies | arm drops, drive blocked or runaway |
| Link cracked (stiffness down before breaking) | link bending stiffness down | `link_bending`, `link_elasticity`, `arm_bending` scale | sag, vibration |
| Link bent (permanent deformation after a crash) | tool pose off by a fixed error | NEW: link offset | accuracy off |
| Link tube dented or hollow filled | mass, inertia change | `arm_tube_inertia` | |
| Link bolts loose | stiffness down, play, clicks | NEW joint stiffness / play | |
| Joint bearing play (worn) | backlash at the joint | `joint_friction`, NEW play | |
| Joint bearing seized | joint locked | S | |
| Joint friction up | | `joint_friction` scale | |
| Joint hard stop moved, damaged | `hard_stops` | | |
| Joint cable (hose package) stiff or snagged | torque offset by angle, then snags | NEW joint torque map | |
| Parallelogram bar broken (palletiser, SCARA-like, delta) | flange no longer kept level | `bar_elasticity` to zero for one bar | tilt |
| Bar joint (ball joint) worn: play | rattle, lost motion | NEW | |
| Bar joint ball socket pulled out | S: the rod is free | NEW | platform collapses |
| Frame bolts loose, base not rigid | `base_compliance` scale | | |
| Frame cracked | stiffness down | `frame_compliance` scale | |
| Frame thermal growth | | `thermal_growth` | |
| Floor vibrates, machine moves on feet | base excited | NEW external base motion | |
| Machine not levelled | gravity direction in the frame changes | `gravity` direction | |
| Gantry beam sag grows | `beam_sag` scale | | |
| Gantry crossbeam bolt loose | one side lags | `bridge_skew` | |
| Z axis counterbalance (spring, gas strut, weight) failed | gravity load jumps | NEW balance force | vertical axis load doubles or falls |
| Gas spring weaker | | | |
| Cable chain jams or breaks | force, then loss | `cable_chain` | |
| Cable break in a moving harness (power, encoder, brake) | S per cable | NEW | specific faults above |
| Tool or gripper loose on flange | tool offset, rocking | `tool_flex` scale, NEW | |
| Tool collision (previous crash left damage) | persistent offset | `crash` + NEW persistent | |

## 8. Parallel kinematics (deltas D2, D3, D4, H4, linear delta, tripod, hexapod, hexapod-rotary, parallel SCARA, cable robots)

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| Rod broken (a delta forearm, hexapod leg) | platform loses a constraint, collapses to a mechanism | NEW: remove a kinematic link | platform sags, tilts, goes unstable |
| Rod bent | rod length and stiffness change | `link_bending`, `bar_elasticity`, length error | platform pose error and parasitic motion |
| Ball joint worn / loose | play, rattle, then loss | NEW play per joint | |
| Ball joint seized (stiff) | extra friction, binding, over-constrained | NEW | |
| Ball joint released (spring holding the rods fails) | rod pops off | NEW S | platform loose |
| Spring pair (holding the delta rods) broken or weak | rods rattle, clearance | NEW | |
| Bar parallelogram sloppy (loose joint) | platform tilts | `bar_rocking` scale | |
| Telescope shaft (D4) jammed or worn | friction and play | `telescope_friction` scale | |
| Cardan joint worn (D4) | backlash, ripple | `cardan` NEW play | |
| One arm's motor, gearbox or encoder dead | that actuator can't hold; the platform goes off | per-actuator faults above | one-arm collapse |
| One leg's drive weak | uneven | per-actuator | |
| Zero offset of one arm wrong (assembly) | a systematic pose error | NEW per-axis offset | accuracy |
| Arm length error (production) | | NEW | |
| Singularity trouble made worse by a play | | condition number | |
| Hexapod cylinder: screw faults per cylinder | see section 3 | | |
| Hexapod crank: link and crank pins worn | | NEW play | |
| Tripod / delta-linear belts: per-axis belt faults | section 1 per belt | | |
| Cable robot: **cable snapped** | one tension goes to zero, the platform loses control | `cable_stretch` stiffness to 0 | platform swings, other cables overloaded |
| Cable robot: cable slack (winch pays out too much) | tension 0 transiently | `cable_*` | |
| Cable robot: cable stretched / creep | length offset, stiffness down | `cable_stretch` scale | |
| Cable robot: cable frayed | strength down | NEW capacity | |
| Cable robot: winch drum spooling wrong (cable jumps groove) | length error | NEW | |
| Cable robot: winch brake failed | cable pays out | brake faults | |
| Cable robot: pulley seized or detached | cable friction, direction wrong | `winch_friction` scale | |
| Cable robot: anchor point moved (frame loose) | geometry changes | NEW anchor offset | |
| Cable robot: cable catches on an obstacle | tension spikes | NEW | |

## 9. Crane, winder, indexing, cam, special mechanisms

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| Crane rope snapped (one rope of a multi-rope) | load tilts or swings, others overloaded | `rope_stretch` per rope | |
| Crane hook block catches | | `hook_block` | |
| Crane wheel slip / skew (bridge skew) | `bridge_skew` | | |
| Crane brake failure | bridge or trolley slides | brake faults | |
| Crane load swings after emergency stop | `payload_swing` | | |
| Winder: dancer sticks (friction up) | `dancer_friction` scale | | |
| Winder: dancer spring or pneumatics fails | dancer drifts to a stop | NEW | |
| Winder: roll core slipping | | NEW | |
| Winder: unwinder brake fails | roll coasts, web slackens | | |
| Geneva / cam indexer: cam follower wear | lift-off, backlash | `follower_lift_off` | |
| Cam surface worn | the curve error | NEW cam error | |
| Cam follower roller seized | friction up | | |
| Crank-slider: rod bearing worn | slop at the pins, once-per-rev knock | NEW | |
| Toggle press: toggle pin worn | stroke changes, lock-up point shifts | NEW | |
| Flying saw / knife: blade dull | process force up | `process_force` scale | |
| Wafer handler: band (steel belt) broken | forearm loses coupling | `band_elasticity` NEW cut | |
| Wafer handler: band slack | `elbow-band-slack`, `wrist-band-slack` verdicts exist | band pretension scale | |
| Wafer handler: wafer slips on the effector | `wafer-slip` exists; friction down | NEW friction scale | |
| Mover track: one mover loses its magnets | | linear-motor faults | |
| Mover track: a track segment dead | | NEW | |
| Pneumatic cylinder: seal leak | force down, drifts | `cylinder_friction`, NEW leak | |
| Pneumatic: supply pressure low | force down | pressure scale | |
| Pneumatic: valve stuck open or closed | | NEW | |
| Pneumatic: cushion failed | hard end hit | `cylinder_cushion` | |
| Vacuum gripper: cup torn / leaks | holding force down | gripper | part dropped |
| Vacuum gripper: supply low | | | |
| Mechanical gripper: jaw wear, spring weak | | | |

## 10. Payload, process, environment, operations

| Fault | Physics | Enters via | Seen as |
| --- | --- | --- | --- |
| Payload heavier than specified | | `payload` | verdicts |
| Payload off-centre | inertia and CoG shift | NEW CoG | tilt, pose error |
| Payload dropped mid-move | mass step to zero | `gripper_time` + step | sudden unload |
| Payload swinging (not rigid) | `payload_swing` | | |
| Part stuck in the gripper after release | | NEW | |
| Process force up (cutting dull tool, press jam) | `process_force` scale | | |
| Process force spike (jam, crash into part) | | | |
| Collision with an obstacle | `crash` exists | | |
| Obstacle not where it should be | | `obstacles` | |
| Temperature low or high ambient | friction, grease, belt, motor | `temperature` | |
| Humidity, dust, ice | friction, sensors | multiple | |
| Vibration from neighbours | | NEW base motion | |
| Power outage mid-move | all drives off together | STO forced | coasting, brake |
| Emergency stop at a wrong moment | stop categories exist | | |
| Wrong program (units, wrong tool offset) | | program | |
| Teach point drift | | NEW | |
| Speed override too high | | | |
| Software limits misconfigured | | | |
| Homing done wrongly | | = limit switch fault | |
| Maintenance skipped: the aggregate | friction ×, backlash ×, stiffness ×, tension ×, all at once | **one "maintenance level" slider mapped to many parametric faults** | the user's "more friction through lack of maintenance" |
| Wear over operating hours | scale factors as a function of hours or cycles | NEW time-dependent degradation model (Weibull-like) | |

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
