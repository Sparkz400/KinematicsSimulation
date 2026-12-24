# Fault simulation: implementation plan (all ten groups)

Draft of 2026-12-12. Companion to [fault-catalogue.md](fault-catalogue.md) (the list of ~270 faults, groups 1 to 10).
All of it is built since; the catalogue's status column says as what. Sizes are relative (S/M/L), not time estimates.

## Context

The user wants to inject faults into any machine: a torn belt, a broken arm, a delta picker with a dead arm, friction
that rises with missing maintenance, a brake that does not hold, an encoder that lies. The catalogue lists what could
go wrong; this plan says how to build it so the numbers can be trusted (CONTRIBUTING: hand calculation as test, see it
fail without the fix, i18n keys, values in configs, one switch per effect, no machine name outside its crate, docs in both
languages).

## What the research found (decides the design)

1. **No timeline exists.** Nothing applies a change at time t inside `Sim::step`. Only `reconfigure` (rebuilds the
   machine: expensive, loses presliding and hysteresis memory, `adopt_state` resets if `state_len` changes) and
   `&mut self` setters called each step (`set_payload_attached`, `set_brake_engaged`, `set_part_temperatures`, ...).
   `set_part_temperatures` already overwrites gearbox efficiency and friction every step: the template for a runtime scale.
2. **Parameters are copied into private struct fields at build**, mostly `pub` (`Gearbox`, `ShaftFriction`, `Lugre`,
   `RotaryJoint`); `HoldingBrake.held` is private; the belt (`mech.rs:289`) has one shared `Belt` for all sections.
3. **Plant and controller share one machine object**: feedforward, `steady_friction` and the torque-band monitor read the
   same fields a fault would change. A friction fault would be compensated by the controller and partly hidden from
   `drive_monitoring`. Real controllers do not know a belt tore.
4. **Energy budget**: a discrete change (payload drop) books `energy(after) - energy(before)` in `Sim::payload_energy`
   (`sim.rs:756`). A torn belt or lost mass needs the same or the budget row will not close.
5. **FMU/OPC UA constraint**: signals must not appear or disappear with a switch (`sim-fmi/src/api.rs:432`), so fault
   signals are a fixed set, always present.
6. **Architecture test**: `sim-components` (layer 1) may host the fault module (`fault.rs` is there already); machine
   names must not appear in it; machine-specific behaviour goes through `Machine` trait hooks with no-op defaults and
   must be forwarded by the wrappers (`Based`, `Pneumatic`, `MoverTrack`). 32 machine ids but only about 18 crates plus
   `sim-netlist` (which holds d2, d3 and all machine files).
7. **What the models cannot represent today**: a broken delta or hexapod rod or upper arm (reduced coordinates need all
   constraints; `inverse` returns `None`, NaN follows); a cut belt in a rigid (inextensible) model; servo phase loss
   (one lumped winding, no electrical angle); belt/cable/band cut without the elastic effects on; joint play without
   `gearbox_backlash` and the elastic model.

## Design

### Config (the one surface every front end already gets)

```toml
[[fault]]              # as many as wanted
part     = "belt.2"    # an id the machine lists (Machine::fault_parts)
kind     = "cut"       # a kind valid for that part
severity = 1.0         # 0 healthy .. 1 end of life / fully failed
start_s  = 2.0         # when it begins
ramp_s   = 0.0         # grows over this time (0 = a step)
pattern  = "steady"    # or "intermittent" with period_s, duty

[maintenance]          # one slider; maps onto many wear faults through [fault_law.*]
level = 0.6            # 0 serviced .. 1 neglected
hours = 0.0            # optional: wear over operating hours (Weibull-like), accelerated by factor
```

Four top-level names, one meaning each: the array `fault`, the options table `[fault_options]` (`controller_knows`,
`stop_on_trip`, ...), `[maintenance]` and `[fault_law.<kind>]`. All four join `analysis::RATINGS_BEYOND_DEFAULT` (bump the
literal length), so `--set`, machine files and Python accept them with no front-end change (an array goes in as
`--set 'fault=[{...}]'`). Keys are optional: absent means off, so `every_effect_switch_*` and
the FMU parameter set stay untouched. The severity-to-parameter laws (friction x(1 + k s), backlash, tension loss, ...)
live in a shipped TOML in `sim-components` as `[estimate]` with `[bounds]` (rule 4) and are overridable per machine under
`[fault_law.<kind>]`.

### Runtime: three paths

| Path | Used for | How |
| --- | --- | --- |
| **A. Severity setter** (continuous, ramps, intermittent; energy booked on every call, since ramping EA or pretension of a stretched belt changes stored energy with no work done) | wear, friction, backlash, stiffness, tension, magnet loss, current limit, sensor lies | `Sim` holds the schedule; each step it computes severity(t) per fault and, only when it changed, calls `Machine::set_fault(part, kind, severity)` (default `Ok(false)`). The machine stores **pristine values and derives faulted = f(pristine, severity)**, so the call is idempotent. Re-applied after `restore` and `reconfigure`. Drive/encoder faults go to `Controller`/`Drive` the same way (no machine knowledge). |
| **B. Discrete event** (cut, lock, brake fail, drop) | belt torn, web break, cable snap, rope parting, seized gearbox, brake | same setter with severity 1 at `start_s`; `Sim` books `energy(after) - energy(before)` into a new `fault` row of the energy budget (copy of `payload_energy`), on **every** `set_fault` call that changes something, path A included. |
| **C. Structural** (state layout changes) | broken arm link, broken delta rod or arm, hexapod leg, bent link | `Sim` rebuilds a **degraded machine** (config plus the structural fault list) and calls `adopt_state`; each machine maps its state (the machines that support it override `adopt_state`). One-off, so the reconfigure cost is acceptable. |

### The controller does not know (default)

`Sim` keeps a **pristine model** (the machine built without faults, never stepped) which `Controller` uses for
feedforward, `steady_friction` and the torque-band expectation, while the faulted plant is integrated. The state vector
layout is the same for paths A and B. Switch `fault_options.controller_knows` (default off) gives the compensated variant for
comparison. Path C ends the pristine model's use of the plant state (the controller then keeps the pristine model's
feedforward; its motor-state read goes through the degraded machine). The pristine model must have **every per-step setter
mirrored** (payload attached, dwelling, brake engaged, tool force, part temperatures, valve) or it goes stale. Spike 1
decides whether `Sim::spare` can be it.

### When `start_s` counts, and what a trip does to an analysis

`start_s` is simulated time since `Sim::new` in `run`, `stop` and the app. In the cycle analyses (`verdicts`, MCP
`analyze_cycle`), which measure the second pass and abort at 600 s (`analyse_cycle_with`, `analysis.rs:1365`), it counts
the same (spike 5, 2026-12-12: the analysis does not restart the clock, it runs `StartCycle` and warm-up passes first), so
a fault that is to be in the measured pass has `start_s` 0 or after the warm-up, and one that begins mid-way lands in a pass
the analysis does not judge. A later phase may add a `from_measured_pass` switch; not built. A trip drops the cycle
(existing behaviour): the verdicts then judge the partial pass, `drive-trip` fails, and the fault report (part, kind,
first monitor, time to detection, stopping distance) is returned beside them, also through MCP.

### Which analyses honour a fault

| Honour it | Run on the pristine machine, with a note "faults ignored" |
| --- | --- |
| `run`, `stop`, `verdicts`, `analyze_cycle`, `analyze` signals, the app's live run, Python and OPC UA runs, the FMU | `search`, optimiser, `tune`, `margins`, time-optimal planner, `PlanCheck`, sizing, `fit`: they judge a design, not a damaged machine |

Inside a faulted run the split is: derivatives, energy, tool state and `pushes()` use the **faulted plant** (so a cut
belt must not produce NaN in the crash model's `equilibrium`: part of spike 2); everything that plans (`inverse`,
`forward`, `rigid_tensions`, `modal` for the input shaper, `feedforward_torque`, `steady_friction`) uses the **pristine
model**. Spike 5 greps every in-run caller of `equilibrium`, `modal`, `rigid_tensions` and `inverse` and writes the
choice per caller into the plan before Phase 2.

### Part registry: the user picks from what the machine has

New optional `Machine::fault_parts() -> Vec<FaultPart { id, kind_key, kinds: &[FaultKind], needs: &[effect], group }>`.
The default lists drive-level parts every machine has (motors, encoders, brakes, drives, supply). Machines add their
belts, screws, gearboxes, rods, cables, ... . A fault whose `needs` effect is off is **refused with a message naming the
switch** (not auto-enabled: the healthy comparison run must use the same model). No machine name leaves its crate: kind names, laws, i18n text and docs in `sim-components` must avoid the tokens the
architecture test scans for (`hexapod`, `winder`, `tripod`, `t-gantry`, ... in `.rs`, `.toml`, `.ftl`, `.md`).

### Signals and verdicts

Fixed signals always present (0 when healthy): `fault.active_count`, `fault.severity_max`, `fault.tripped`,
`fault.energy`, `fault.part_slid`. Per-fault detail goes into a **fault report** (part, kind, severity, start, first monitor to
trip, time to detection, stopping distance), not into signals. Verdict `fault-active` (informational) beside the existing
`drive-trip`; the existing checks (`tracking`, `settling`, `motor-peak`, `web-slack`, `cable-min-tension`, ...) judge the
faulted run as they do any run. Healthy-vs-faulty uses the existing effect comparison view.

### Maintenance slider

`[maintenance].level` fans out to every part that has a wear kind, each through its own law (friction up, backlash up,
belt pretension down, grease thickening, cooling down, ...). `hours` turns it into a function of operating time through a law the user supplies (no maker publishes belt or gearbox
wear curves, ROADMAP "no belt life"): shipped as a documented placeholder `[estimate]`, or deferred if it cannot be
defended. Mapping
tables are in `[fault_law.*]`; hand-calculated tests per law.

## Phases

Each phase ends in one pull request: tests per rules 1 and 2 (hand calculation, seen failing without the change),
i18n en/de, docs (config reference, model reference "Faults", user guide EN+DE, validation.md, PROGRESS.md), then
`pwsh tools/prepr.ps1` once. Every phase must keep **healthy runs bit-identical** (golden traces with no `[[fault]]`).
Phases 2, 3 and 4 all edit the same `set_fault` of the same machines, so they do **not** run in parallel by phase.
After phases 0, 0b and 1 the work is cut **by machine family**, each family a track in its own worktree doing its
parametric, discrete and new-element faults together: (a) belt machines (T-gantry, single axis, delta-linear, machine
files), (b) joint kit and arms, (c) delta family and parallel kinematics, (d) cable robot, crane, winder, wafer handler,
(e) crank-cam, mover track, pneumatic, steppers and the rest. The shared helpers (gearbox scaling, slip and play
elements, `Machine` forwarding) land first in one pull request so the tracks only add machine code.

### Phase 0: foundation and spikes (M)

Build: `sim-components/src/faults.rs` (schedule, severity(t), patterns, laws), `Machine::{fault_parts, set_fault}` with
no-op defaults and forwarding in `Based` (`base.rs:632-710`), `Pneumatic`, `MoverTrack`; `Sim` hooks in `step`,
`Snapshot` (`#[serde(default)]`; FMU state magic `"sim-fmi state 5"` bumped), `reconfigure` re-apply; the `fault`
energy row; pristine controller model; fixed signals; i18n keys; `RATINGS_BEYOND_DEFAULT`; test helper that runs
healthy and faulty and asserts a difference plus the energy budget closing.

Spikes, each with a go/no-go before fanning out:

1. **Pristine controller model**: can `Sim::spare` serve, cost per step. Pass criterion: a run with one fault at
   severity 0 is **bit-identical** to a run with no fault, on a machine with `thermal_feedback` and a gripper payload
   (the stale-model test).
2. **Torn belt on the T-gantry**: a `cut: [bool; 3]` mask in `TGantry::sections()` (`lib.rs:1220`) forcing tension and
   material to 0 for that section; mask `belt.energy`/`loss_power` (`:1486`, `:1551`); do not set `ea = 0` (division by
   zero in `static_material`/`rest_length`). Check stability, the stored belt energy booked at the tear.
3. **One lost arm on the D3**: the reduced model keeps arm angles as coordinates, so a **sheared drive train** (arm free,
   torque 0) is well defined. A **broken forearm rod or arm** needs a degraded model: the platform's position becomes
   states with the remaining constraints held by stiff rod springs (as `bar_elasticity` does for palletiser bars),
   `substeps_wanted` raised. Pass criterion: a hand-calculated pendulum on the remaining circle.
4. **Broken arm link (joint kit)** (also: on path C the torque-band monitor reads `motor.<id>.torque_friction` at the
   plant state, which a pristine model with another state layout cannot evaluate; decide what the monitor expects after a
   structural fault, here and in spike 3): `Arm::set_link_change` (`arm.rs:1807`) with a tiny factor on the distal bodies
   handles mass; the lever needs the `Arm` rebuilt from a shortened URDF through path C; check cached `BentLink`,
   `Tool::Pose`, scene and collision capsules.

5. **Timing and callers**: `start_s` against `analyse_cycle_with`; the per-caller table of plant versus pristine above.

Also in Phase 0: a **Phase column** in [fault-catalogue.md](fault-catalogue.md) (row to phase, or "not built"), so that
"all ten groups" can be checked off row by row and the row counts below stop being guesses.

### Phase 0b: the headline slice (M), the user's three examples end to end

After the spikes pass: friction rising with maintenance (`ShaftFriction` and `Lugre`, T-gantry and single axis), a torn
belt (T-gantry, single axis), the D3 with a **sheared drive train** on one arm (arm free, torque 0, brake: representable
today) with the fault report and the CLI `--fault`. A **broken D3 rod or arm** is Phase 5 and depends on spike 3; see
the open decision at the end.

### Phase 1: drive, sensors, supply, payload and environment (M), groups 4 (drive-side), 5, 6, 10

Generic on `Controller`/`Drive`, so all 32 ids at once. Torque-constant loss via a per-`Drive` fraction lost in
`Drive::flux()` (`drive.rs:1450`; **not** `DriveParams.kt`, the controller compensates that); current-limit scale
(`torque_range`), velocity/position gain scale, amplifier dead band, braking-resistor open and DC-link ageing (hit both
`params` and `motor_params`, as `unrounded_encoders` does), mains sag, STO and power outage, brake stuck/not holding/
dragging (`HoldingBrake` setter: scale torque and damping together; override at `sim.rs:764`), encoder offset/scale/
freeze/dropout/noise/eccentricity in `Drive::read_encoder` (`drive.rs:1477`) and `motor_vel` copy (`control.rs:1880`),
load-encoder fault in the `load` closure (`control.rs:1916`), fieldbus frame loss, switch faults, payload mass/CoG/drop
(`gripper.rs` path), process-force spike, ambient. Stepper missed steps and induction phase loss use the real two-phase
and d/q models.

### Phase 2: parametric wear and the maintenance slider (L), groups 1, 2, 3, 4, 7 (P-kind)

`set_fault` on every machine, mapping severity onto pristine fields; one shared helper in `sim-components` so no machine
repeats the scaling. Friction: `ShaftFriction`, `Lugre`, `idler_drag`, chain drag, screw preload drag, slide presliding.
Gearbox: a `Gearbox::scale_stiffness` that moves `dahl_stiffness`, `mesh_stiffness`, `upper`, `hysteresis` with K1
(scaling `stiffness` alone leaves them stale), backlash, efficiency, drag. Belt: EA, damping, pretension (shift `mat0`,
not `belt.pretension` alone). Screw: nut stiffness, lead error, preload. Thermal: cooling factor (own parameter, not
`rated_rise`), part resistance in `Sim.heated`. Structure: `frame_compliance`, `base_compliance`, `beam_sag`, cable chain
force. Maintenance slider v1 and wear over hours. Implementors: 11 machine crates, `JointMachine`, `ConfigMachine`,
`LinkageMachine`, `ScissorMachine`, `Delta`.

### Phase 3: discrete failures the models can already hold (L), groups 1, 2, 3, 4, 8, 9 (S-kind, tier B)

Belt cut: T-gantry, single axis, `ConfigMachine` (per `Section`), delta-linear, CoreXY and H-bot files. Web break
(winder elastic: zero `e.t[k]` and `spring[k]`, decouple `q[]`). Cable snap (cable robot elastic: `platform[k] = drum[k]
= 0`; rigid model drops column k of `A`; `distribute` on the reduced matrix; `error-cable-wrench-infeasible` already
exists). Crane rope parting (elastic zeroes tension; the free-load path of `set_payload_attached` is the precedent).
Wafer band cut (`Band` stiffness and pretension 0, needs `band_elasticity`). Seized gearbox/nut/joint (huge friction or
collapsed `range` plus stop). Coupling shear (spring to 0), drive train sheared on a delta arm and dead hexapod leg
(torque 0, brake). Magnet loss (Phase 1 `flux` path, per segment for the mover track). Tooth shear (`ToothJump.climb`),
forced tooth jump (`s[JUMP + 6k] += pitch` as `after_step` does), pneumatic seal leak (new flow path between chambers or
to ambient in `Cylinder::flows`), dancer stuck/spring failure, brake failure on vertical axes. Rigid-model variants are
refused with the switch to enable.

### Phase 4: new model elements (L), groups 1, 2, 3, 4, 7, 8, 9 (tier C)

New components in `sim-components`: a **torque-limited slip/stick element** (pulley or coupling or clamp slipping,
wafer on the effector, belt clamp; dissipates like Coulomb friction, unlike the knee trick) and a **play element**
(joint, ball joint, pin, hub, axial; the rigid models refuse it). **Position- and angle-dependent disturbances**: once per
revolution (eccentric pulley/encoder/rotor, bent screw), at ball-pass frequency (pitting), positional friction map (rail
dent), rail step, rack pitch error. **Servo phase loss and commutation offset at torque level**: torque loss and ripple at
the electrical harmonics (stated as a torque-level model, not a three-phase one; the stepper and induction motors get
their true phase faults in Phase 1). Strain wave tooth skip and gearbox ratcheting (a tooth-jump analogue), worm
self-locking lost, cam/toggle wear, Geneva follower wear.

### Phase 5: structural failures (L, riskiest), groups 7, 8, 9 (tier D, path C)

Built on 22 December 2026, but for the D2, the tripod and the hexapods, whose rods are refused, and a crash that bends a link by
itself (see the spikes' results below).

Gated by spikes 3 and 4. Arm link break (mass beyond the break detaches and falls as a drawn part, lever shortened,
energy booked), bent link (a fixed pose error, persistent after a crash), cracked link (stiffness down via `link_bending`
first, then fracture), palletiser bar snapped (`Rocking` with `k` to about 0, `bar_rocking`). Delta D3 broken rod or arm
through the degraded model of spike 3, then H4, D2, D4, tripod, hexapod, hexapod-rotary one by one (each machine's own
degraded model, its own hand calculation; hexapod-rotary needs all six rods in `A`, so a broken rod there is a separate
model). Cable-robot anchor moved, spooling error. Where a machine cannot be given a degraded model it **refuses the
fault with a message**, never a silent NaN.

### Phase 6: front ends and visuals (M)

CLI `--fault part:kind=severity@time` (sugar for `--set fault=[...]`), `sim-cli faults <machine>` (the part list), fault report
after a run; app: fault panel (part list from `fault_parts`, severity and time, maintenance slider), the broken part
drawn in the scene (cut belt, snapped cable end, bent link, red part like `Part.heat`), events through the existing
`ui-drive-fault` path; MCP: tools `list_faults` and `inject_fault`, `describe_machine` lists them; Python `faults=`
argument and stub; OPC UA `command.fault.*` for live injection and PLCopen axis error mapping; FMU: two input
variables (`fault.inject_index`, `fault.inject_severity`) appended last so value references stay stable; WASM config
text. Each needs the i18n keys, help text and docs of its front end.

### Phase 7: validation and documentation (M)

`docs/model-reference.md` chapter "Faults" (every law and its hand calculation), `docs/validation.md`, German user
guide, `PROGRESS.md`, ROADMAP. Slow tests (long ramps, wear over hours) in the nightly `full` profile only. A matrix test: every `fault_parts` entry of
every registered machine, every kind, severity 0 gives bit-identical traces, severity 1 runs without NaN and either
differs or is refused with a message. **CI budget**: pull-request CI already runs 14.6 of its 15 minutes, so the matrix
is split into one test per machine (`<check>::machine_06`, as the slow-test rules ask), runs in the `full` profile, a
small fast subset (one machine per kind) stays in the default, and `tools/slow_tests.py` is run again after each phase.

### Spike 5 result: which caller sees the plant, which the pristine model (12 December 2026)

`Sim` holds the plant (`machine`, with the faults) and, where a fault is in force that the controller is not told of, the pristine
model (`model`, `Sim::planner`). By caller:

| Caller | Sees | Why |
| --- | --- | --- |
| `Sim::step` physics, signals, `tool_state`, `motor_state`, energy and the budget | plant | the truth |
| `Controller::update` (feedforward, limits, kinematics it commands by), `Sim::command`, `set_drive_mode`, `plan_path`, `plan_program`, `path_deviation`, `program_deviations` | pristine | the controller does not know |
| collision: `check_path`, `Bodies::of`, `look_at_own_parts`, the obstacle push (`crash`), pick refusal (`refuses_pick`) | plant | a broken part collides as it is |
| `start_pose`, `equilibrium` at `Sim::new` | the machine as built, before any fault is in force | the same one |
| the cycle analysis's probe (`analyse_cycle`: `over_obstacles`, `smoothed_profile`, `resonance_hz`, `second_shaper_frequency`) | plant | a tuning analysis measures the machine it is given; with a fault in force the shaper is tuned to the worn plant's resonance (the controller is told what a tuning run finds, not what the fault is) |
| `identify` (fit_joints and friends) | the machine it is given | a fit of a trace is of the machine that made it |

Left open here: a tuning analysis that should run on the pristine model when the controller is not to know (a worn guide's
shaper retune is a choice the user makes by running it). The memory the planning model mirrors (`Sim::mirror_model`) is not read by
any planner today: `the_planning_model_follows_the_machines_memory_bit_for_bit` is a guard, it stays green without the mirror.

### Spike 3 and 4 results (22 December 2026)

**Spike 3, go.** The penalty model integrates at the shipped step. From the break on the D3's platform is a rigid body of its own
(13 states: place, velocity, quaternion, spin) on the rods left, each a spring of 5e6 N/m with 200 N s/m along its line, in one
mass matrix with the arms (`sim-components/src/loose.rs`, `sim-netlist/src/spatial/broken.rs`). The stiffest mode turns by about
0.1 rad in a step of 15.6 µs. Measured on the shipped D3 with a rod broken 0.1 s into a 150 mm move, at 4 (shipped), 8 and 16
sub-steps:

| | 4 | 8 | 16 |
| --- | --- | --- | --- |
| tool x at 0.432 s, arms rigid, joints elastic | 0.2291630 m | 0.2291631 m | – |
| the same, arms bending | 0.2288933 m | 0.2288933 m | 0.2288933 m |
| budget not accounted for, arms bending, of 23.45 J | -2.1e-4 J | -2.1e-4 J | -2.1e-4 J |
| an arm broken, tool x at 0.432 s | 0.3484361 m | 0.3484364 m | 0.3484362 m |

No Lagrange model was needed. The states are there only where the config asks for a break, and zero until it comes, so a healthy
run is bit for bit what it was. It carries on to the D4 (its arms are the D3's) and the linear delta. The H4 needs none: seven rods
hold its plate level (its crate's doc has the argument). The D2, the tripod and the hexapods each need their own mass matrix with a
platform in it and were left.

**Spike 4, go**, without rebuilding the arm: the broken arm keeps its joints and states, the bodies beyond the break weigh nothing
(`machine-joint-kit/src/arm/failures.rs`).

## Decisions taken

- 2026-12-12, user: the delta's broken rod or arm is attempted in Phase 5 after spike 3. If neither the penalty nor the
  Lagrange degraded model integrates at the base step, only the sheared-arm fault ships and a rod break is refused with
  a message. No further sign-off needed for that fallback.

## Not built (stated, not hidden)

Rows of the catalogue that are not machine physics or have no dynamic effect: wrong program, teach-point drift, speed
override, software-limit misconfiguration, insulation ageing before failure, humidity as such. A broken connecting rod of
the slider-crank (a 2-DOF model), a servo's true three-phase fault (torque-level only), and a cut belt on a rigid-model
machine without the elastic effects are refused with a message naming what to switch on. Counts (estimate): Phase 1
about 45 catalogue rows, Phase 2 about 70, Phase 3 about 50, Phase 4 about 60, Phase 5 about 25, not built about 20.

Counted in the catalogue (24 December 2026): of 257 rows 241 are built and 16 are no physics fault or have no kind of their own. None is
open. A broken rod is refused on the D2, the tripod and the hexapods, and a second one on the H4 (the row says so).

## Risks

- Faults in the plant object reach feedforward and the torque monitor: handled by the pristine model; spike 1 decides.
- Energy budget residuals at discrete events: the `fault` row, tested for every kind (budget closes to the machine's
  existing tolerance).
- Changing `Snapshot`/FMU state breaks old snapshots: version bump, `serde(default)`.
- Reduced-coordinate delta models have no concept of a lost constraint: spike 3 may find the penalty model too stiff to
  integrate at the base step; fallback is a Lagrange-multiplier degraded model, and if neither works the delta rod break
  is refused and only the sheared-arm fault ships.
- Healthy results must not move: golden-trace test in every phase.
- Scope: this is a long project. Phases 0, 0b and 1 deliver friction, the torn belt and a delta with a sheared arm.
  The delta's **broken rod or arm** came with Phase 5 after spike 3. Later phases can stop at any boundary.

## Verification (every phase)

1. `cargo check -p <crate>` while working, `cargo clippy -p <crate>` when a part is done; one targeted test with
   `cargo nextest run --cargo-profile quick -p <crate> -E 'test(=name)'`.
2. Per fault: hand-calculated expectation in the test comment (a torn belt on mass m coasts at constant v with no force;
   a friction scale s raises the steady drag torque by exactly s times its Coulomb level; a lost-magnet fraction f cuts
   torque per amp to (1 - f); a pendulum period for the lost delta arm), seen failing without the change.
3. Healthy golden traces unchanged; budgets close with a fault.
4. `pwsh tools/prepr.ps1` once before the pull request.
5. End to end by hand: `sim-cli run t-gantry --cycle --set 'fault=[{part="belt.2",kind="cut",severity=1.0,start_s=1.0}]'`
   shows the trip, then the app panel.
