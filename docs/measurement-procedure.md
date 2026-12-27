# Measuring a drive train for the simulator

Deutsche Fassung: [Messanleitung](de/messanleitung.md).

How to record traces on a real machine so that `sim-cli identify` and `sim-cli fit` can fit inertia,
friction, stiffness, damping and the drive's delays to them. This covers what to record, which test moves,
how fast to sample, how to export the trace, and how to read the result. Publishing the result is
described in [datasets/README.md](../datasets/README.md).

Everything here was tested on synthetic traces (the simulator's, and a motor model with LuGre friction,
encoder quantisation, noise and a current-loop lag) and on files built after the vendors' documented or
observed export layouts. One real machine has been read, the ISW ball screw bench
([datasets/isw-ball-screw-axis](../datasets/isw-ball-screw-axis/)), converted to CSV from its dSPACE recordings;
no vendor export of a real drive yet. Treat your machine as a test of this procedure, and report what did not fit.

## The short way: planned runs and a report

`sim-cli measure <machine> --plan DIR` writes two runs made for this machine, within its limits, and instructions: `fit` (each axis on its own,
slow and fast) and `check` (the same axes at other speeds), both to be driven without a payload. Recorded as in section 2, `sim-cli measure <machine> --trace fit.csv --check check.csv --report FILE.pdf`
matches friction and masses and says how exact the model is on the run it has not seen. A drive's export goes through a mapping file (`--map`, section 5).
Record the position setpoint from the same cycle as the position. The rest of this page is for more than that: stiffness, delays, a dataset to publish.

## What you need, and which run gives what

At the machine:

- the machine with its safety functions working (section 1), one axis free to move over part of its travel, and somebody who may
  operate it;
- the drive's own tool with its trace function (Startdrive, TwinCAT Scope, the CODESYS trace) and access to the drive;
- from the data sheets and the drive: the motor's rated torque and rotor inertia, the gearbox ratio, the travel per motor
  revolution (pulley radius or screw lead), the encoder's counts per revolution, the drive's cycle times, loop gains and filters;
- the mass that is on the axis while it is measured (payload, gripper, cables), weighed;
- a computer with `sim-cli` or the app ([installing a release](install.md)); it can do its part later, at a desk.

Which run (section 4) gives which value, the row of the report it is read off, and the key it is entered under in a copy of the
machine's config. The keys are those of the belt axis (`single-axis`); [config-reference.md](config-reference.md) has the other
machines'. `i` is the gearbox ratio, `r` the pulley radius.

| Wanted | Run and sample time | Read off (`fit`; `identify`) | Entered under |
| --- | --- | --- | --- |
| Moved mass | `inertia-sines` or `cycle`, 1 ms | `moved_mass_kg`; `inertia_kg_m2` | `mass.carriage_kg`: add the difference between fitted and config; from `identify` (J − rotor − gearbox − pulley / i²) (i / r)², less the payload |
| Viscous friction | `inertia-sines` or `friction-map`, 1 ms | `viscous_friction_n_s_m`; `viscous_nm_s_rad` | `friction_x.viscous_n_s_m` and `motor.friction_viscous_nm_s_rad`: both times fitted / config |
| Coulomb friction | `friction-map`, 1 ms | `coulomb_friction_n`; `coulomb_nm` | `friction_x.coulomb_n`, `friction_x.stiction_n`, `motor.friction_coulomb_nm` and `motor.friction_breakaway_nm`: all times fitted / config |
| Stribeck speed | `friction-map`, 1 ms | not given; `stribeck_speed_rad_s` | `friction_x.stribeck_m_s`: times r / i |
| Presliding stiffness | `slow-reversal`, 1 ms or faster | `presliding_stiffness_n_m`; `presliding_stiffness_nm_rad` | `friction_x.bristle_stiffness_n_m`: from `identify` times (i / r)² |
| Constant pull | any run that turns both ways, 1 ms | `constant_force_n`; `constant_torque_nm` | a slope: `geometry.incline_deg`; a cable's or spring's pull has no key |
| Belt stiffness | the drive's frequency response, or ordinary moves | `stiffness_factor` (`--stiffness`), or the factor `--sweep` prints; `stiffness_nm_rad` | `belt.stiffness_ea_n`: times the factor, once the masses are right |
| The drive's delays | any run, at the current-loop cycle | not given; `current_loop_time_constant_s`, `current_loop_dead_time_s` | compared with `drive.torque_filter_s` and `drive.current_delay_cycles`; the gains and filters themselves are entered as the drive has them |

Enter a value with its uncertainty: `[bounds]` takes the key with a low and a high value, the value ± 2 standard errors. Then replay the
`cycle` recording on the changed config (`sim-cli replay MACHINE --config FILE --trace cycle.csv --map map.toml`): the torque
difference has to be smaller than before, on a recording nothing was fitted to as well.

## Contributing a measured machine, step by step

Measured data is the only way to show that the simulator matches a real machine, and every dataset that comes in
adds a row to [datasets/RESULTS.md](../datasets/RESULTS.md). A gearbox alone on a bench is welcome too, its friction and
temperature without a load or its transmission error: it needs no machine, only the columns in
[datasets/README.md](../datasets/README.md), and steps 2 to 5 do not apply. What the dataset of a machine needs, in order:

1. **Pick the machine.** One the simulator has (`sim-cli list`): a belt or screw axis, a gantry, a delta, a SCARA, an
   arm. The axis has to be able to move freely over part of its travel with the safety functions on (section 1).
2. **Record at least two recordings of the machine's real work**, without changing anything between them:
   - a **cycle** (section 4, `cycle`): the move the machine makes in production, 5 to 30 s, out and back. The first
     trace recording of the dataset is the one the free values (mass, friction, a constant force) are fitted on;
   - one or more **checks**: other moves of the same machine (a different speed, a sine, a `friction-map` with
     constant speeds both ways). Nothing is set from them, so they show whether the fit holds beyond its own data;
   - if the drive offers it, a **frequency response** (motor torque to motor speed) at one or more positions: it
     checks the first mode.
3. **Record these signals per motor** (section 2): position setpoint, position actual, speed actual, torque actual;
   the torque setpoint if the drive gives it. **Sample time**: 1 ms (the position cycle) for the cycle, the checks
   and the friction map; the current-loop cycle (62.5 to 250 µs) for a torque step or a noise excitation
   (section 3). Keep the drive's loop gains and filters as in production, and write them down.
4. **Export** each recording as the drive's tool exports it (section 5: Startdrive CSV, TwinCAT Scope CSV, CODESYS
   trace, or any CSV with a header) and do not edit the numbers. A frequency response goes in a CSV with the columns
   `frequency_hz`, `gain_rad_s_per_nm` (and optionally `phase_deg`).
5. **Lay out the folder** `datasets/<id>/` by copying [datasets/template/](../datasets/template/):

   | File | What |
   | --- | --- |
   | `dataset.toml` | the metadata (below) |
   | `README.md` | the machine, the drive settings, per file its test move, and anything odd |
   | `<recording>.csv` (or `.txt`, `.trace`) | one file per recording, as exported |
   | `map.toml` | one mapping per export format: which column is which signal, in which unit |
   | `machine.toml` (optional, recommended) | the machine as a config of the simulator's machine, every value you changed marked `[source]`, `[catalogue]` or `[estimate]` |

6. **Fill in `dataset.toml`**: `[dataset]` id (the folder's name), title, description, **licence**, contributor (an
   organisation or `anonymous`), recorded (year and month only), `synthetic = false`; `[machine]` kind,
   transmission, mounting, travel per motor revolution, payload, `simulator` (the simulator's machine id, e.g.
   `"screw-axis"`), `config` (`"machine.toml"`) and `set` (single values on top of the config, as `--set` takes
   them, e.g. `["effects.payload = false"]`); `[drive]` vendor, family and cycles; `[motor]` family, rated torque,
   rotor inertia, encoder counts; one `[[recording]]` per file with `file`, `map`, `test` and `sample_time_s`.
   [datasets/README.md](../datasets/README.md) lists every key.
7. **Licence.** We suggest **CC BY 4.0** (`CC-BY-4.0`): anyone may use the data, naming you. CC0-1.0, CC-BY-SA-4.0,
   ODbL-1.0 and PDDL-1.0 are accepted too. Only offer data you may publish: measured on your own machine, or
   published by its owner under one of these licences (then name the source and its DOI in the README).
8. **Anonymise** (the list in [datasets/README.md](../datasets/README.md#anonymisation)): no names, e-mail
   addresses, IP addresses or Net IDs, paths, serial numbers, customers or sites; the date to the month.
9. **Check and report:**

   ```text
   sim-cli check-dataset datasets/<id>
   sim-cli fit --dataset datasets/<id> --report report/
   ```

   The first must print no problem. The second replays every trace recording on the machine and config the
   dataset names, fits the free values on the first, and writes `report/report.md` with the torque difference
   (RMS and worst sample, in N m and as a share of the peak) on the fit recording and on each check, the fitted
   values against the config's with their standard errors, the config's `[bounds]`, the first mode against each
   measured frequency response, the torque plots as SVG, and the numbers as CSV. A bad fit is not a reason to hold
   the data back: it is what the simulator has to learn from.
10. **Offer it**: open an issue with the form "Offer a measured dataset" (it asks for all of the above), or a pull
    request with the folder. Then `UPDATE_RESULTS=1 cargo test --release -p sim-cli --test results` adds its row to
    [datasets/RESULTS.md](../datasets/RESULTS.md).

Sections 1 to 7 below say how to record each test move and how to read what `identify` and `fit` give.

## 1. Safety first

The test moves run the axis without the machine's usual sequence and some of them with loops detuned.

- Run them only with the safety functions active (STO / SS1, limit switches, software limits set inside
  the free travel). Keep a hand on the stop.
- Start every move at a tenth of its speed and torque and work up.
- A vertical axis: never lower the speed-loop gain or step the torque on it without a counterweight or the
  brake's holding margin checked; the friction and step tests are for horizontal axes or with the load
  removed.
- The torque step and the noise excitation can excite the belt. Watch the first ones and stop at any
  growing oscillation.

## 2. What to record

Per motor, at the motor shaft. The names are the usual ones; the mapping file (section 5) tells the importer
which is which and what unit each has.

| Signal | Needed for | SINAMICS S120 / S210 (Startdrive trace) | TwinCAT 3 (Scope) | CODESYS SoftMotion (trace) |
| --- | --- | --- | --- | --- |
| Position setpoint | replay, position-loop lag | r2665 (LU) | `NcToPlc.SetPos` (user unit) | `fSetPosition` (u) |
| Position actual | all | r2521 (LU), or r482 (raw encoder count, wraps) | `NcToPlc.ActPos` | `fActPosition` |
| Speed actual | all (optional: the slope of the position) | r61 (1/min, unsmoothed) | `NcToPlc.ActVelo` | `fActVelocity` |
| Torque actual | all | r80 (N m) | the drive's process data, e.g. CiA 402 0x6077 (‰ of 0x6076) | `fActTorque` (N m at the gearbox output) |
| Torque setpoint | current-loop lag | r79 (N m) | e.g. 0x6071 target torque, or the drive's internal setpoint | `fSetTorque` |

Notes:

- The torque actual is what the drive estimates from the current (k_T × I_q); that is what the fit takes as
  the torque at the shaft. Torque ripple and the k_T's temperature drift show up as friction noise.
- The TwinCAT NC axis has no torque in `NcToPlc`; add the drive's own torque value to the Scope.
- CODESYS SoftMotion gives the torque at the gearbox output; set `scale = 1 / ratio` in the mapping to refer it
  to the motor.
- Positions in LU, increments or mm need `per_rev` in the mapping: units per motor revolution. For SINAMICS,
  LU per motor turn = p2506 × p2505 / p2504.
- A raw encoder count (r482, a 32-bit counter) wraps; give `wrap = 4294967296`.

## 3. How fast to sample

| What | Sample time | Why |
| --- | --- | --- |
| Inertia, friction, cycle replay | 1 ms (the position cycle) | The fit averages over ±5 ms. |
| Position-loop lag | the position cycle | |
| Current-loop lag | the current or speed cycle (62.5 to 250 µs) | The lag is a few cycles long; at 1 ms only its dead time is resolved, and a shorter time constant is reported as 0 ± one row. |
| Torque step (ringing) | ≤ 1/20 of the ringing period: 125 µs for 400 Hz | The damped sine is fitted per row. |
| Frequency response from a trace | the current-loop cycle, 125 µs or faster | At 1 ms the hold of the torque moves the dip by 10 % at 125 Hz (tested). |
| Slow reversal (presliding) | 1 ms or faster, slow enough to give four rows in the swing (below) | |

A trace buffer is limited: record the long, slow tests at 1 ms and the short, fast ones at the fast rate,
as separate recordings.

## 4. The test moves

Each test is one recording. The names are the `test` values of a dataset.

### inertia-sines: inertia and viscous friction

A speed setpoint that is a sum of two sines, e.g. 50 % of rated speed at 1 Hz plus 15 % at 3.7 Hz, for 4 s,
within the travel. Accelerations of 30 to 60 % of the axis's limit. It has to turn the motor both ways:
one direction alone cannot tell Coulomb friction from a constant torque. Position control with the
machine's normal gains is fine.

### friction-map: Coulomb, viscous, Stribeck

Constant speeds both ways, each held at least 0.5 s after the speed has settled: e.g. ±0.25, ±0.4,
±0.6, ±1, ±1.6 and ±2.5 % of rated speed, then ±5, ±10, ±25 and ±50 %. The plateaus at low speed are where
the Stribeck drop is; the fit keeps it only where the trace shows it clearly above its noise, and reports
the breakaway torque (`stiction_nm`) and its speed (`stribeck_speed_rad_s`) then. Moving fast through low
speeds does not do: a passage of a few ms shows a lower peak than the steady curve (LuGre's frictional lag;
in the tests the sines alone gave 0.067 N m for a true 0.080 N m, with the plateaus 0.077 N m).

Record it warm (after 20 minutes of the cycle) and, if friction matters, cold as well: the viscous part of
grease changes by tens of percent.

### slow-reversal: presliding (LuGre σ0)

A position sine of small speed through zero: e.g. 0.3 rad/s amplitude at 0.5 Hz at the motor, for 6 s.
After each reversal the friction swings from one sliding level to the other over the presliding angle
Tc / σ0 (µrad to mrad at the motor). The fit uses a reversal only if the swing ends while the speed stays
below 1 % of the top speed of the trace and spans at least four rows, so the reversal has to be slow:
an acceleration through zero speed below about 2 Tc / (σ0 (10 h)²) for the sample time h, which lets
the presliding angle take ten rows. A 20-bit encoder or better. Expect
an error of ±30 %; σ0 is a rough number from any drive trace.

### torque-step: stiffness and damping from the ringing

The speed loop's gain lowered as far as is safe (or torque control), a torque step of 10 to 30 % of rated
torque on a free axis, recorded at the fast rate for 0.1 to 0.3 s. The motor speed rings at the resonance
of motor against load. `identify --step-from T --step-to T` fits a damped sine on a quadratic trend
(the rigid acceleration) and reports its frequency and damping ratio; with `--motor-inertia J` (the
rotor's inertia from the data sheet plus what sits on the motor side of the belt or coupling) and the total
inertia from the same trace, also stiffness and damping of the two-mass model. A step with the speed loop
at full gain shows the closed loop, not the mechanics.

### noise-excitation or frequency-response: the two-mass model

Best: the drive's own frequency-response measurement of the mechanics (motor torque to motor speed),
exported as a table of frequency and gain. Converted to the columns `frequency_hz` and
`gain_rad_s_per_nm`, `identify --sweep FILE` fits it. Otherwise record a trace with a noise (PRBS) torque
added to the setpoint, at the current-loop rate, for 10 to 30 s; `identify --from HZ --to HZ` computes the
response torque to speed from it (Welch, Hann windows; the trace has to hold eight windows of four periods
of the lowest frequency, so 30 s for 1 Hz) and fits the model. The `response_lowest_coherence`
row says how clean the response is: below about 0.8 the band holds mostly noise, or a loop is
correlating the torque with the speed (lower the speed-loop gain).

The model: motor and load inertia joined by a spring with damping, and a viscous friction at the motor. The
response must hold the dip (anti-resonance), a peak above it, and at least three points below a third of
the dip. The total inertia comes from the part below the dip and should agree with the inertia of the
inertia-sines test; if it is clearly higher, friction is still bending the response at low frequencies
(start the response higher, or excite harder).

### Drive delays and filters (stage 3)

Recorded with any of the moves above. `identify` fits gain × first-order lag × dead time from the torque
setpoint to the torque (the current loop and its filters: needs the torque setpoint in the mapping, and the
fast rate) and from the position setpoint to the position (the position loop as a whole). The setpoint is
taken as held from row to row, as a drive holds it. A dead time below zero means the output leads the
setpoint: the two were recorded on different clocks or one is logged a cycle late. Correct the clock with
`time_offset_s` in the mapping, or note the offset. With velocity and torque feedforward the position follows
its setpoint so closely that only a dead time is left; that is the expected result.

### cycle: replay

The machine's real cycle without payload changes (on a delta, SCARA or arm one pick or drop is found: see the
swing below), for `sim-cli replay` and `fit`, which compare the trace
with the simulator's config of the machine. The replay starts from the trace's own first position and speed (a run-up
before the first row), so a trace may start and end in motion. The simulator's trace holds in each row the setpoint the
drive worked with up to that row, the one of the cycle before; a source that records the setpoint its loop compares
with the position of the same cycle (the ISW bench's dSPACE recordings) is one cycle ahead: give its setpoint
`time_offset_s` = one position cycle in the mapping, and the following errors compare.

### swing: a delta, a SCARA or an arm

Where the motors do not turn in proportion to the axes (the delta's arms), or the inertia a motor turns changes
with the pose (a SCARA's or an arm's elbow), `fit` regresses the motor torques on the machine's own rigid model
(τ = Y(q, q̇, q̈) θ, in the motors' coordinates) and fits the payload's mass (a factor), and per motor an added
inertia, viscous and Coulomb friction and a constant torque. The same cycle as above does, but better is a
swing: every axis about the start pose with its own amplitude and frequency (on the delta 0.2 m across at 0.6
and 0.9 Hz and 0.06 m up and down at 1.1 Hz; on the SCARA 0.8, 0.35 and 0.8 rad and 40 mm at 0.5 to 1.1 Hz),
faded in and out over a second, 8 s, with the payload held. Over much of the range, so that gravity changes
with the pose; at several frequencies, so that inertia and friction are told apart. The values the trace cannot
tell apart (their estimates correlate by more than 0.95) are named on the error stream: only their sum is
known. A rotor and its arm's own inertia about the joint are always one value.

On an arm or a SCARA (a URDF chain) the fit also takes each link's mass factor (its mass, first moment and inertia
together, as the URDF would be scaled) and the change of its first moment along x, y and z of its frame. Many of
these the rigid model only knows in sums: a link turning about a fixed axis adds to its motor's inertia and nothing
else; quill, flange and payload sit on one axis and act as one mass. Others only a trace that moves the right joints
tells apart: a link's weight against a constant torque only where its joint swings. The fit keeps a value of its own
only where no value's variance is inflated by more than 100 by the others' (less than a tenth of its column outside
what the others explain); every other one is folded into the values before it, payload and motors first, and the
advice names each value's share (`fit-combined`: the change shown is its own change plus each factor times the
folded one's). For a link's mass, swing the joints it hangs on over much of their range, against gravity. On the
six-axis arm with its gears elastic (as shipped) the load is put where the gears' twist holds it: each motor's angle
less the twist its torque holds through the gear's stiffness (a two-mass model per joint), the rotor at its own
acceleration. The torque and every column of the fit are smoothed alike over ±40 ms, which takes the gears' ringing out;
over less where a trace's moves are too short for that (the four-arm delta's 60 ms lifts: ±30 ms), but never less than
one period of the machine's lowest mode.
With link 2 1.2 and link 3 1.3 times heavier, link 2's value came out + 0.558 ± 0.025 for 0.565 (before 14 November
−9.4: the rigid model at the motors' angles took the twist for the links' motion). Swing well below the gears'
resonance (on the arm joint 2 rings at some 9 Hz).

A payload picked or dropped during the trace is found in the torques (no trace has a gripper column): the payload's
factor is fitted before and after every row in turn, and the row that leaves the least sum of squares is the step,
where the factors before and after differ by more than six standard errors more than they do on the config's own
replay (which holds the payload all along). On the delta a pick at 3.5 s came out at 3.503 s ± 0.001 s, the factor 0
before and 1 after within 0.01. Several steps are found one after the other, each in a stretch between those found
so far, up to eight: a pick at 2.5 s and a drop at 5.5 s came out at 2.489 ± 0.019 s and 5.502 ± 0.002 s, × 0.006,
0.990 and 0.007 ± 0.015. A step has to lie a tenth of the trace away from its ends and from the other steps. On a
gantry or a single axis (the fit per axis) a step gives each axis a column of its own, the payload's force from the
step on; the advice (`fit-axis-payload-step`) gives its time and the change of the payload's factor (+1 picked, −1
dropped), as do the rows `payload_step_s,<axis>` and `payload_factor_change,<axis>`, and the axis's values are those
before the first step.

### moves: belt stiffness without a sweep

`fit --trace FILE --stiffness` fits the belts' stiffness (`belt.stiffness_ea_n`, or the spring named with
`--stiffness-key`) to how the trace's own moves ring: the config is replayed with the stiffness times a factor,
and the factor is the one whose motor torques, less their mean over ±10 ms, match the trace's. The config's
loops, filters and friction damp the ringing in the replay as they do on the machine, so a cycle or a few
ordinary moves at the machine's limits do; the masses have to be right first. What rings the belt is the jerk
at the ramps and, at speed, the motor's ripple and cogging sweeping through the mode. The fit is refused
(`fit-move-not-excited`) where the factor's standard error is above a tenth of it, the best factor lies at an
end of 0.25 to 4, or the trace's ringing power is below 1.25 times what the fitted replay leaves of it (the
replay explains an RMS of less than half its residual: the move rings at its noise level): on the single axis a move of 2 mm at 1 m/s³ and 0.2 m/s² is refused, two moves of 0.8 m at the
config's limits give 0.708 ± 0.015 for a belt of 0.7. A sweep stays the better measurement where the drive
offers it.

## 5. Exporting and mapping

| Format | Export | Read as | What is confirmed |
| --- | --- | --- | --- |
| `sinamics` | Startdrive / TIA Portal trace: "Export measurement" as CSV | A table: the line before the first line of numbers holds the names, with units in `[..]` or `(..)`, or a line of units under it; `;`, `,` or tab; decimal comma where the separator is not a comma. | Siemens documents only that the export exists, not its layout. The fixture is an assumption. The native `.ttrecx` (a ZIP of XML and binary, known only from a reverse-engineered reader) is not read. |
| `twincat` | TwinCAT 3 Scope View, export to CSV, full header | The header block of key/value pairs per channel (`Name`, `SymbolName`, `SampleTime[ms]`, `Unit`, ...), then a time and a value column per channel, in ms from the start (or FILETIME stamps). Channels of different sample times, padded cells and the `EOF` line are handled. | The layout of real exports of Scope 3.4 (the test data of the pytcs project). The values are taken as exported; whether Scope applies `ScaleFactor` and `Offset` before export is not confirmed, so check one value against the drive. The `.svdx` is not documented and not read. |
| `codesys` | CODESYS trace: "Save trace" as `.trace`, `.txt` or `.trace.csv` | `.trace`: UTF-16 XML, `Values` and `Timestamps` per variable, µs where `MicroSeconds` is true, else ms. `.txt`: one time column with its unit in the header. `.trace.csv`: a data block per variable. | Real exports of a CODESYS V3.5 SP20 based IDE (MOVIRUN). In the `.trace.csv`, µs is taken from `Flags` having bit 32 set; that was seen in one export and is not documented. |
| `csv` | anything else | as `sinamics`, with `time` naming the time column | |

Copy [datasets/template/map.toml](../datasets/template/map.toml) and keep the block of your format. The
mapping's motors are in the order of the machine's motors where it is replayed or fitted against a config.
All signals are resampled (linearly) onto one grid, the step of the first motor's position or
`sample_time_s`, over the time all of them cover. `time_unit` overrides the unit of a `csv` or `sinamics` time column (TwinCAT and CODESYS
exports state theirs, and the mapping may not). A time column without a unit is in seconds, unless its step is a drive
cycle in ms (a whole number of 125 µs from 0.5 on): a Startdrive export in ms without a unit then reads in ms, with a
note on stderr; `time_unit = "s"` keeps seconds. The data are the rows of numbers at the end of the file, the header the
line (and maybe a line of units) right above them; lines above that, metadata such as `Sample time;0,001`, are skipped
with a note. Times that do not rise are refused, naming the signal and the row. A misspelt key is refused, and so is a unit the importer
does not know unless `scale` says how to make N m of it.

Then:

```text
sim-cli identify --trace trace.csv --map map.toml --out report.csv --overlay overlay.csv
sim-cli identify --trace step.csv --map map.toml --step-from 0.05 --step-to 0.25 --motor-inertia 3.6e-5
sim-cli identify --sweep response.csv
sim-cli fit MACHINE --trace cycle.csv --map map.toml
sim-cli fit delta-d3 --trace swing.csv --map map.toml
sim-cli fit MACHINE --trace cycle.csv --map map.toml --stiffness
```

`--motor N` picks the motor of a multi-motor trace for `identify`.

## 6. Reading the report

One line per quantity: value, standard error, and the 95 % interval (value ± 1.96 standard errors):

```text
quantity,of,value,standard_error,ci95_low,ci95_high
inertia_kg_m2,m,1.049089e-4,1.165e-7,1.046806e-4,1.051373e-4
coulomb_nm,m,8.483956e-2,3.080e-4,8.423579e-2,8.544332e-2
friction_model_fit_percent,m,9.839305e1,,,
```

- The standard errors come from the least-squares covariance, widened for residuals that are correlated
  from row to row. They hold if the model is right. Where it is not (a friction that is not Stribeck, a
  second resonance), the error is larger than stated: compare the fits of two recordings of the same test.
  On synthetic traces of the static friction model, over 12 noise seeds, the scatter of viscous and
  Coulomb friction and the constant torque matched their standard errors (RMS of the z-scores below 2);
  on traces with LuGre friction and loops the values lay within 5 standard errors, or a few percent, of the
  true ones.
- `*_fit_percent` is how well the model reproduces the trace: 100 % × (1 − |measured − model| /
  |measured − mean|). Above 90 % for the friction model on the smoothed torque is good. Lower: look at the
  overlay; a periodic leftover is cogging or ripple, a leftover that follows the position is a load that
  changes along the travel.
- `*_following_error_fit_percent` is the same for setpoint − output, which says more where the output
  follows closely. It goes negative where the following error is mostly noise.
- A lag time constant of 0 ± one row means the trace cannot resolve it: record faster.
- No line for stiction, Stribeck speed or presliding stiffness: the trace did not show them clearly (see
  the tests above).

What the values are in the simulator's config: the total inertia is the rotor plus everything reflected to
the motor (`mass.*`, pulley and gearbox inertia); the friction values are the sum of the guide, the gearbox
and the motor bearings at the motor shaft. `sim-cli fit MACHINE` splits them by axis against a config.

`fit` writes the config's value, the fitted one and its standard error side by side, the config's from the
same estimate on its own replay of the trace, so that what the estimate gets wrong on both sides drops out. On a
delta, SCARA or arm the rows are `payload_factor` (1 for the config) and per motor `added_inertia_kg_m2`
(near 0 for the config), `viscous_friction_nm_s_rad`, `coulomb_friction_nm` and `constant_torque_nm`, at the
motor shaft with the gearbox's losses in them; the advice says the change. On an arm or a SCARA then per link
`link_mass_factor` (1 for the config) and `link_first_moment_x_kg_m` (`_y_`, `_z_`, near 0 for the config), only
those the trace tells apart; where the payload was picked or dropped during the trace `payload_factor_before`,
`payload_factor_after` and `payload_step_s` (its time and standard error) in place of `payload_factor`; with several
steps the factors after them and their rows are of `payload 1`, `payload 2`, ... Strain wave gears lose a quarter of
what passes them, and more on a heavier payload: that shows as more Coulomb friction on the joint that carries
it, and cannot be told from it. `--stiffness` adds `stiffness_factor` with its standard error and the RMS of
the ringing in the trace and of what the fitted replay leaves of it (the noise, where the fit is good).

## 7. What it does not do

- It does not tell where friction or inertia sit (guide, gearbox, motor): one motor's torque sees the sum.
- Backlash, a second resonance, or a stiffness that changes along the travel (a belt's free length) are not
  in the two-mass model; fit near the position the machine works at most.
- The friction model is static plus presliding; frictional lag at fast reversals is not fitted.
- The importers have been tested on files built after the vendors' layouts, not on files from real drives
  of this project. Expect the first real export to need a fix; please send it (anonymised) with the issue.
