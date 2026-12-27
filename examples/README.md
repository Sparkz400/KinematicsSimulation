# Examples

One small example per task of the [user guide](../docs/user-guide.md), each with the command that runs it and what to
look at in its output. Run them from the repository's root, with `sim-cli` built (`cargo build --release -p sim-cli`,
then `target/release/sim-cli`, or `cargo run -q --release -p sim-cli -- ...` in place of `sim-cli`). Every `sim-cli`
command in a `bash` block below is run by the test `crates/sim-cli/tests/examples.rs`, and the Python script by
`crates/sim-py/tests/test_examples.py`, so they keep working as the program changes.

Where a task needs a whole config, the example takes a shipped one and changes it with `--set`: a config file has to be
complete (some 700 lines, [config reference](../docs/config-reference.md#rules)), and a copy here would fall behind the
shipped one.

The first part is a gallery: one recipe per question users ask, with the output it printed on 24 December 2026 (wide
CSV cut to its first columns, marked `...`). The second part, from [A path on two axes](#a-path-on-two-axes), shows
each input format.

- [Will this motor do it?](#will-this-motor-do-it)
- [Which is the cheapest motor that passes?](#which-is-the-cheapest-motor-that-passes)
- [How fast can this path go?](#how-fast-can-this-path-go)
- [What happens in an E-stop?](#what-happens-in-an-e-stop)
- [Where does the energy go?](#where-does-the-energy-go)
- [Does input shaping help here?](#does-input-shaping-help-here)
- [Fit my machine from a drive trace](#fit-my-machine-from-a-drive-trace)
- [Drive the sim from my own controller (Python / FMU)](#drive-the-sim-from-my-own-controller-python--fmu)

## Will this motor do it?

The T-gantry's default cycle with a Siemens 1FK2104-5AK in place of the config's motor, and the converter the catalogue
pairs with it (16 s):

```bash
sim-cli verdicts t-gantry --motor 1FK2104-5AK
```

```text
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result
motor-peak,a,0.1089,1.000,ok
motor-thermal,a,4.568,100.0,ok
motor-s1,a,0.1736,2.399,ok
motor-speed,a,201.4,837.8,ok
drive-current,a,0.3183,3.000,ok
...
settling,,0.00004948,0.0001000,ok
belt-tension,,333.0,1805,ok
belt-least-tension,,205.0,0,ok
guide-load,,173.9,23470,ok
guide-life,,837199569,20000,ok
thermal-warm-start,,0.000004999,0.1000,ok
```

One row per check (and per motor where it has one): `value` against `limit`, `result` ok or FAIL. Every row is ok,
so the motor does it on the nominal parameters. `motor-peak` is the share of the peak torque used (0.11), `motor-thermal`
the winding's rise in K against its rated rise, `settling` the tool's error in the dwell in metres against the
tolerance. The nominal parameters are not the whole answer: `--bands --worst` searches the worst corner of every
`[estimate]`'s error band (minutes, thousands of cycles; [user guide](../docs/user-guide.md#see-which-unknown-parameters-matter-and-judge-with-error-bands)).

## Which is the cheapest motor that passes?

Every Siemens 1FK2 motor on the EXCT-30's cycle, each with its converter (half a minute on 16 threads):

```bash
sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2
```

```text
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 28 candidates
Search time on 16: ... s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k,...
,1FK2204-5AF,,6SL3210-5HE10-8UF0,siemens,400v,2.90,5.80,ok,settling,0.5944,3.4443,21.86,...
,1FK2204-5AK,,6SL3210-5HE11-5UF0,siemens,400v,2.90,5.80,ok,settling,0.5946,3.4443,25.70,...
,1FK2204-6AF,,6SL3210-5HE11-0UF0,siemens,400v,3.50,7.00,ok,settling,0.5026,3.4132,12.36,...
,1FK2205-2AF,,6SL3210-5HE11-0UF0,siemens,400v,3.75,7.50,ok,gearbox-radial-load,0.5009,3.5243,14.30,...
...
```

Passing candidates first, cheapest first. No catalogue has prices, so `cost_kg` (the installed mass of motors and
gearboxes, both motors here) stands in. The first row is the answer: its `tightest_utilisation` is 0.59 (the tool's
error in the dwell), which leaves 41 % for an estimate that is off. The lighter 1FK2104 fail `settling` and stand further
down. Leave out `--series` for the whole catalogue, add
`--robust N` to judge each candidate on N samples of the error bands, `--rank-by margin` to sort by reserve.

## How fast can this path go?

The corner of [`corner.path`](corner.path) on the T-gantry, first within the configured axis limits, then as fast as
the motors and belts allow (5 s each):

```bash
sim-cli analyze t-gantry --path examples/corner.path
sim-cli analyze t-gantry --path examples/corner.path --time-optimal
```

```text
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,...,path_error_peak_m,...
a,2.128000,0.539364,0.187148,201.5396,0.1424,0.1474,...,1.386e-4,...
b,2.128000,0.300413,0.090240,201.5603,0.0792,0.0711,...,1.386e-4,...

motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,...,path_error_peak_m,...
a,1.658000,0.705184,0.235732,396.4160,0.1858,0.1856,...,1.847e-4,...
b,1.658000,0.395395,0.154408,396.5898,0.1043,0.1216,...,1.847e-4,...
```

`cycle_s` is the path plus 0.3 s of rest: 1.83 s of motion become 1.36 s. The motors use only 0.19 of their peak
torque in the faster plan, because the axes' jerk limit (100 m/s³ by default) decides nearly everywhere; with
`--set axis.x.max_jerk_m_s3=...` (and `axis.z`) raised the path gets faster still, until a motor or belt rating binds. The
path error grows from 0.14 to 0.18 mm: check it against your tolerance. A time-optimal plan keeps every rating that
holds at a point of the path and, by a prediction, the motors', drives' and gearboxes' limits over the cycle; it does
not know the settling, so run `verdicts` on it as well.

## What happens in an E-stop?

A category 0 stop (the torque off at once) of the T-gantry's cycle at three moments of a grid and where
it is worst for the X speed and the Z speed (10 s):

```bash
sim-cli stop t-gantry --points 3
```

```text
moment,trigger[s],tool_distance[m],stop_time[s],stood,peak_deceleration[m/s2],hard_stop,peak_dc_link[V],braking_resistor_energy[J],tripped,x_distance[m],z_distance[m],...
grid,0,0.002003,0.0333125,true,67.753,false,155.14,0.0000,false,0.000082,0.002001,...
grid,2.0263125,0.027421,0.243875,true,128.973,false,155.18,0.0000,false,0.026935,0.005166,...
fastest_x,2.08,0.027646,0.244,true,120.832,false,155.17,0.0000,false,0.027168,0.005144,...
energy,2.087,0.027634,0.2439375,true,121.549,false,155.17,0.0000,false,0.027156,0.005143,...
grid,4.0526875,0.000641,0.0055625,true,30.073,false,183.96,0.0000,false,0.000093,0.000641,...
fastest_z,4.412,0.007377,0.032375,true,98.949,false,155.15,0.0000,false,0.000260,0.007377,...
worst,2.08,0.027646,0.244,true,120.832,false,155.17,0.0000,false,0.027168,0.005144,...
Worst stop: triggered at 2.0800 s (fastest_x)
Stop verdict: stop-dc-link: 184.0 / 257.6 ok
```

`tool_distance` is how far the tool travels after the trigger: 27.6 mm at worst, in 0.24 s, with no end stop hit
(`hard_stop` false) and the DC link at most 184 V against its 258 V trip level. `z_distance` is the hanging axis's
fall. The further columns are each axis's speed at the trigger, when the brakes held, the gearboxes' peaks and the
work each brake took. 30 ms of the way are the brakes' engagement time, which every stop counts (with brakes that hold
at once, `--set brake.engage_delay_s=0`, 8.9 mm). `--category 1` brakes on the drives' quick-stop ramp first,
`--category 2` brakes and holds ([user guide](../docs/user-guide.md)).

## Where does the energy go?

The T-gantry's default cycle with its energy budget written to a file (22 s; `target/` keeps it out of the
repository):

```bash
sim-cli analyze t-gantry --budget target/budget.csv
```

`target/budget.csv`:

```text
item,energy_j,share
supply,1.442705e2,1.000000
copper.a,3.404412e0,0.023597
copper.b,2.922690e0,0.020258
resistor,6.475395e0,0.044884
discharge,0.000000e0,0.000000
line_module,2.885410e0,0.020000
power.guide_x,5.101343e1,0.353596
power.guide_z,1.912719e1,0.132579
...
power.shaft_a,2.472769e1,0.171398
power.shaft_b,2.472768e1,0.171398
power.gearbox_a,4.532235e0,0.031415
power.gearbox_b,4.454825e0,0.030878
power.belt,2.937515e-3,0.000020
...
unaccounted,2.032634e-6,0.000000
```

144 J a cycle from the supply: half goes into guide friction (35 % X, 13 % Z), a third into the motor shafts' friction,
6 % into the gearboxes, 4 % into the windings' copper, 4 % into the braking resistor and 2 % into the line module. The
rows add up to the supply; `unaccounted` (2 µJ) is the integration's error. The [user
guide](../docs/user-guide.md) names every row. `--breakdown FILE` splits the motor torque instead (inertia, gravity,
friction, rest).

## Does input shaping help here?

The EXCT-30 ships with an input shaper at 25 Hz (and a second at 17.5 Hz). Its cycle with the shaper and without
(5 s each):

```bash
sim-cli analyze t-gantry --config crates/machine-t-gantry/exct-30.toml --set effects.input_shaping=true
sim-cli analyze t-gantry --config crates/machine-t-gantry/exct-30.toml --set effects.input_shaping=false
```

```text
motor,cycle_s,peak_torque_nm,...,utilisation,...,path_error_peak_m,...,tracking_error_peak_m,dwell_error_peak_m,...
a,2.048000,3.705208,...,0.2992,...,4.411e-4,...,5.066e-4,3.681e-5,...
b,2.048000,3.067663,...,0.2481,...,4.411e-4,...,5.066e-4,3.681e-5,...

motor,cycle_s,peak_torque_nm,...,utilisation,...,path_error_peak_m,...,tracking_error_peak_m,dwell_error_peak_m,...
a,1.852000,4.333621,...,0.3494,...,5.340e-4,...,5.876e-4,6.322e-5,...
b,1.852000,3.560725,...,0.2873,...,5.340e-4,...,5.876e-4,6.322e-5,...
```

`dwell_error_peak_m`, the tool's swing while it should stand still, falls from 0.063 to 0.037 mm with the shaper, and
the peak torque by 15 %; the price is 0.196 s of cycle, since every stop waits for the shaper. On nominal parameters
both pass the 0.1 mm tolerance, so the shaper is not needed there: it was switched on, with a higher belt pretension and a
lower jerk limit, so that `settling` passes at the worst corner of the error bands. On the default T-gantry the same switch helps nothing (0.0514 against
0.0497 mm) and costs 0.082 s. To tune one: `sim-cli modes MACHINE` lists the resonances over the stroke, and
`profile.shaper_frequency_hz` goes to the one that rings ([user
guide](../docs/user-guide.md#tune-gains-and-use-input-shaping)).

## Fit my machine from a drive trace

A trace of the single belt axis (positions as encoder counts, speed in 1/min; the map file says which column is which)
fitted for moved mass, friction and a constant force (5 s):

```bash
sim-cli fit single-axis --trace datasets/example-synthetic-belt-axis/trace.csv --map datasets/example-synthetic-belt-axis/map.toml --set effects.payload=false
```

```text
quantity,of,config,fitted,standard_error,units
moved_mass_kg,x,9.685407e0,9.686350e0,3.128e-3,kg
viscous_friction_n_s_m,x,7.594324e1,7.597287e1,4.209e-2,N s/m
coulomb_friction_n,x,3.303061e1,3.299921e1,3.774e-2,N
constant_force_n,x,-1.426066e-4,3.323101e-3,1.138e-2,N
presliding_stiffness_n_m,x,7.583133e5,7.952970e5,1.489e5,
Moved mass, axis x: +0.001 kg ± 0.003. Add this to the masses that move with the axis. The trace cannot tell load mass from rotor and pulley inertia.
Viscous friction, axis x: × 1.000 ± 0.001. Scale the viscous friction of the axis's guide and of the motor shafts by this factor; the trace cannot tell the two apart.
Coulomb friction, axis x: × 0.999 ± 0.001. Scale the Coulomb friction and stiction of the axis's guide and of the motor shafts by this factor; the trace cannot tell the two apart.
Constant force, axis x: +0.003 N ± 0.011. The measured axis needs this much more than the config gives: a weight, an incline or a cable pull the config lacks.
```

The trace was made by the simulator, so the fit finds the config again: each value within about one standard error of
it. On your machine's trace, the sentences say what to change in the config and by how much; a correction several
standard errors from zero is real, one within them is not. Record a trace by
[docs/measurement-procedure.md](../docs/measurement-procedure.md), write its `map.toml` after
[`datasets/template`](../datasets/template/), and check it first with `sim-cli replay` (below: [A drive trace with
its map file](#a-drive-trace-with-its-map-file)). `identify` reads resonances and inertia from a trace as well.

## Drive the sim from my own controller (Python / FMU)

**Python.** [`crates/sim-py/examples/own_controller.py`](../crates/sim-py/examples/own_controller.py) measures the
inertia at the motor of the single axis, tunes a PD for 20 Hz on it, runs it at 1 kHz through the drive's torque mode
on the move the built-in cascade runs, and judges both runs with the same checks. Needs the module `kinematics_sim`
([docs/python.md](../docs/python.md)):

```sh
python crates/sim-py/examples/own_controller.py
```

```text
single-axis: inertia at the motor 0.0002311 kg m^2
built-in cascade: peak torque 0.599 N m, RMS 0.265 N m, RMS current 0.248 A, failing checks: none
own PD:           peak torque 0.594 N m, RMS 0.263 N m, RMS current 0.247 A, failing checks: none; 7.19e-03 rad from the target at the end
```

Your controller against the drive's: the PD needs about the cascade's RMS torque (0.263 against 0.265 N m) and passes
every check, but, having no integrator, stops 0.0072 rad short of the target against the guides' friction: add an I
part and run it again. The verdicts judge your run as they judge the built-in drive's.

**FMU.** The same in any FMI 2.0 importer: [`fmu_controller.py`](fmu_controller.py) drives the single axis's FMU with
fmpy, the motor in torque mode (`command.mode.m = "torque"`, the torque in `command.torque.m`), a PD at 1 ms on a
20 rad move:

```sh
sim-cli fmu single-axis --out target/single-axis.fmu
python examples/fmu_controller.py target/single-axis.fmu
```

```text
inertia at the motor 0.0002311 kg m^2, kp 3.649 N m/rad, kd 0.05808 N m s/rad
time_s,setpoint_rad,angle_rad,error_rad,current_a
0.100,1.8169,1.7307,8.62e-02,0.294
0.200,10.0000,9.9190,8.10e-02,0.247
0.300,18.1831,18.1626,2.05e-02,0.046
0.400,20.0000,19.9816,1.84e-02,0.063
0.500,20.0000,19.9813,1.87e-02,0.064
0.600,20.0000,19.9813,1.87e-02,0.064
peak following error 9.741e-02 rad
```

The script measures the inertia at the motor with two torques (2.311e-4 kg m², as the Python module's; by hand
1.844e-4: friction and the gearbox's no-load torque differ between the two runs, and the belt stretches), tunes the PD for 20 Hz and runs the move: 0.1 rad (0.4 mm at the carriage) behind while it accelerates, and 0.019 rad short
at rest, where 0.064 A still push against the friction a PD without integrator cannot overcome. The current is the
winding's, through the drive's current loop. In Simulink, Dymola or OpenModelica the same two
inputs do it ([docs/fmi.md](../docs/fmi.md#your-own-controller-torque-and-velocity-mode)). These two run in
`crates/sim-py/tests/test_examples.py`, not in the `sim-cli` test (an `sh` block).

## A path on two axes

[`corner.path`](corner.path): line, arc, line on the T-gantry, the first path printed in the [overview](../docs/overview.md).

```bash
sim-cli analyze t-gantry --path examples/corner.path
```

Look at `cycle_s` (the path plus 0.3 s of rest) and `path_error_peak_m`, the tool tip's largest distance from the path.

[`curve.path`](curve.path): a line, a spline through two via points, a line.

```bash
sim-cli analyze t-gantry --path examples/curve.path
```

The same columns; the curve is slow where it joins the lines, because the curvature steps there.

## A path on three axes

[`delta-3d.path`](delta-3d.path): the delta picker D3 goes down, round a quarter arc in the vertical plane, across and
through a curve in space.

```bash
sim-cli analyze delta-d3 --path examples/delta-3d.path
```

One row per arm motor: `peak_torque_nm` and `utilisation` show which arm the path loads most.

## A G-code program

[`pocket.nc`](pocket.nc): the corner of `corner.path` in G-code (G18 plane, mm, feed per minute), read by its extension.

```bash
sim-cli analyze t-gantry --path examples/pocket.nc
```

`cycle_s` follows from the feeds: F is the speed along the path, with a stop between moves at different feeds.

## A drawing

[`plate.dxf`](plate.dxf): a rounded square of 100 mm and a hole of 30 mm, in the workpiece's own coordinates; `--frame` puts it into the machine.

```bash
sim-cli analyze delta-d3 --path examples/plate.dxf --frame 0,0,-0.85 --set program.dxf_speed_m_s=0.2 --set program.dxf_lift_m=0.02
```

## A trajectory file

[`move.traj`](move.traj): poses at times on the single belt axis; the controller runs a cubic curve through them.

```bash
sim-cli analyze single-axis --trajectory examples/move.traj
```

`tracking_error_peak_m` is how far the tool lags the poses at their times.

## A cam table

[`press-cam.csv`](press-cam.csv): a servo press cam for the slider-crank, slave = master + 0.6 sin(master), in place of
the config's cam segments.

```bash
sim-cli analyze slider-crank --set cam.run=true --set 'cam.table_file="examples/press-cam.csv"'
```

`peak_speed_rad_s` is about 100.5: the slope's peak 1.6 times the master's pi rad/s (30 strokes a minute) times the
gearbox's 20.

## Obstacles and a crash

A wall in the single axis's way, given with `--set obstacles=...` (in a config file it is the key `obstacles`), with the
crash and the drives' monitoring on.

```bash
sim-cli run single-axis --move 0.9 --time 1.5 --every 100 --set effects.crash=true --set effects.drive_monitoring=true --set 'obstacles=[{name="wall",centre_m=[0.75,-0.03,0.06],size_m=[0.1,0.2,0.2]}]'
```

The lines on the error stream: the planned clearance, the first contact (0.47 s), the contact force and how the drives
tripped and stopped. The signals go to the standard output as CSV (`--out FILE` writes them to a file).

## Pick from a moving conveyor

The shipped conveyor config of the planar delta D2: a part a second on a belt at 0.3 m/s.

```bash
sim-cli analyze delta-d2 --config crates/machine-delta-d2/conveyor.toml
```

The line `Conveyor:` says the picks a minute (60, all the belt brings), the tracking error during the grip and the parts
missed (0). Add `--set conveyor.pitch_s=0.5` and the delta misses parts.

## A duty mix for the motor search

The D2's own cycle three times to one conveyor shift, every 1FK2105 motor with its drive.

```bash
sim-cli search delta-d2 --config crates/machine-delta-d2/default.toml --config crates/machine-delta-d2/conveyor.toml --weights 3,1 --series 1FK2105
```

One row per candidate, passing and cheapest first: `thermal_utilisation` is the heat over the mix, the peaks the worst
of the two cycles. Leave out `--series` for every motor of the catalogue (some 40 s).

## A drive trace with its map file

The synthetic trace of [`datasets/example-synthetic-belt-axis`](../datasets/example-synthetic-belt-axis/): positions as
encoder counts, speed in 1/min; its `map.toml` says which column is which and how to convert it.

```bash
sim-cli replay single-axis --trace datasets/example-synthetic-belt-axis/trace.csv --map datasets/example-synthetic-belt-axis/map.toml --set effects.payload=false
```

Per motor the RMS and peak difference between trace and simulation, in torque and following error; small here, since
the trace was made by the simulator. `fit` and `identify` take the same two options.

## A `--set` sweep in Python

[`payload_sweep.py`](payload_sweep.py): the single axis at three payloads with the module `kinematics_sim`
([docs/python.md](../docs/python.md)).

```bash
python examples/payload_sweep.py
```

One CSV row per payload: peak and RMS torque rise with it, and `all_checks_pass` says whether every check passes.

## A task on several kinematics

[`pick-place-task.toml`](pick-place-task.toml) is the task file of `sim-cli compare-kinematics` (user guide, "Which
kinematics for a task"). It runs a motor search per machine, minutes in all, so the test leaves it out.

## A project

[`project/project.toml`](project/project.toml): two machines held to what a customer asked for, and the offer for one of them.

```sh
sim-cli project check examples/project
sim-cli project offer examples/project "Belt axis" --out offer.html
```

## An Asset Administration Shell

[`shell.toml`](shell.toml): who makes the machine, for `sim-cli aas`. Every name in it is made up.

```sh
sim-cli aas single-axis --motor 1FK2104-5AK --shell examples/shell.toml --out axis.aasx
```

## A slot in aluminium: does it chatter?

[`milling/slot-7075.toml`](milling/slot-7075.toml): the cut, the material and the tool tip's modes of a slot whose limit was
measured. Beside it the tip's measured response (`tip-feed.csv`, `tip-cross-feed.csv`, to be named in place of the modes)
and the measured limits (`stability-measured.csv`), all from Mahdi Eynian's dataset
[10.17632/x9vvn84xgw.2](https://doi.org/10.17632/x9vvn84xgw.2), CC BY 4.0, changed as each file's head says.

```bash
sim-cli milling --study examples/milling/slot-7075.toml
```

`depth` and `depth_in_time` hold the cut's depth against the depth from which it chatters, by two methods; `best_speed`
is the speed of the chart that takes off the most.

## Two robots in one space

[`cell.toml`](cell.toml): two SCARA robots that face each other and take turns at the tray between them.

```bash
sim-cli cell examples/cell.toml
```

One row per robot and zone says how long it waits; `cell_clearance` is the smallest distance between any two of their bodies.
Without the `[[zone]]` they collide.

## A task that turns its part

[`turning-task.toml`](turning-task.toml): two parts that lie at 15 degrees and are placed at 90 and at 0. It runs a motor search,
so the test only plans it.

```sh
sim-cli compare-kinematics examples/turning-task.toml --machines delta-d4,delta-d3 --series 1FK2
```

## Contact with a person, and a tool changer

[`contact.toml`](contact.toml) and [`tool-changer.toml`](tool-changer.toml) are to be appended to a copy of the single axis'
config.

```sh
cat crates/machine-single-axis/default.toml examples/contact.toml > axis-contact.toml
sim-cli contact single-axis --config axis-contact.toml
cat crates/machine-single-axis/default.toml examples/tool-changer.toml > axis-changer.toml
sim-cli verdicts single-axis --config axis-changer.toml
```
