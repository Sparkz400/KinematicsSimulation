# Roadmap

What is not built yet, or built and left open, collected from the "Left open" lists of [PROGRESS.md](docs/development/PROGRESS.md), the
commit messages since the 1.0.0 cut, and the "not covered", "shortcut" and "assumptions" passages of the
[model reference](docs/model-reference.md), [mechanisms](docs/mechanisms.md) and [validation](docs/validation.md).
No dates. What to verify before the release is in [TODO.md](docs/development/TODO.md).

## Needs a real machine or data

- Measured machines. One exists: the ball screw bench of ISW, University of Stuttgart
  (`datasets/isw-ball-screw-axis`, CC BY 4.0). After the fit on its S-profile, with the screw's efficiency from its
  lead angle, the replayed motor torque is 4.6 % of the peak off in RMS (27 % at the worst sample); on the two
  recordings kept as checks 13.1 % and 6.1 % (34 % and 25 %). The fitted moved mass is 57 kg below the config's 549 kg
  (92 kg before the efficiency): what is left is the screw shaft's inertia, a solid cylinder at its nominal diameter
  over 1.8 m in the model, whose threaded part and journals the source does not give; the held force at rest has the
  wrong sign on the constant-speed run; the model's first mode is 137 Hz against 123 to 134 Hz measured
  ([validation](docs/validation.md#against-measured-data)). No other machine has been measured, and the project's own
  test runs on a real axis (stages D2, D4 of the plan) have not been made.
- A drive's own trace export. The importers for SINAMICS, TwinCAT and CODESYS traces are tested on files built after
  the vendors' layouts and on the converted ISW recordings; no real export has been read. The layout of the
  Startdrive CSV export is not documented by Siemens and is assumed.
- A real PLC (Siemens, Beckhoff, CODESYS) against the OPC UA server. The server is prepared (secured endpoints, trusted
  client certificates, user and password, a checked type table, the clients' cycle jitter, Structured Text programs
  for TwinCAT and CODESYS, docs/plc.md); no PLC has connected yet and the ST files are not compiled.
- A measured stop: the stop categories and brake delays are checked against hand calculations only.
- The S210's DC link capacitance and chopper threshold: Siemens publishes neither. The capacitance is measured for
  one converter (6SL5310-1BE10-8DF0, `dc_link_measured.csv`); for every other converter both stay estimates.
- The motors' own bearings: Siemens gives their allowable radial forces only as diagrams; one frame size
  (1FK2205) is read into the catalogue, the others are not.
- The planar, linear and four-axis deltas: their makers publish no geometry or masses; those are estimates.
- Catalogue data: Festo prints no C and b (ISO 6358) for its VUVG valves; the shipped valve values stay estimates.

## Physics and planning

- Time-optimal plan: the limits over the whole cycle are kept by a prediction from the rigid model, not by a
  simulation; the parts' warming and the lives of bearings, guides and screws are not predicted. Also not in
  the plan: settling, the cable robots' tensions, the parallel SCARA's and the machine files' own checks, the wafer
  handler's wafer slip (an acceleration's length, no linear row), the arm on a track's guide load. A short piece
  whose speed curve rises into its end faster than the jerk allows is planned, but only at about the speed of its
  slowest place (0.263 s where the jerk alone allows 0.068 s).
- Coupled link bending (`effects.link_bending_reaction`): Lagrange's terms of second order in the small bending
  (centrifugal stiffening, gyroscopic terms) are left out.
- Stops: category 2 brakes along the direction of motion, not along a curved path, and without a jerk limit; one
  engage and one release delay serve all brakes of a machine; the verdicts `stopping-distance` and `stop-dc-link`
  appear only in `sim-cli stop`, not in `verdicts`, the search or the optimiser.
- The drive's start: a machine built at rest is held where its tool stands, but `Command::Enable` still holds at the
  setpoint (the pose the encoders read), since it has no machine state.
- Gearbox mesh friction (`effects.gearbox_mesh_friction`): on in the joint kit's and cable robots' configs; off on the
  T-gantry, whose energy budget misses its 0.1 % tolerance with it (0.163 %); not in the deltas' configs, and on the
  four-arm delta's arms it would not act (they do not commit their gearboxes, so the faded efficiency stays).
- Friction feedforward from the machine's model: off on the four-arm delta, whose turn follows worse with it (its legs'
  gearboxes wind up, which no rigid feedforward sees). It holds the plan's friction at the stop, so an axis with a soft
  loop that runs past the stop settles worse with it (the EXCT-30 on the 1FK2104: docs/validation.md).
- Steppers: sinusoidal phases.
- Pneumatics: flow forces on a proportional valve's spool, a drift of its zero, noise of the pressure sensors and the
  tubes' delay are left out; a cylinder that a rotary axis turns is refused.
- Gripper: without `effects.gripper_dynamics` (off in every shipped config but the gripper portal) the payload's mass
  switches as a step. With it, the planner still sees the part fixed to the flange; the part's own give, jaws that close
  unevenly and the energy that moves the gripper are left out.
- The palletiser ships without input shaping, although its turret rings at about 5.3 Hz after a long move.
- Winder: the drive does not adapt its speed controller to the roll's inertia (45-fold from core to full), so the
  shipped gains fit the stretch the cycle runs, 3 m at the roll's start; the other end of the roll is judged through
  the machine's own verdicts, not run. A category 1 stop (each drive on its own OFF3 ramp) overloads the web near
  either end of the roll, where the radii differ; only a category 2 stop keeps the web within its limits at every
  radius. Both rolls have the same core, full radius, motor and gearbox; the web's mass in the spans and the roll's own
  compliance are left out.
- Six-axis platform on cranks (`hexapod-rotary`): the time-optimal plan refuses a pure yaw from the level pose as
  singular, while roll and pitch plan (its shipped cycle yaws from the roll; the planner is unchanged). It ships with a
  settling tolerance of 1 mm. The rods' spin and the ball joints' friction are left out; one crank branch for all legs.
- The rotary knife was retuned for its margins across the bounds with friction off at a cost in following error (its
  cycle 8.86 -> 12.1 mrad); the flying saw and the toggle press were retuned for the same margins.
- The measured ball screw's remaining differences (above): the screw shaft's inertia and the gearbox loss on the
  inertial force are model code left to a later piece of work.
- Speed: the hexapods and the spatial cable robot are the slowest machines. Between 17 and 21 November 2026 changes to the
  model had made them, the palletiser and the linear delta up to five times slower, unnoticed; on 23 December that was
  taken back and the core made faster: processor time of `sim-cli run <machine> --cycle` (2 s simulated), old and new
  in turn on a busy Ryzen 7 9800X3D, seven pairs: hexapod 1.86 times faster, hexapod on cranks 1.48, spatial cable robot
  2.20. Three times faster than real time is not reached; the next lever would be fewer evaluations a second (62.5 us base
  step, 4 sub-steps, four stages: 256 000). The CI job `work` counts the work of a simulated second and fails when it
  grows by a tenth.
- Life estimates: no belt life (no maker publishes a method); the gearbox's gearing by Palmgren-Miner on Siemens'
  two torque figures, not Siemens' own damage method.
- Machine files: a self-locking worm's stick in the elastic model and once moving (it fades in over 0.5 W there); a
  scissor lift with its arms' turning in its mass, or driven by a cylinder between the arms; a linkage or scissor lift
  beside other mechanisms in one file.

## Front ends

- Labels such as `joint-1` are defined by several machine crates (`Joint 1`, `Leg 1`, `Crank 1`); a machine that defines
  none of its own shows the wording of the last registered machine that does (the selected machine's own wording wins).

- App: the file dialogs, dragging a panel's edge and a plot's right-click menu are not tested; the machines' 3D views
  were looked at in single pictures at their start pose, how the motion looks over time not watched.
- FMI: asynchronous steps, a darwin64 binary in the shipped FMUs; import tested in Simulink or Dymola (checked with fmpy
  in CI, run in OpenModelica 1.27.1 through OMSimulator); the Modelica Association's `fmusim` and the FMU Compliance
  Checker. A Model Exchange FMU, which Modelica tools import as a block, is not written (docs/fmi.md says why).

## Release

- The Python package `kinematics-sim` is on PyPI since 1.0.0 (16 November 2026); a version tag publishes it. 1.1.0
  is the first release with the MCP server (`kinematics-sim[mcp]`).
- Signing the installers: everything is prepared, the certificates are the owner's to get
  ([signing](docs/development/signing.md)). Each release's MSI, .deb and tarballs are installed, upgraded, run and
  removed on clean GitHub runners (`packages.yml`). Packages for Linux distributions other than Debian and Ubuntu.
- The GitHub workflows restructured since the 1.0.0 cut have run on GitHub (CI as partitions, fuzzing, docs site);
  the release and the Python publishing workflows ran for v1.0.0 and v1.1.0.
