# Roadmap

What is not built yet, or built and left open, collected from the "Left open" lists of [PROGRESS.md](docs/development/PROGRESS.md), the
commit messages up to 25 December 2026, and the "not covered", "shortcut" and "assumptions" passages of the
[model reference](docs/model-reference.md), [mechanisms](docs/mechanisms.md) and [validation](docs/validation.md).
No dates. What to verify before the release is in [TODO.md](docs/development/TODO.md).

## Needs a real machine or data

- Measured machines. One exists: the ball screw bench of ISW, University of Stuttgart
  (`datasets/isw-ball-screw-axis`, CC BY 4.0). After the fit on its S-profile, with the screw's efficiency from its
  lead angle, the replayed motor torque is 4.6 % of the peak off in RMS (27 % at the worst sample); on the two
  recordings kept as checks 13.1 % and 6.1 % (34 % and 25 %). The fitted moved mass is 54 kg below the config's 550 kg
  (92 kg before the efficiency): what is left fits a screw shaft lighter than the model's solid cylinder at its nominal
  diameter over 1.8 m; the source gives neither its threaded part nor its journals; the held force at rest has the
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
- The planar, linear and four-axis deltas: their makers publish no geometry or masses; those are estimates. So are the
  coils of the planar motor, the masses and mast of the stacker crane and the friction values of the belt conveyor.
- Catalogue data: Festo prints no C and b (ISO 6358) for the VUVG valve of the pneumatic axis; its values stay estimates
  (valves with printed values can be named: `parts.valve`, VUVS and MPYE).
- The winding resistance of the 1FK2 and 1FT2 is worked out of Siemens' braking table (within -9 and +17 % on motors
  whose resistance is printed); the per-motor data sheet would settle it.
- Standards read only through public articles and reprints: ISO 13849-1:2023, the 2024 edition of ISO 13855, FEM 9.851
  (its reference points are written from memory).
- How loud the machine's sound is: its frequencies come from the model, its levels are estimates.

## Physics and planning

- Time-optimal plan: the limits over the whole cycle, with the lives and the parts' warmth since 24 December 2026, are
  kept by a prediction from the rigid model, not by a simulation (reserves of 5 to 12 %, found on simulated cycles). Not
  in the plan: settling, the wafer handler's wafer slip (an acceleration's length, no linear row), the crane's hoist
  brake, the parallel SCARA's stroke screw, what vibration alone puts on a lightly loaded wrist gear. A cycle on a cam or
  a conveyor is not judged as a whole. A short piece whose speed curve rises into its end faster than the jerk allows is
  planned a little slower than the jerk alone allows (0.074 s against 0.068 s).
- Coupled link bending (`effects.link_bending_reaction`): Lagrange's terms of second order in the small bending
  (centrifugal stiffening, gyroscopic terms) are left out.
- Stops: category 2 brakes along the direction of motion, not along a curved path, and without a jerk limit; one
  engage and one release delay serve all brakes of a machine; `stopping-distance` and `stop-dc-link` are judged by
  `sim-cli stop` alone: `verdicts` names them as not judged, the search and the optimiser do not keep them.
- The drive's start: a machine built at rest is held where its tool stands, but `Command::Enable` still holds at the
  setpoint (the pose the encoders read), since it has no machine state.
- Gearbox mesh friction (`effects.gearbox_mesh_friction`): on in the joint kit's, cable robots' and mover track's
  configs. Off by choice on the T-gantry (the energy budget closes with it on too); not in the deltas' configs, and on
  the four-arm delta's arms it would not act (they do not commit their gearboxes, so the faded efficiency stays).
- The gears' lost motion stays off in the crank and cam family: the press ram's acceleration needs the crank's jerk, which
  jumps where the flanks part. Every effect that ships off (the compliant base, the parts' warmth, the belts' tooth
  stiffness and span vibration and others) is named with each result, with its size where it can be worked out.
- Friction feedforward from the machine's model: off on the four-arm delta, whose turn follows worse with it (its legs'
  gearboxes wind up, which no rigid feedforward sees). It holds the plan's friction at the stop, so an axis with a soft
  loop that runs past the stop settles worse with it (the EXCT-30 on the 1FK2104: docs/validation.md).
- Steppers: sinusoidal phases, no full-step or half-step current shapes.
- Pneumatics and hydraulics: flow forces on a proportional valve's spool, a drift of its zero, noise of the pressure
  sensors and the tubes' delay are left out; a cylinder that a rotary axis turns is refused.
- Gripper: without `effects.gripper_dynamics` (off in every shipped config but the gripper portal) the payload's mass
  switches as a step. With it, the planner still sees the part fixed to the flange; the part's own give, jaws that close
  unevenly and the energy that moves the gripper are left out.
- The palletiser ships without input shaping, although its turret rings after a long move (7.2 Hz over the
  first 3 s as shipped, slower with the friction off).
- Winder: the drive does not adapt its speed controller to the roll's inertia (45-fold from core to full), so the
  shipped gains fit the stretch the cycle runs, 3 m at the roll's start; the other end of the roll is judged through
  the machine's own verdicts, not run. A category 1 stop (each drive on its own OFF3 ramp) overloads the web near
  either end of the roll, where the radii differ; only a category 2 stop keeps the web within its limits at every
  radius. Both rolls have the same core, full radius, motor and gearbox; the web's mass in the spans and the roll's own
  compliance are left out.
- Six-axis platform on cranks (`hexapod-rotary`): ships with a settling tolerance of 1 mm. The rods' spin and the ball
  joints' friction are left out; one crank branch for all legs.
- Planar motor: no ripple over the tiles' seams, no single coils' currents, one mover. Belt conveyor: no waves along the
  belt, no tracking of it. Stacker crane: no bending across the aisle, no second shape of the mast. Two SCARA arms: no
  bending links.
- Speed: since 24 December 2026 a base step is taken whole where its error allows it (`sim.step_tolerance`), which makes the
  machines two to four times faster. Processor time of `sim-cli run <machine> --cycle` for 2 s simulated, on a busy Ryzen 7
  9800X3D: hexapod 0.47 s, hexapod on cranks 0.50 s, six-axis arm 0.70 s, spatial cable robot 0.73 s, palletiser 0.88 s, arm
  on a track 0.92 s, two SCARA arms 1.2 s, stacker crane 1.5 s, the slowest. The CI job
  `work` counts the work of a simulated second and fails when it grows by a tenth.
- `contact` judges the tool and the machine's parts at their ends, middles and corners, the parts by the force alone, and no
  clamping; its figures do not replace the measurement
  ISO/TS 15066 asks for. `cell` runs from the command line, Python and MCP; the app shows one machine at a time.
- Paths: with a process force, the time-optimal plan of a program that mixes feeds and rapids does not count the force when
  it shares out the motors' reserve; the run afterwards does and judges it. KRL and RAPID corners take the config's
  tolerance, not the program's own.
- The order of named parts can change the retuned velocity gain a little.
- `verdicts` of the stacker crane takes 26 s: its steps cannot be longer than 62.5 µs.
- Life estimates: no belt life (no maker publishes a method); the gearbox's gearing by Palmgren-Miner on Siemens'
  two torque figures, not Siemens' own damage method.
- Machine files: a scissor lift driven by a cylinder between its arms; a linkage or scissor lift beside other mechanisms
  in one file. A self-locking worm's rigid model lowers a heavy wheel smoothly where the elastic one jams.

## Front ends

- App: the file dialogs, dragging a panel's edge and a plot's right-click menu are not tested; the machines' 3D views
  were looked at in single pictures, how the motion looks over time not watched.
- App: smoothing over several pictures (TAA) is off at first, because it makes thin moving ropes paler. Ray tracing while
  the machine moves is experimental and needs a card that can.
- Exports (MuJoCo, URDF and ROS 2, 3MF, KRL, RAPID, G-code): checked by this repository's own tests and
  opened in MuJoCo, yourdfpy and lib3mf, not in ROS 2, a slicer or a robot controller. SpaceMouse and touch are written and not tried on the devices.
- Costs and CO2 come from the user's own price list; `offer` does not list CO2.
- FMI: asynchronous steps; the darwin64 binary in the shipped FMUs is built but run nowhere; import tested in Simulink or
  Dymola (checked with fmpy in CI, run in OpenModelica 1.27.1 through OMSimulator); the Modelica Association's `fmusim` and the FMU Compliance
  Checker. A Model Exchange FMU, which Modelica tools import as a block, is not written (docs/fmi.md says why).

## Release

- 1.2.1 was released on 26 December 2026 (tag `v1.2.1`); what was merged since goes into the next version. A version tag
  publishes the installers and the Python package `kinematics-sim`.
- Linux on ARM64 (.deb, tarball, Python wheel) and a wheel for macOS on Intel are in the workflows since then and were
  built on 26 December 2026.
- Signing the installers: everything is prepared, the certificates are the owner's to get
  ([signing](docs/development/signing.md)). Each release's MSI, .deb and tarballs are installed, upgraded, run and
  removed on clean GitHub runners (`packages.yml`); a platform GitHub gives no runner for is named as not tested and tried
  again every hour. Packages for Linux distributions other than Debian and Ubuntu.
