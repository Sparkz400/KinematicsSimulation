# Kinematics Simulation

[![CI](https://github.com/Sparkz400/KinematicsSimulation/actions/workflows/ci.yml/badge.svg)](https://github.com/Sparkz400/KinematicsSimulation/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/Sparkz400/KinematicsSimulation)](https://github.com/Sparkz400/KinematicsSimulation/releases)
[![PyPI](https://img.shields.io/pypi/v/kinematics-sim)](https://pypi.org/project/kinematics-sim/)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)

**A physics workbench for motion machines.** Describe a machine (gantry, delta picker, arm, press, hexapod, cable robot and more), run its cycle, and see what the motors, drives, belts, gearboxes and guides really go through, then check it against the vendors' ratings.

![The T-gantry running its pick-and-place cycle in the app](docs/images/t-gantry-cycle.gif)

**[Try it in your browser](https://sparkz400.github.io/KinematicsSimulation/)** (nothing to install) · [Download](https://github.com/Sparkz400/KinematicsSimulation/releases) · [Documentation](https://sparkz400.github.io/KinematicsSimulation/docs/) · [Deutsch](docs/de/README.md)

## Why

Sizing spreadsheets treat a machine as rigid masses and constant efficiencies. This simulator models the drive train physically: belts as springs, LuGre guide friction, gearbox backlash and losses, the motor winding with its temperature, a cascaded servo drive with its DC link. Torque, following error, heating and settling come out of that model instead of rules of thumb.

## Features

- **Sizing verdicts.** Peak, RMS and thermal load of every motor, drive, gearbox, belt, guide and bearing over a cycle, judged pass or fail against catalogue ratings, with bearing and guide lives.
- **Error bands.** Every estimated value has bounds; see how far each result moves when they are off, one at a time, sampled, or at the worst corner.
- **Catalogue search.** Find the lightest motor, drive and gearbox (and axis) that passes, from built-in data of Siemens, Beckhoff, B&R, SEW, Lenze, Kollmorgen, Yaskawa, Festo, Bahr, Neugart, Wittenstein and others.
- **Motion planning.** Paths of lines, arcs and splines, a time-optimal plan within every limit, corner blending, input shaping, electronic cams.
- **Dynamics.** Resonances and mode shapes over the workspace, loop margins, stopping distances for stop categories 0, 1 and 2.
- **Optimiser.** A shorter cycle or a lower energy use that still passes every check.
- **Real data.** Replay a drive trace and fit mass, inertia, friction and belt stiffness to it.
- **Your controller.** Drive the simulated machine in torque or velocity mode from Python, an FMU or a PLC over OPC UA.

## New to machines?

The desktop app starts in a **simple mode** for people who know little about drives and kinematics: pick what you want to move, set weight, distance and time with sliders, press Start, and a traffic light says in plain words whether the machine can do it. "Make it work" looks for a setting that does, and you can break a belt or a motor to see what happens. One click opens the same machine in the expert view. The [first chapter of the user guide](docs/user-guide.md#first-steps-the-simple-mode) walks through it ([Deutsch](docs/de/benutzerhandbuch.md#erste-schritte-der-einfache-modus)).

## Machines

| Family | Machines |
| --- | --- |
| Axes and gantries | T-gantry, belt axis, ball screw, rack and pinion, linear motor, rotary table, H-bot, CoreXY, XYZ and dual-drive portals, five-axis machines |
| Delta and parallel robots | 3-arm delta, 4-axis delta, Quattro-type, planar delta, linear delta, parallel SCARA, hexapod (cylinders and cranks), tripod |
| Arms | Six-axis arm from URDF (also on a linear track), SCARA, two SCARA arms on one base, palletiser, R-theta-Z wafer handler |
| Crank and cam | Servo press, toggle press (crank or ball screw), rotary knife, flying saw, disc cam, indexing table (Geneva drive, cam index drive) |
| Other | Overhead crane with a swinging load, planar and spatial cable robots, winder with dancer, linear-motor mover track (independent movers on a closed loop), planar motor with a floating mover, storage and retrieval machine (stacker crane), driven belt conveyor, scissor lift |

Drives: permanent-magnet servo motors, steppers, induction motors (V/f or field-oriented), pneumatic cylinders and hydraulic cylinders. New machines can be described in a [machine file](docs/machine-files.md) without writing code.

## Getting started

New here? [First sizing in 10 minutes](docs/quick-start.md) ([Deutsch: Erste Auslegung in 10 Minuten](docs/de/schnellstart.md)).

**Desktop app and command line:** download the build for Windows, Linux or macOS from [Releases](https://github.com/Sparkz400/KinematicsSimulation/releases). [Installing a release](docs/install.md) shows what each needs, how to verify a download, and how to open it on macOS: the builds are attested, but not code-signed yet.

**Python:**

```bash
pip install kinematics-sim
```

```python
import kinematics_sim as ks
import pandas as pd

cfg = ks.Config("t-gantry")         # a built-in machine with its default config
cfg["mass.payload_kg"] = 3.5        # change any value
print(pd.DataFrame(ks.verdicts(cfg)))   # every check of the cycle: value, limit, ok
```

**From source** (Rust stable, edition 2024):

```bash
cargo run --release -p sim-app                        # desktop app
cargo run --release -p sim-cli -- verdicts t-gantry   # command line
```

```text
check,motor,value,limit,result,unit,source,note
motor-peak,a,0.2090,1.000,ok,1,derived,
motor-thermal,a,3.712,100.0,ok,K,catalogue,
...
gearbox-life,a,390827677228,20000,ok,h,catalogue,life-above-1e6-h
...
settling,,0.00008174,0.0001000,ok,m,fixed,
...
belt-tension,,282.1,1805,ok,N,catalogue,
...
```

Next: the [overview and five-minute tour](docs/overview.md), the [user guide](docs/user-guide.md) and the [examples](examples/README.md).

## How accurate is it?

Every component and analysis figure is tested against a hand calculation. The arms' dynamics are tested against MuJoCo to 1e-9 (the largest difference seen is 2e-14), and so are the hexapod, the tripod, the parallel SCARA and the cable robots, to 1e-6; the inverse dynamics of all five deltas (3-arm, planar, linear, 4-axis, Quattro-type) are tested against independent Lagrangian derivations; the drive loop matches an independent Python implementation. Two real machines of ISW Stuttgart have been replayed, a ball screw axis and a rack and pinion axis, and the laws for a gearbox's friction, heat and transmission error compared with one measured robot gearbox. On the ball screw, with its friction fitted on one recording, the simulated motor torque differs from the measured one by 4.6 % of the peak torque in RMS on that recording, and by 2.1 to 6.1 % on the five recordings kept as checks; single samples differ by up to 72 % (at the jolt that ends the sine recording; without it that recording's RMS difference is 13.1 % of its own peak, a figure no test asserts). A test pins these figures in N m; see [datasets/RESULTS.md](datasets/RESULTS.md).

The equations are checked; the parameters of a given machine (friction, damping, stiffness) are often estimates, and the configs mark which. Comparisons and trends are reliable; absolute numbers are as good as those values. Every check with its outcome and values: the [validation dashboard](https://sparkz400.github.io/KinematicsSimulation/validation/). Details and open points: [validation](docs/validation.md). Results per measured machine: [datasets/RESULTS.md](datasets/RESULTS.md). Measured data from your machine is the most valuable contribution: see [contributing a measured machine](docs/measurement-procedure.md#contributing-a-measured-machine-step-by-step).

## Interfaces

| Front end | For |
| --- | --- |
| Desktop app | 3D view, scopes, cycle analysis, search and tuning |
| `sim-cli` | Scripting and CI; CSV output; [from a coding agent](docs/mcp.md#using-sim-cli-from-a-coding-agent) |
| [MCP server](docs/mcp.md) | LLM clients (Claude, Cursor, any MCP client): sizing, search, margins in conversation |
| [Python](docs/python.md) | NumPy/pandas results, parameter sweeps, your own controller |
| [FMI 2.0 / 3.0](docs/fmi.md) | Co-simulation in Simulink, OpenModelica, Dymola |
| [OPC UA](docs/plc.md) | Virtual commissioning with a PLC (PLCopen-style axes) |
| [Browser](docs/web.md) | Zero-install demo and sizing check |

## Documentation

[Quick start](docs/quick-start.md) · [User guide](docs/user-guide.md) · [Overview and tour](docs/overview.md) · [Machine files](docs/machine-files.md) · [Config reference](docs/config-reference.md) · [Model reference](docs/model-reference.md) · [Mechanisms](docs/mechanisms.md) · [Catalogue](docs/catalogue.md) · [Validation](docs/validation.md) · [Validation dashboard](docs/dashboard.md) · [API docs](https://sparkz400.github.io/KinematicsSimulation/api/) · [Roadmap](ROADMAP.md) · [Changelog](CHANGELOG.md)

## Contributing

Bug reports, measured datasets and new machines are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) for the build, the test setup and the house rules, and [SECURITY.md](SECURITY.md) for reporting vulnerabilities. If you use the simulator in research, please cite it ([CITATION.cff](CITATION.cff)).

## License

Licensed under either of [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option. Contributions are accepted under the same terms.

The OPC UA server (`sim-opcua`) uses `async-opcua`, which is MPL-2.0 (file-level copyleft): its binaries may be distributed under MIT or Apache-2.0 as long as the MPL-covered source stays available. The app, the command line and the FMU contain no MPL code. Third-party licences: [THIRD-PARTY-LICENSES.md](THIRD-PARTY-LICENSES.md).
