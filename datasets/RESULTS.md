# Results per dataset

Generated from each dataset's report, `sim-cli fit --dataset datasets/<id> --report <dir>`, by the test `crates/sim-cli/tests/results.rs`; do not edit by hand. To write it anew after a model change:

```text
UPDATE_RESULTS=1 cargo test --release -p sim-cli --test results
```

Torque: the measured motor torque against the simulated one when the recording's position setpoints are replayed, as RMS difference and worst single sample, in N m and as a share of the recording's peak measured torque (on several motors, the motor with the largest RMS share). The fit recording is the dataset's first trace, the one the free values are fitted on; the checks are the others, from which nothing was set. First mode: the resonance of the two-mass model fitted to each measured frequency response against the model's first mode. Load against motor, where a scale at the load was recorded: how far the load stands ahead of its motor (play, twist and transmission error), RMS difference as a share of its measured span, the largest over the recordings. What each figure means: [docs/validation.md](../docs/validation.md#against-measured-data); how to add a dataset: [docs/measurement-procedure.md](../docs/measurement-procedure.md).

| Dataset | Machine | Data | Licence | Fit recording: RMS / worst | Checks: RMS / worst | First mode, measured → model | Load against motor |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [example-synthetic-belt-axis](example-synthetic-belt-axis/) | `single-axis` | synthetic | CC0-1.0 | trace: 0.00301 N m (0.7 %) / 0.0112 N m (2.7 %) | - | - | - |
| [isw-ball-screw-axis](isw-ball-screw-axis/) | `screw-axis` | measured | CC-BY-4.0 | s-profile-v300: 0.368 N m (4.6 %) / 2.20 N m (27 %) | sine-a100-v100: 0.709 N m (2.1 %) / 24.5 N m (72 %)<br>constant-speed-v100: 0.896 N m (6.1 %) / 3.65 N m (25 %)<br>constant-speed-v300: 0.881 N m (4.8 %) / 3.79 N m (21 %)<br>constant-speed-v750: 0.925 N m (5.0 %) / 3.52 N m (19 %)<br>s-profile-v750-a5000: 1.08 N m (5.0 %) / 3.10 N m (15 %) | 134 ± 13 → 137 Hz<br>123 ± 10 → 137 Hz<br>126 ± 12 → 137 Hz | - |
| [isw-rack-pinion-axis](isw-rack-pinion-axis/) | `rack-axis` | measured | CC-BY-4.0 | reversal-a10: 0.554 N m (8.4 %) / 3.07 N m (46 %) | reversal-a05: 0.796 N m (14 %) / 3.07 N m (54 %)<br>reversal-a20: 0.581 N m (6.2 %) / 3.76 N m (40 %) | - | 14 % |

## Gearboxes on a bench of their own

The simulator's laws for a gearbox, their values fitted on the fit recording, against the others: the friction torque without a load, the lubricant's temperature from the speed and the ambient alone, the transmission error without its mean. RMS differences, as a share of the measured mean torque, in K, and as a share of the measured curve's RMS; for the checks the best and the worst recording.

| Dataset | What | Fit recording | Checks, best to worst |
| --- | --- | --- | --- |
| [isw-cycloidal-transmission-error](isw-cycloidal-transmission-error/) | transmission error | 36 % | 43 % to 74 % |
| [isw-cycloidal-warm-up](isw-cycloidal-warm-up/) | friction torque | 4.0 % | 0.8 % to 35 % |
| [isw-cycloidal-warm-up](isw-cycloidal-warm-up/) | lubricant's temperature | 0.9 K | 0.4 K to 1.6 K |

## Machines without measured data

35 of the 37 machines have never been compared with a measurement: their equations are checked (docs/validation.md), their figures are the makers' and estimates. A recording of one is the most useful contribution there is: [docs/measurement-procedure.md](../docs/measurement-procedure.md).

`t-gantry`, `single-axis`, `delta-d3`, `delta-d2`, `parallel-scara`, `delta-linear`, `delta-d4`, `delta-h4`, `linear-motor-axis`, `rotary-table`, `urdf-arm`, `scara`, `slider-crank`, `rotary-knife`, `flying-saw`, `palletiser`, `hexapod`, `cable-planar`, `cable-spatial`, `disc-cam`, `tripod`, `wafer-handler`, `toggle-press`, `arm-on-track`, `winder`, `hexapod-rotary`, `geneva-drive`, `cam-indexer`, `mover-track`, `overhead-crane`, `toggle-press-screw`, `dual-scara`, `stacker-crane`, `belt-conveyor`, `planar-motor`.
