# Open in the round for 1.2.1

What is not built is in [ROADMAP.md](../../ROADMAP.md); what is estimated, chosen or left out, with its size, is in
[estimates-and-open-items.md](estimates-and-open-items.md). This file lists what is left to run or decide (state of
25 December 2026). What the round did is in the last section of [PROGRESS.md](PROGRESS.md).

## Before 1.2.1 is released

- The slow tests as a whole (`cargo nextest run --profile full`, or the label `full-tests`): each package ran its own.
- "Packages" (`packages.yml`) on every platform; one GitHub gives no runner for is named as not tested.
- The section [Unreleased] of the changelog under its version.

## Open from this round and the one for 1.2.0

- Margins: with the friction off and the belt's damping at its lower bound, the T-gantry's default and conveyor configs
  keep 31.7 and 34.6 degrees at [0.1, 0.05], under the 35 the loops are tuned for; no sweep judges poses beside the
  start's across the bounds. The hexapod keeps 6.10 dB (57.6 degrees) at the lower bound of its screws' damping, where 6 dB
  are asked.
- No check judges what a gearbox carries in a stop: `gearbox-peak` judges the cycle, `sim-cli stop` no torque. The rack
  axis's gearbox gets 199 N m in an abrupt stop, 61 N m are allowed in the cycle. The makers' own emergency-stop torque is
  in the catalogue (`emergency_stop_output_torque_nm`), read by nothing.
- PLC server: a fault that rebuilds the machine may hold its loop once, as the slack at rest is worked out anew (not
  tried).
- The loop measurement can miss a resonance damped below about 0.05 %.
- Diagnosis: its thresholds were tuned on the twelve machines it was judged on.
- Time-optimal: the 2 % reserve a slow cycle is judged with is held by a test of the search
  (`the_budgets_are_found_in_a_few_plans`), not by a simulated cycle.
- Simple mode: a rough first result comes within a second, on the slowest machines after about four. "Make it work" was
  not timed to its end on the palletiser, the planar cable robot and the hexapod.
- The stacker crane has little room to real time (1.5 s of processor time for 2 s simulated on a busy Ryzen 7 9800X3D).
- Ray tracing while the machine moves is experimental; smoothing over several pictures is off at first, as it makes thin
  moving ropes paler.

## Data and verification (no code can close these)

- Section 1 of the open-items list: measured traces of the project's own machines, unpublished motor data, the texts of
  ISO 13849-1:2023, ISO 13855:2024 and FEM 9.851, how loud a machine is.
- Section 7: the catalogue rows whose vendor document could not be had on 22 December 2026: Kollmorgen AKM / AKM2G / AKD
  (bot check on kollmorgen.com), Rexroth MS2N (behind a sign-in), THK (site down). Harmonic Drive CSF / CSG: check against
  TI-26108 once harmonicdrive.net serves it again (and settle the hysteresis loss at ratio 50).
