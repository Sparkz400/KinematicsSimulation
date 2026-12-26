# Open in the round for 1.2.1

What is not built is in [ROADMAP.md](../../ROADMAP.md); what is estimated, chosen or left out, with its size, is in
[estimates-and-open-items.md](estimates-and-open-items.md). This file lists what is left to run or decide (state of
26 December 2026). What the round did is in the last section of [PROGRESS.md](PROGRESS.md).

## Open from this round and the one for 1.2.0

- Recheck the T-gantry gains across the remaining bounds before changing the defaults. With friction off and the
  lowest belt damping, the default and conveyor configurations give 31.71° and 34.62° at [0.1, 0.05]. The new
  `margins --all-poses` detects both. A gain of 0.031 N m s/rad cleared 35° for that damping sweep. See the
  [test log](pruefplan-2026-12-26.md). The hexapod keeps 6.10 dB (57.6°) at the lower bound of screw damping.
- Obtain matching gearbox emergency-stop ratings for unresolved models such as the default rack axis. Check
  the joint worst case for peak output torque. Current searches maximise stop time and travel separately.
- PLC server: a fault that rebuilds the machine may hold its loop once, as the slack at rest is worked out anew (not
  tried).
- The loop measurement can miss a resonance damped below about 0.05 %.
- Diagnosis: its thresholds were tuned on the twelve machines it was judged on.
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
