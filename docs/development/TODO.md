# Open after the 1.2.0 round

What is not built is in [ROADMAP.md](../../ROADMAP.md); what is estimated, chosen or left out, with its size, is in
[estimates-and-open-items.md](estimates-and-open-items.md). This file lists what is left after the round that
finished the physics audit of 21 and 22 November 2026, the round for 1.2.0 and the survey of 59 points (state of
24 December 2026).

## Open from the round for 1.2.0

Details are in [PROGRESS.md](PROGRESS.md), in the sections of 22 December 2026.

- Margins: the T-gantry's two configs fall under 35 degrees at the lower bound of the belt's damping at poses no sweep
  judges; the hexapod's reserve is 0.06 dB; the search can miss a resonance damped below about 0.05 %.
- Faults: every row of the [catalogue](fault-catalogue.md) says how it is simulated, or why it is not.
- Diagnosis: its thresholds were tuned on the twelve machines it was judged on.
- Time-optimal: no test guards the 2 % reserve.
- Simple mode: the slowest machines take minutes to a first result; "Make it work" was not timed to its end on the
  palletiser, the planar cable robot and the hexapod.

## Data and verification (no code can close these)

- Section 1 of the open-items list: measured traces of the project's own machines, unpublished motor data.
- Section 7: the catalogue rows whose vendor document could not be had on 22 December 2026: Kollmorgen AKM / AKM2G / AKD
  (bot check on kollmorgen.com), Rexroth MS2N (behind a sign-in), THK (site down). Harmonic Drive CSF / CSG: check against
  TI-26108 once harmonicdrive.net serves it again (and settle the hysteresis loss at ratio 50).
