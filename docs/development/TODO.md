# Open after the 1.2.0 round

What is not built is in [ROADMAP.md](../../ROADMAP.md); what is estimated, chosen or left out, with its size, is in
[estimates-and-open-items.md](estimates-and-open-items.md). This file lists what is left after the round that
finished the physics audit of 21 and 22 November 2026, and after the round for 1.2.0 (state of 22 December 2026).

## Open from the round for 1.2.0

Details are in [PROGRESS.md](PROGRESS.md), in the sections of 22 December 2026.

- Margins: the T-gantry's two configs fall under 35 degrees at the lower bound of the belt's damping at poses no sweep
  judges; the hexapod's reserve is 0.06 dB; the search can miss a resonance damped below about 0.05 %.
- Faults: 61 rows of the [catalogue](fault-catalogue.md) are not built, 25 in part. The rotary hexapod's energy budget is
  0.15 % off with play or slip, cause unknown; the toggle press's 0.6 % at its end stop. A platform come loose is a level
  box to the self-collision, and fallen parts touch nothing.
- Diagnosis: its thresholds were tuned on the twelve machines it was judged on.
- Time-optimal: no test guards the 2 % reserve; the app times the cycle on the window's thread in some places.
- Simple mode: the slowest machines take minutes to a first result; "Make it work" was not timed to its end on the
  palletiser, the planar cable robot and the hexapod.
- 3D view: the wafer handler has no mast, the rotary table's motor stands free beside it, the crane's hook and load are
  small, and fallen parts come to rest about 5 cm above the floor drawn.

## Physics still open (limits the models keep)

- Two-way link bending: the sag is exact, the frequency stays the first mode's, 1.2 % high with a tip mass and up to
  15.7 % with a tip inertia. A Ritz pair beside a joint is too stiff for RK4 at 15.6 us.
- An obstacle's push acts at the touching part on the T-gantry only (on its elastic model's coordinates); other
  machines whose touching part moves differently from their tool (a payload on a bending arm, the winder's roll) take
  it at the tool or their contact coordinates.
- One-way base compliance (without `effects.base_reaction`) leaves the push's work on the base in no budget row, by
  design; the T-gantry with its lean on a one-way base springs back off a slab (two-way it holds).
- A gearbox's drive/driven-back switch without mesh friction (the shipped hexapod) is still resolved by cutting the
  step (36629 of 40000 steps of its slab test); a cheaper treatment (semi-implicit or a stick decision) is open.
- The palletiser's turret ring with the rotor's Coulomb friction is described, not modelled.
- The crane: a pick out of the sling's reach makes a new load appear under the hook block instead of being refused.
- The warm start does not reach its fixed point in four passes at the worst corners of the EXCT-30's 1FK2 candidates
  since the catalogue motors' speed-loop gain is retuned (8ee76bb9; 1FK2204-5AF 0.04 -> 0.108): `thermal-warm-start`
  fails by 2.48 K of 0.1 K there although each pass repeats the last (0.0017 K). A faster fixed-point step
  (extrapolating the rises) would let those corners judge the machine instead of the warm start.
- The `y-z` belt plane of machine files has no shipped file and no test (its sign is unverified).

## Data and verification (no code can close these)

- Section 1 of the open-items list: measured traces of the project's own machines, unpublished motor data.
- Section 7: the catalogue rows whose vendor document could not be had on 22 December 2026: Kollmorgen AKM / AKM2G / AKD
  (bot check on kollmorgen.com), Rexroth MS2N (behind a sign-in), THK (site down). Harmonic Drive CSF / CSG: check against
  TI-26108 once harmonicdrive.net serves it again (and settle the hysteresis loss at ratio 50).
- Install the MSI and the .deb once each on a clean machine.
