# Open after the 1.1.0 round

What is not built is in [ROADMAP.md](../../ROADMAP.md); what is estimated, chosen or left out, with its size, is in
[estimates-and-open-items.md](estimates-and-open-items.md). This file lists what is left after the round that
finished the physics audit of 21 and 22 November 2026 (state of 26 November 2026).

## Decisions

- `effects.rotor_gyroscopic` (hexapod) ships off: on, it moves the default cycle's peak torques by up to 0.08 %
  (open-items section 4). Switch it on and re-record the hexapod's figures, or keep it off.
- No verdict judges following error. It rose with the belt loops (C portal 177 to 253 um, screw portal 100 to
  152 um). A limit per machine would need a figure from the user's process.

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
- Section 7: the catalogue rows never checked against a vendor PDF (Apex, Beckhoff, B&R, Gates, HIWIN, Kollmorgen,
  Lenze, Megadyne, Mitsubishi, Neugart, SEW, Wittenstein, Yaskawa; Festo EGC / ELGA; Harmonic Drive CSF / CSG; Rexroth
  MS2N / ctrlX): fetch the PDFs and check row by row.
- Install the MSI and the .deb once each on a clean machine.
