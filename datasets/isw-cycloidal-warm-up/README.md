# Robot gearbox warming up without a load (ISW Stuttgart, measured)

**Measured on a real gearbox**, by others, and taken from a public source:

> C. Bauer, M. Neher, V. Kamm, L. Steinle, A. Lechler, A. Verl: *Replication Data for: Lubricant Temperature Observer
> for Gearboxes in Industrial Robots*. DaRUS, 2025. <https://doi.org/10.18419/darus-5015>. Institute for Control
> Engineering of Machine Tools and Manufacturing Units (ISW), University of Stuttgart. Licence:
> [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Paper: <https://doi.org/10.1109/IECON58223.2025.11221072>.

ISW has not reviewed this conversion.

## Bench

A cycloidal gearbox Nabtesco RH380-N, ratio 185, rated for 3724 N m, with the grease RV GREASE LB00, driven by a Bosch
Rexroth MSK070D (17.5 N m); the load motor is commanded to 0 N m. PT100 sensors in the gearbox's filling hole, on its
housing and beside it (from the authors' follow-up paper, arXiv 2610.23881, section II-A).

## Files and columns

The number in a name is the output's speed in tenths of r/min: `heat-up-120.csv` turned at 12 r/min. `two-speeds-*` turn
at two speeds in turn, `cool-down.csv` stands. In `heat-up-*` and `two-speeds-*` the gearbox swings to and fro in strokes of some 11 s,
in `steady-*` it turns one way. A row per 10 s: `time` in s, the three temperatures in degC, and at the gearbox's input the
`mean speed` (rad/s, its amount), the mean `power` (W), and `steady speed` and `steady torque` (N m), those of the
samples at a constant speed, 0 where it stands.

```text
python -I tools/darus_gearbox_to_csv.py --warm-up SOURCE.tab OUT.csv
```

`dataset.toml` names the source file of each.

## The speed is taken as the output's

The source calls its speed (0.31 to 1.57 rad/s) the motor's. We take it as the **output's** and multiply it by 185. This is
our reading, not the source's, and every figure at a speed hangs on it. The heat says so: at 1.26 rad/s the measured
3.7 N m would be 4.7 W, and the heat stores that fit the temperatures then hold 169 and 96 J/K together (the paper's own
figures), what 0.6 kg of steel hold. Times 185 they are 31 and 18 kJ/K, about 100 kg of steel, the size of a
gearbox for 3724 N m with its mounting.

## What came out

[RESULTS.md](../RESULTS.md), and `sim-cli fit --dataset datasets/isw-cycloidal-warm-up --report DIR` for each recording.
