# Transmission error of a robot gearbox (ISW Stuttgart, measured)

**Measured on a real gearbox**, by others, and taken from a public source:

> C. Bauer, V. Kamm, M. Dzubba, L. Steinle, A. Lechler, A. Verl: *Replication Data for: Modeling Load-, Velocity-, and
> Temperature-Dependent Transmission Errors of Cycloidal Drives for Industrial Robots Using Fourier Series*. DaRUS, 2025.
> <https://doi.org/10.18419/darus-4454>. Institute for Control Engineering of Machine Tools and Manufacturing Units (ISW),
> University of Stuttgart. Licence: [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Paper:
> <https://doi.org/10.1109/ICIT63637.2025.10965256>.

ISW has not reviewed this conversion. The gearbox is the one of
[isw-cycloidal-warm-up](../isw-cycloidal-warm-up/): Nabtesco RH380-N, ratio 185.

## Files and columns

Six of the source's 243 recordings, one turn of the output each: `output angle` and `transmission error` in rad, the mean
in each bin of 0.1 degree. `dataset.toml` gives load, speed and temperature of each; they are the source's file name
(`identification/tau_load=.._theta_dot=.._T=...tab`).

```text
python -I tools/darus_gearbox_to_csv.py --error SOURCE.tab OUT.csv
```

## What the orders are

- **1**: once a turn, 34e-6 rad, the same in every recording: an eccentricity, of the gearbox or of the bench's coupling.
- **46 and 45**, with 92, 90, 138 and 184: a ratio of 185 = 1 + 4 * 46 is that of a ring of 46 pins, whose disc has 45
  teeth (our reading of the ratio; the source does not give the numbers). Without a load they keep size and phase both
  ways, cold and warm, slow and fast.
- **150 under load**: the load motor's torque ripple, which the authors filter out.
- **5, 9, 14, 18**: not the gearbox. The order moves with the speed: 18 at 0.0436 rad/s, 9 at 0.0873, 6 at 0.1309, 4.5 at
  0.1745 is one disturbance of 0.125 Hz, with its multiples. It is why the fast recording fits worst.

## What came out

[RESULTS.md](../RESULTS.md), and `sim-cli fit --dataset datasets/isw-cycloidal-transmission-error --report DIR` for each
recording. The simulator's error does not change with the load; the measured one does (orders 45, 46 and 90).
