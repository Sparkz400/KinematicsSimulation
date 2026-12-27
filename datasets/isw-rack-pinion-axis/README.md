# Rack and pinion axis with backlash (ISW Stuttgart, measured)

Measured on the rack-and-pinion test bench of the Institute for Control Engineering of Machine Tools and Manufacturing
Units (ISW), University of Stuttgart, and published on DaRUS under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/):

- J. Lehner et al., "Replication Data for: Feedback-based adaptive trajectory planning for backlash compensation in
  rack-and-pinion drives", DaRUS, 2026, <https://doi.org/10.18419/darus-6452>: the three recordings here
  (`acc_0_5_comp_off`, `acc_1_0_comp_off`, `acc_2_0_comp_off`) and the slow run between the flanks
  (`backlash_boundaries`).
- J. Lehner et al., data for "Compensating for Backlash in Rack-and-Pinion Drives Using Gain-Scheduled Cascade Control",
  DaRUS, <https://doi.org/10.18419/darus-6333>: the table's mass and friction curve (`figure3.m`), K_v without
  compensation (`figure5_data`), the slow run without the 10 um the authors take off each flank (`figure2_data`).
- L. Steinle et al., "Experimental investigation into the implications of transmission errors for rack-and-pinion
  drives", Production Engineering, 2021, <https://doi.org/10.1007/s11740-021-01090-y>, tables 1 and 2: the same bench's
  ratio 16, pinion of 20 teeth on a pitch diameter of 84.882 mm, speed loop.

**Changes made.** `tools/darus_rack_pinion_to_csv.py` takes every fourth sample (4 kHz to 1 ms) and works the motor's
speed out of its position (central difference over 1 ms). Nothing is filtered.

## What was calculated from what

- **Pinion and ratio, seen in the data.** The slow run's error repeats every 13.333 mm, pi * 4 mm / cos 19.5283 deg, the
  tooth pitch, and every 266.7 mm, 20 teeth. It has a line at 59.94 per metre too: one motor turn at ratio 16 is 60.0.
- **Friction.** The authors' curve F(v) = 149.1 + 627.7 exp(-(v / 0.1199)^-0.8715) - 228.7 v, fitted by a line from 5 to
  300 mm/s: 174.4 N + 1201.6 N s/m v, 30 N RMS off it.
- **Stiffness and play.** Between the flanks the table moves 41.3 um at 10 mm/s and 52.2 um at 0.3 m/s (between 0.85 and
  1.65 m). The friction rises from 147 to 481 N, which twists the drive more on each flank: K = 2 * 334 N / 10.9 um =
  6.1e7 N/m, and without a load the play is 41.3 um - 2 * 147 N / K = 36.5 um. With the gearbox's 618794 N m/rad over
  (42.441 mm)^2 = 3.44e8 N/m, 7.45e7 N/m are left for the rack, its pinion and mountings.
- **Transmission error.** Fourier orders of the slow run's middle between the flanks, least squares, 2.3 um RMS left.
  The slow run itself, shifted by a constant, predicts the table against the motor in the runs at 0.3 m/s to 1.3 um RMS
  (of 13 to 17 um): the error follows the place, not the speed.

- **Inertia behind the speed loop, a check nothing was set from.** The paper sets its loop by the symmetrical optimum,
  Tn = 4 T and Kp = J / (2 T): T = 2.26 ms / 4 = 0.565 ms and J = 2 * 6.65 * 0.565e-3 = 7.51e-3 kg m2. The rotor and
  the gearbox's estimate add up to 6.36e-3 + 1.03e-3 = 7.39e-3, 2 % less.

## What came out

[RESULTS.md](../RESULTS.md) has the figures of the torque. Of the table against the motor, `loads.csv` of the report,
the RMS difference as a share of the measured span, for the runs at 1, 0.5 and 2 m/s2:

| Replay | 1 m/s2 | 0.5 m/s2 | 2 m/s2 |
| --- | --- | --- | --- |
| as configured | 14.3 % | 6.0 % | 13.8 % |
| `effects.transmission_error=false` | 22.0 % | 18.1 % | 21.0 % |
| `rack.backlash_m=0` | 15.8 % | 11.4 % | 15.6 % |

The simulated torque at 0.3 m/s is 2.95 N m; measured are 3.15 to 3.69. With `effects.torque_feedforward=true`, which
the bench does not have, the torque's difference nearly doubles: the setpoint is rounded to 1e-7 m, and an acceleration
differentiated from it is noise.

## What is not known

- The gearbox RP040S is not in a public catalogue with its figures. Its stiffness, inertia, efficiency and no-load torque
  are those of the maker's TP+050 of the same ratio, the size he sets beside the RP+ 040: estimates.
- The torque is the drive's setpoint, not a measurement. Its share in the acceleration, 3.11 to 3.25 N m per m/s2, is 3 %
  less than the table and the rotor alone need (342 kg * 2.653 mm + 6.36e-3 kg m2 / 2.653 mm = 3.31), so the gearbox's
  inertia cannot be told from it.
- The day of the recordings and the sensors' calibration.
