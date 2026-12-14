# Cross-check against vendor sizing tools

Five shipped cases with every input a vendor sizing tool asks for, our results from real `sim-cli` runs, and, where a
vendor tool could be run without an account, the vendor's figures beside ours. Written 13 December 2026 on the branch of
audit round 3 (commit `fde9abb0`); `sim-cli` built `--release` from it. Cases C, D and E and the Festo comparison were
run again the same day on the branch `fix/catalogue-axis`, after a single axis by name began to bring its own moved mass
and friction (see below); A and B name no axis and did not change. The gearbox ratings of the single axis may change
when the configs' ratings move (audit round 3, H1); the torques, speeds and cycle times below do not depend on them.

Only one vendor tool gave figures: Festo's **Electric Motion Sizing** (web, festo.com, opened without login, "Allgemeiner
Lastfall linear"; 13 December 2026, tool version `VERSION_11` in its address). The others are listed at the end with what was tried
and why they gave no figures.

## The cases

| Case | Command | Motor, drive | Mechanics |
| --- | --- | --- | --- |
| A Single axis, Siemens 1FK2 on S210 | `sim-cli analyze single-axis --set 'parts.motor="1FK2203-2AK"' --set 'parts.drive="6SL3210-5HE10-4UF0"'` | 1FK2203-2AK, 6SL3210-5HE10-4UF0 (the first row of `sim-cli search single-axis --series 1FK2`) | the config's own belt axis |
| B T-gantry EXCT-30 | `sim-cli analyze t-gantry --config crates/machine-t-gantry/exct-30.toml` | 1FK2205-4AF per axis, 6SL3210-5HE11-5UF0 | Festo EXCT-30, direct drive |
| C Festo ELGA on the single axis | case A's machine with `--set 'parts.axis="ELGA-TB-KF-80"'` | the config's made-up motor (Festo's tool picks its own) | Festo ELGA-TB-KF-80 |
| D Festo EGC on the single axis | as C with `EGC-TB-KF-70` | as C | Festo EGC-TB-KF-70 |
| E Bahr on the single axis | as C with `ELZ-60` and motor and drive of A | as A | Bahr ELZ 60 |

### Inputs a vendor tool needs

Single axis (A, C, D, E), `crates/machine-single-axis/default.toml`:

- Horizontal (0°), stroke used 0.8 m (from 0.1 to 0.9 m of a 1.0 m axis).
- Moved masses: carriage 4.0 kg plus payload 2.0 kg, carried from 0.1 to 0.9 m and set down there; the way back is
  empty. A dwell of 0.1 s at each end.
- Profile: S-curve, 1.0 m/s, 10 m/s², jerk 100 m/s³: each move 0.8/1 + 1/10 + 10/100 = 1.0 s, so the cycle is 2.2 s
  by hand and 2.202 s simulated (the measured pass starts and ends on a base step).
- Guide friction 15 N sliding, 20 N breakaway, 20 N s/m viscous, preload 200 N (hand-written values, no catalogue
  guide). Planetary gearbox ratio 5, efficiency 0.95, backlash 0.87 mrad (hand-written). Pulley radius 20 mm, pulley
  inertia 1e-4 kg m²; belt EA 5e5 N, pretension 300 N, 0.1 kg/m.
- With an axis named (C, D, E) the config takes the axis's pulley, belt (its EA where the maker states a stretch: ELGA-TB-KF-80
  800 N / 0.00168 = 4.76e5 N), teeth in mesh and limits, and since `fix/catalogue-axis` also its moved mass and friction
  (`catalog.rs` `apply_axis`): the row's moving mass is the carriage (ELGA-TB-KF-80 1.90 kg, EGC-TB-KF-70 0.37 kg), and
  its no-load torque over the pulley radius the guide's sliding level (Festo's "max. no-load torque" at 0.2 m/s: 1.0 N m
  / 0.019894 m = 50.27 N, 0.18 N m / 0.012414 m = 14.50 N; Bahr ELZ 60 0.6 N m / 0.020690 m = 29.00 N); the breakaway
  level keeps the config's 5 N above it. The viscous part (20 N s/m), the preload and the load-dependent friction stay the
  config's: no row says how the drag grows with speed or load. Bahr prints no moved mass for its single axes, so case E
  keeps the config's 4 kg carriage (the search names that `axis-mass`). Before the fix the carriage and friction were the
  config's 4 kg and 15 N with every axis.
- Motor of A: 1FK2203-2AK, rotor 2.0e-5 kg m², 0.64 N m static torque, 1.85 N m peak, 837.8 rad/s; drive
  6SL3210-5HE10-4UF0 (1.2 A rated, 4.2 A peak as the config's ratings read them). 400 V supply.

T-gantry EXCT-30 (B), `crates/machine-t-gantry/exct-30.toml`:

- Festo EXCT-30, stroke X 1.0 m, Z 0.25 m; pulley radius 15.91 mm, no gearbox (ratio 1, efficiency 1).
- Masses: carriage 7.16 kg, Z axis 4.7 kg, payload 3.0 kg (picked at x = 0.1 m, set down at x = 0.9 m).
- Cycle: down 0.17 m, dwell 0.1 s, up, across 0.8 m, down, dwell 0.1 s, up, back. Limits X 2.5 m/s, 25 m/s²,
  150 m/s³; Z 1.5 m/s, 15 m/s², 500 m/s³.
- Friction X 20 N sliding, 26 N breakaway, 20 N s/m; Z 15 N, 20 N, 15 N s/m; preload 200 N each.
- Motors 1FK2205-4AF (rotor 5.1e-4 kg m²) on 6SL3210-5HE11-5UF0, 400 V.

### Our results

| Case | Cycle s | Peak torque N m | RMS torque N m | Peak speed rad/s | Curve used | Thermal utilisation |
| --- | --- | --- | --- | --- | --- | --- |
| A | 2.202 | 0.468 | 0.196 | 250.8 | 0.253 | 0.484 |
| B, motor a | 2.048 | 3.690 | 1.480 | 157.0 | 0.298 | 0.322 |
| B, motor b | 2.048 | 3.064 | 1.413 | 157.0 | 0.248 | 0.307 |
| C (config's made-up motor) | 2.202 | 0.568 | 0.327 | 251.9 | 0.150 | 0.258 |
| D (config's made-up motor) | 2.202 | 0.316 | 0.146 | 403.1 | 0.083 | 0.115 |
| E (motor of A) | 2.202 | 0.555 | 0.256 | 242.4 | 0.301 | 0.632 |

"Curve used" is `utilisation` (the highest share of the torque-speed curve), thermal utilisation RMS over rated torque.
Every verdict passes in A and B (`sim-cli verdicts`, same options), and in E. Before the fix C, D and E read 0.497,
0.414 and 0.481 N m peak, 0.200, 0.163 and 0.201 N m RMS (config's 4 kg carriage and 15 N friction).

## Festo Electric Motion Sizing (cases C and D)

Entered as a move table: step 1 to 800 mm with 2 kg, step 2 to 0 mm with 0 kg, each 1 m/s, 10 m/s² up and down, pause
0.1 s; horizontal, toothed belt, axis family and size fixed (ELGA 80, EGC 70), planetary gearbox 5:1, servo motor
EMMT-AS on CMMT-AS. The tool picked the jerk itself (1000 m/s³ for the ELGA, 801 m/s³ for the EGC) and the motor
(EMMT-AS-60-S for the ELGA, EMMT-AS-40-S for the EGC, read from the solution's code). Its figures:

| | ELGA-TB-KF-80 | EGC-TB-KF-70 |
| --- | --- | --- |
| Move time, cycle | 0.91 s, 2.02 s | 0.91 s, 2.02 s |
| Motor speed max | 2399.9 r/min (251.3 rad/s) | 3845.9 r/min (402.7 rad/s) |
| Motor torque max, RMS | 0.58, 0.34 N m | 0.22, 0.13 N m |
| Torque at the pulley max | 2.01 N m | 0.58 N m |
| Required force ("Nutzkraft") | 35.3 N | 23.7 N |
| Motor utilisation RMS, max | 52 %, 36 % | 60 %, 26 % |

Our runs for the same profile (`--set axis.x.max_jerk_m_s3=1000`, cycle 2.024 s), the torque at the pulley read from
`gearbox.m.output_torque` of `sim-cli run single-axis --cycle --time 4.05 --every 1` over the second pass:

| | ELGA ours | ELGA Festo | EGC ours | EGC Festo |
| --- | --- | --- | --- | --- |
| Cycle | 2.024 s | 2.02 s | 2.024 s | 2.02 s |
| Peak motor speed | 252.6 rad/s | 251.3 rad/s | 403.2 rad/s | 402.7 rad/s |
| Pulley torque max before the fix (config's 4 kg carriage and 15 N friction, backlash on) | 2.059 N m | 2.01 N m | 1.413 N m | 0.58 N m |
| Pulley torque max, axis named as shipped now (catalogue moved mass and no-load friction; config's viscous part, load-dependent friction, backlash) | 2.668 N m | 2.01 N m | 1.205 N m | 0.58 N m |
| The same, backlash off (`effects.gearbox_backlash=false`) | 2.651 N m | 2.01 N m | 0.919 N m | 0.58 N m |
| The same, also no viscous part and no load-dependent friction (`friction_x.viscous_n_s_m=0`, `effects.load_dependent_friction=false`) | 2.480 N m | 2.01 N m | 0.750 N m | 0.58 N m |
| The same, belt rigid (`effects.belt_stretch=false`) | 2.384 N m | 2.01 N m | 0.737 N m | 0.58 N m |
| The same with the breakaway level at the sliding level (`friction_x.stiction_n=15`, so the axis sets it to its no-load force), belt elastic; rigid | 2.455; 2.361 N m | 2.01 N m | 0.730; 0.725 N m | 0.58 N m |
| By hand, rigid, with the same inputs at 10 m/s² (below) | 1.826 N m | 2.01 N m | 0.555 N m | 0.58 N m |

Against Festo: as shipped +33 % (ELGA) and +108 % (EGC; the EGC's peak is an impact of the gearbox backlash, at
t = 3.04 s), backlash off +32 % and +58 %; with no viscous part and no load-dependent friction +23 % and +29 % (belt
elastic, the like-for-like row to the +19 % and +30 % before the fix), and with the breakaway at the sliding level too, so
that the guide's drag is the catalogue's no-load force alone, +22 % and +26 % (belt rigid +17 % and +25 %). The fix took the EGC from 2.4 times Festo's figure to 2.1 (1.6 without backlash) and the ELGA
from +2.4 % to +33 %: the ELGA's 4 kg and 15 N had landed near Festo's figure by chance, its own 1.90 kg and 50.27 N do
not. Peak motor speed 252.6 and 403.2 rad/s as before. Before the fix the row "catalogue inputs" was set by hand
(`--set mass.carriage_kg=...` and the friction) and read 2.386 and 0.751 N m (rigid 2.323 and 0.728). With the
breakaway at the sliding level the runs above give 2.455 and 0.730 N m: the ELGA 2.9 % above the hand-set run, the EGC
2.8 % below. The rest of that difference was not traced; the hand-set run's breakaway level and its velocity gain
(retuned now with the catalogue's carriage, then with the config's 4 kg) are not recorded.

What agrees: the profile (cycle within 0.2 %, peak speed within 0.6 %; the pulleys are the same, 125 and 78 mm a
turn; the extra speed is probably our simulated motor overshooting its setpoint, not checked). What does not, and why:

- **The named axis now brings its moved mass and no-load friction** (fixed on `fix/catalogue-axis`; before, the config
  kept its own 4 kg carriage and 15 N of guide friction with any axis, which put the EGC at 2.4 times Festo's figure).
  What still differs in the inputs: the config's viscous friction (20 N s/m, an estimate for a larger guide; at 1 m/s
  20 N on top of the EGC's 14.50 N) and load-dependent friction stay, and the config's gearbox backlash, whose impacts
  make the EGC's peak (up to 1.21 N m). Festo's no-load torque is a maximum at 0.2 m/s, which already holds the drag at
  that speed; how it grows with speed no row says.
- **With the friction at the catalogue's no-load level alone** (no viscous part, no load-dependent friction, breakaway
  at the sliding level, `effects.gearbox_backlash=false`), our peak is 22 % (ELGA, 2.455 N m) and 26 % (EGC, 0.730 N m)
  above Festo's; with the belt rigid 17 % and 25 %. A rigid hand calculation with the same
  inputs, m a r + F r + J_pulley a / r (3.9 kg · 10 · 0.019894 + 50.27 · 0.019894 + 1e-4 · 10 / 0.019894 = 1.826 N m;
  2.37 · 10 · 0.012415 + 14.50 · 0.012415 + 1e-4 · 10 / 0.012415 = 0.555 N m), lies 9 % below and 4 % below Festo's.
  The belt is not the reason: with the belt rigid our peak drops by only 1 to 4 %. The peak comes at the start of a move,
  where the simulated carriage accelerates faster than the setpoint's 10 m/s² for some 20 ms: the guide's friction is
  not fed forward and the velocity loop makes it up with an overshoot (traced in the next section). In the middle of the
  acceleration phase, where that has died away, our pulley torque is Festo's: 1.860 N m (ELGA, 7.5 % below) and 0.588 N m
  (EGC, 1 % above), the mean of `gearbox.m.output_torque` from 2.07 to 2.10 s of the rigid runs.
- **Festo's "required force" is m a**: 2.37 kg · 10 = 23.7 N on the EGC (0.37 kg moved mass + 2 kg); on the ELGA 35.3 N,
  i.e. 1.53 kg moved mass + 2 kg, not the catalogue row's 1.90 kg. Not explained; the owner may check which ELGA
  variant Festo's tool assumes. The ELGA named here brings 1.90 kg.
- **Motor torque and RMS are not comparable**: Festo's EMMT motors and EMGA gearboxes are not in our catalogue (the case
  runs the config's made-up 0.3 kg cm² motor).

### The acceleration overshoot at the start of a move

Traced on the branch `fix/accel-overshoot` (13 December 2026) with the like-for-like inputs above (catalogue friction
alone, breakaway at the sliding level, no backlash, jerk 1000 m/s³), `sim-cli run single-axis --cycle --time 4.05
--every 1`, the forward move of the second pass (setpoint acceleration from t = 2.025 s). "Peak acceleration" is the
largest central difference of `axis.x.velocity` over 5 ms (±2.5 ms) in the acceleration phase; the motor side
(`motor.m.speed` · r / 5) reads the same with the belt rigid. The figures quoted before this section (15.9 and 13.4,
elastic 17.2 and 13.8 m/s²) were differences over one step of 62.5 µs, not 5 ms (for the ELGA checked: 15.9 and
17.3 m/s² over one step).

| Variant (belt rigid unless said) | ELGA peak acc. m/s² | ELGA peak torque N m | EGC peak acc. m/s² | EGC peak torque N m |
| --- | --- | --- | --- | --- |
| As in the like-for-like row (friction not fed forward, Kp as retuned for the axis 0.0216 and 0.0153 N m s/rad, Kv 50/s) | 15.3 | 2.361 | 12.6 | 0.725 |
| The same, belt elastic (carriage; motor side) | 16.3; 16.1 | 2.455 | 13.2; 12.6 | 0.730 |
| The first move of the run, from rest with no friction held from the move before | 13.2 | 2.175 | 12.3 | 0.711 |
| Guide and motor friction off (`effects.guide_friction=false`, `motor_friction=false`) | 11.2 | 1.024 | 11.2 | 0.487 |
| Friction off, profile and position cycle 125 µs (`profile.cycle_s`, `drive.position_cycle_s`; 1 ms in the config) | not run | | 10.8 | 0.462 |
| Friction off, and the drive's delays, filters, ripple, tooth meshing and encoder steps off | 10.6 | 0.946 | 10.6 | 0.441 |
| The same with the cycles at 125 µs | not run | | 10.2 | 0.419 |
| Friction off, jerk 100 m/s³ (the config's) | 10.2 | 0.925 | 10.1 | 0.433 |
| Friction on, jerk 100 m/s³ (the config's) | 10.2 | 1.936 | 10.1 | 0.616 |
| Friction fed forward (`effects.friction_feedforward=true`, `drive.friction_feedforward_model="machine"`) | 12.7 | 2.133 | 12.4 | 0.720 |
| Kp from `sim-cli tune` (0.0302, 0.0352: phase margin 35°, gain margin 9.0 and 8.0 dB) | 14.2 | 2.334 | 11.4 | 0.696 |
| Friction fed forward and Kp from `tune` | 11.9 | 2.120 | 11.1 | 0.674 |
| The same with Kv 100/s | 12.3 | 2.169 | 11.0 | 0.669 |
| Friction fed forward and Kp from `tune`, belt elastic | 12.8 | 2.179 | 12.5 | 0.769 |

The mean acceleration over the acceleration phase is the setpoint's in every run (9.19 against 9.17 m/s², the mean of
the trapezoid): the axis lags first and makes it up later. What the table shows:

- **Not a measurement artefact and not the belt**: with the belt rigid the carriage and the motor read the same 15.3 m/s²
  over 5 ms; the elastic belt adds about 1 m/s² at the carriage.
- **The inertia feedforward is right**: with the friction off the controller's share in the middle of the acceleration
  phase is 0.009 N m against 0.251 N m of feedforward (ELGA), 0.004 against 0.202 N m (EGC), and the pulley torque
  there is the hand calculation's. Taking the gearbox's efficiency out (`effects.gearbox_efficiency=false`) changes
  nothing (11.3 and 11.2 m/s²).
- **At the config's own jerk, 100 m/s³, the axis follows**: 10.2 and 10.1 m/s² with the friction on, peak torques
  1.936 and 0.616 N m. The overshoot comes with Festo's 1000 m/s³ (the acceleration rises in 10 ms), with three causes
  whose shares differ between the two axes. Split as the peak torque's excess over the middle of the phase (1.860 and
  0.588 N m): ELGA 0.501 N m, of it 0.145 with the friction off; EGC 0.137 N m, of it 0.079 with the friction off.
- **The friction is the ELGA's main cause** (its 50.27 N against 39 N of m a): it is not fed forward
  (`effects.friction_feedforward` is off in the config), so the PI velocity loop (Tn 10 ms) builds it up from the
  following error, and the axis catches up with an overshoot. The second pass is worse than the first because the
  guide's bristles still hold the friction of the move before: at rest the ELGA's friction reads -43.8 N, held by the
  controller's -0.172 N m, and it has to swing to +50.3 N, 94 N, within the first 15 ms; the following error peaks at
  0.47 mm. A real servo without friction compensation behaves alike; that is not a modelling error.
- **Without friction some 12 % remain at the jerk's corners, in two equal parts**: both axes peak at 11.2 m/s². (1) The
  drive's delays and filters (10.6 without them): the torque reaches the shaft a few tenths of a millisecond after the
  speed setpoint, which a real drive balances by delaying the speed setpoint (SINAMICS p1428/p1429, symmetrisation); the
  model has the balance for the position setpoint only (`drive.precontrol_balance_s`). (2) The 1 ms profile cycle (10.8
  at 125 µs; 10.2 with both): the drive holds the cycle's acceleration setpoint, so its torque feedforward and its
  interpolated speed setpoint follow the profile's rising acceleration as a staircase, half a cycle (0.5 m/s² at
  1000 m/s³) behind, and the PI's integral fills that in and carries it past the corner. A drive that computes its
  acceleration precontrol from the interpolated speed setpoint does the same; one that had the jerk too could
  interpolate the acceleration. Neither changed: some 4 % each at ten times the config's jerk, and a change to the
  drive would move every machine's results.
- **The gains, the EGC's main lever**: a named axis's velocity gain is retuned by `catalog::retuned` (the square root
  of the inertia ratio, bounded by the rotor's: 0.025 to 0.0216 and 0.0153), on every path that resolves a config
  (`catalog::resolve` and `with_named`: `Sim::new`, so `run` and `analyze`, and `search`'s candidates). `sim-cli tune`
  allows 0.0302 and 0.0352 (35° phase margin at the worst bound). On the EGC, whose rotor seen through the gearbox
  (4.9 kg) outweighs the load, the gain matters more than the friction: friction feedforward alone 12.6 to 12.4 m/s²,
  the tuned gain alone to 11.4. On the ELGA the tuned gain alone gives 14.2. With the belt elastic the tuned EGC peaks
  higher (0.769 N m against 0.730): the higher gain excites the belt. No set tried tracks within a few percent with
  the friction on at 1000 m/s³; friction feedforward and the tuned gain together come closest (11.9 and 11.1 m/s²).
  The retune rule errs low on the EGC; nothing was retuned in the configs.
- **Closed since 14 December 2026**: with `effects.friction_feedforward` and the model `"characteristic"`, a named axis
  kept the config's characteristic (`drive.friction_feedforward_torque_nm`, worked out for 15 N); `apply_axis` now moves
  its guide share to the axis's friction and pulley (ELGA-TB-KF-80: 0.084 and 0.192 to 0.2314 and 0.3385 N m at 2.5
  and 250 rad/s). The model `"machine"` takes the axis's own friction.

Against Festo's 2.01 and 0.58 N m: as compared above (belt rigid) +17 % and +25 %; with the friction fed forward and the
tuned gain +5.5 % and +16 % (belt elastic +8.4 % and +33 %); the middle of the acceleration phase -7.5 % and +1 %.

Conclusion for the record: on the motion profile the two tools agree. On the load at the pulley, a single axis by name
now takes the moved mass and the no-load friction from the catalogue; with the friction at that
level alone our peak is 22 % (ELGA) and 26 % (EGC) above Festo's (belt rigid 17 % and 25 %), the controller's overshoot of the
acceleration at the start of a move at Festo's jerk of 1000 m/s³ (at the config's 100 m/s³ the axis follows within 2 %):
the guide's friction is not fed forward in the config (the ELGA's main cause), the velocity gain the named axis is
retuned to is low (the EGC's), and the drive's delays and 1 ms profile cycle lag at the jerk's corners (some 12 % with
no friction). Traced above; no modelling error found, gains not changed. In the middle of the acceleration phase our
pulley torque is within -7.5 % and +1 % of Festo's. As shipped, the config's own viscous and load-dependent
friction and its gearbox backlash add to that: +33 % (ELGA) and +108 % (EGC, a backlash impact; +58 % without it).

### Settling of the ELGA-TB-KF-80 (14 December 2026)

Case C with the friction fed forward (`--set 'parts.axis="ELGA-TB-KF-80"' --set effects.friction_feedforward=true`,
the characteristic rescaled to the axis) fails `settling`: 0.1024 mm against 0.1 mm (1FK2203-2AK on 6SL3210-5HE10-4UF0
of case A: 0.1121 mm; jerk 1000 m/s³: 0.1023 mm). No shipped config names the axis. The cause is not the
characteristic (the model `"machine"`, the axis's own friction at the planned speed: 0.1138 mm) but where the encoder
sits. In the second half of the dwell at 0.9 m (`sim-cli run ... --cycle`) the carriage is 72 to 101 µm short of its
target: the guide holds it with 39 to 42 N (below its breakaway of 55.27 N) while the belt between pulley and carriage
is stretched 51 to 56 µm by that force, and the motor, whose encoder the position loop closes on, is itself 6 to 40 µm
short (its integral rebuilds the torque the characteristic, zero at standstill, stops feeding), the gearbox's give the
rest. Belt stretch by hand: the carriage at x = 0.9 m on sections of L1 = 0.15 + 0.9 = 1.05 m and L2 = 0.45 + 2 - 0.9
= 1.55 m (`geo`, teeth rigid), k = EA (1/L1 + 1/L2) = 4.762e5 · 1.5975 = 7.61e5 N/m, so 40.5 N stretches it 53 µm.

What a motor encoder cannot remove: with the motor exactly on target the carriage stays stuck while the belt's pull
F = k e is below the breakaway, so it may stop up to F_breakaway / k off: 55.27 / 7.61e5 = 0.073 mm as configured, and
at the corner of the axis's bounds (breakaway 82.9 N, EA 3.81e5 N, k = 6.09e5 N/m) 0.136 mm, over the 0.1 mm limit
whatever the gains. The runs agree (`verdicts single-axis --bands`, the axis named, Kp as retuned 0.0216 N m s/rad):

| Variant | Nominal | 60 samples: highest, share passing | Worst corner (`--worst`) |
| --- | --- | --- | --- |
| Friction not fed forward | 0.0632 mm | 0.1030 mm, 98.3 % | 0.1336 mm |
| Friction fed forward | 0.1024 mm | 0.1434 mm, 21.3 % | 0.1824 mm |
| Fed forward, Kp 0.025 (the config's own before the retune) | 0.0984 mm | not run | not run |
| Fed forward, Kp 0.0344 from `sim-cli tune` (35.2°, 7.35 dB; `margins --bands` 39.9° and 8.0 dB at least) | 0.0909 mm | 0.1312 mm, 54.0 % | 0.1548 mm |
| Fed forward, Tn 5 ms / Kv 80 1/s / belt rigid | 0.0804 / 0.0803 / 0.0428 mm | not run | not run |
| Fed forward, position loop on a load-side scale (`effects.load_encoder=true`, 1 µm) | 0.0426 mm | 0.0653 mm, 100 % | 0.0887 mm |
| Not fed forward, load-side scale | not run | not run | 0.0816 mm |

The gains move the nominal figure (the motor's share) but not the bound: no motor-side tuning holds 0.1 mm across the
axis's bounds, by hand or run (the tuned gain still passes only 54 % of the samples). This pairing settles to 0.1 mm only
with the position loop closed on the carriage, a direct measuring system (a linear scale on the axis, read by the
drive as a second encoder, as the S120's direct measuring system the model's `effects.load_encoder` stands for), which
passes in every run above. On the motor encoder the worst corner reads 0.134 mm without and 0.155 to 0.182 mm with the
friction fed forward: no tolerance below 0.2 mm is held across the bounds that way. Not changed: the single axis's own config names no axis and passes as shipped; the
retune rule (`catalog::retuned`) scales the gain with the inertias and does not see friction, which is not what limits
here.

## Tools not run

| Tool | Case | Why not run |
| --- | --- | --- |
| Siemens TIA Selection Tool, S210 + 1FK2 | A, B | Opened in the browser on 13 December 2026 (tiaselectiontool.siemens.com, no login needed to start a project). Its catalogue lists "Drive design (integrated in the TIA Selection Tool with SIZER)", marked "In Kürze konfigurierbar"; choosing it answers that the feature is not available in the cloud and offers the desktop download. The desktop version is a Windows installer with Siemens' licence to accept: left to the owner. |
| Festo Handling Guide Online / Electric Motion Sizing for an EXCT | B | Not tried in this session (time); the EXCT-30 is a two-axis gantry, which Electric Motion Sizing hands to "Mehrachs-Handling". The formula comparison of `docs/validation.md` stands for it. |
| IMI Bahr Linear Axis Configurator | E | bahr-modultechnik.de now leads to IMI Norgren; its Linear Axis Configurator (bahrconfigurator.norgren.com, opened without login on 13 December 2026) has a "system calculation" from forces Fx, Fy, Fz, moments Mx, My, Mz, mean speed, acceleration, carriage extension and stroke: a guide-load selection, no motor sizing. Entered: horizontal, Fz 19.62 N (the 2 kg payload), 0.73 m/s mean speed (1.6 m in 2.2 s), 10 m/s², 800 mm stroke, all moments 0. "Start calculation" showed no result; the form notes that all occurring moments must be considered, and case E defines no lever arm for them. Left to the owner with the payload's place on the carriage. |
| Festo Electric Motion Sizing, case C/D with our motor | C, D | The tool offers Festo motors only; a 1FK2 cannot be entered. |

For the owner: install the TIA Selection Tool (offline) and enter case A and case B as listed above; the figures to
compare are the motor's peak and RMS torque, speed and utilisation of the table "Our results".
