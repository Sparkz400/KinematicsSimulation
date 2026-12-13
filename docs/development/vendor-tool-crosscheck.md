# Cross-check against vendor sizing tools

Five shipped cases with every input a vendor sizing tool asks for, our results from real `sim-cli` runs, and, where a
vendor tool could be run without an account, the vendor's figures beside ours. Written 13 December 2026 on the branch of
audit round 3 (commit `fde9abb0`); `sim-cli` built `--release` from it. The gearbox ratings of the single axis may change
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
  800 N / 0.00168 = 4.76e5 N), teeth in mesh and limits; **the carriage mass
  and the guide friction stay the config's** (a single axis by name brings no moved mass, `catalog.rs`
  `axis_data`): 4 kg and 15 N, not the maker's carriage. This matters for the comparison below.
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
| C (config's made-up motor) | 2.202 | 0.497 | 0.200 | 251.9 | 0.131 | 0.158 |
| D (config's made-up motor) | 2.202 | 0.414 | 0.163 | 403.1 | 0.109 | 0.129 |
| E (motor of A) | 2.202 | 0.481 | 0.201 | 242.4 | 0.261 | 0.496 |

"Curve used" is `utilisation` (the highest share of the torque-speed curve), thermal utilisation RMS over rated torque.
Every verdict passes in A and B (`sim-cli verdicts`, same options).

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
| Peak motor speed | 252.7 rad/s | 251.3 rad/s | 403.8 rad/s | 402.7 rad/s |
| Pulley torque max, config as shipped (4 kg carriage, 15 N friction, backlash on) | 2.059 N m | 2.01 N m | 1.413 N m | 0.58 N m |
| Pulley torque max with the catalogue's moved mass and maximum no-load torque, backlash off | 2.386 N m | 2.01 N m | 0.751 N m | 0.58 N m |
| The same, belt rigid (`effects.belt_stretch=false`) | 2.323 N m | 2.01 N m | 0.728 N m | 0.58 N m |
| By hand, rigid, with the same inputs at 10 m/s² (below) | 1.826 N m | 2.01 N m | 0.555 N m | 0.58 N m |

What agrees: the profile (cycle within 0.2 %, peak speed within 0.6 %; the pulleys are the same, 125 and 78 mm a
turn; the extra speed is probably our simulated motor overshooting its setpoint, not checked). What does not, and why:

- **The shipped single axis is not Festo's axis.** With an axis named, the config keeps its own 4 kg carriage and 15 N
  of guide friction. On the ELGA that happens to land near Festo's figure (+2.4 %); on the small EGC it is 2.4 times
  Festo's. This is a difference of inputs, not of the model: a user who names an axis must also set the carriage mass
  and friction, which the page and the CLI do not say today.
- **With the catalogue's inputs** (`--set mass.carriage_kg=1.90` or `0.37`, the catalogue's moved mass; guide friction
  set to the catalogue's maximum no-load torque over the pulley radius, 50.27 N and 14.50 N, no viscous part, no load-dependent
  friction; `effects.gearbox_backlash=false`, because the backlash makes the output torque a train of impacts of up to
  1.21 N m on the EGC), our peak is 19 % (ELGA) and 30 % (EGC) above Festo's. A rigid hand calculation with the same
  inputs, m a r + F r + J_pulley a / r (3.9 kg · 10 · 0.019894 + 50.27 · 0.019894 + 1e-4 · 10 / 0.019894 = 1.826 N m;
  2.37 · 10 · 0.012415 + 14.50 · 0.012415 + 1e-4 · 10 / 0.012415 = 0.555 N m), lies 9 % below and 4 % below Festo's.
  The belt is not the reason: with the belt rigid our peak drops by only 3 %. The peak comes at the start of a move,
  where the simulated carriage accelerates at 14.6 m/s² (ELGA) and 13.5 m/s² (EGC) while the setpoint asks 10 m/s²:
  the feedforward covers part of the torque and the position controller's feedback makes up the rest with an
  overshoot. The same hand formula at those accelerations gives 2.21 N m and 0.685 N m, within 6 % of the rigid run.
  So Festo's figure is close to a rigid model on the setpoint's acceleration, and ours is higher by the controller's
  overshoot, which a tool that sizes from the setpoint does not have. Whether the config's controller gains are
  realistic for these axes was not checked.
- **Festo's "required force" is m a**: 2.37 kg · 10 = 23.7 N on the EGC (0.37 kg moved mass + 2 kg); on the ELGA 35.3 N,
  i.e. 1.53 kg moved mass + 2 kg, not the catalogue row's 1.90 kg. Not explained; the owner may check which ELGA
  variant Festo's tool assumes. Our "catalogue's inputs" use 1.90 kg.
- **Motor torque and RMS are not comparable**: Festo's EMMT motors and EMGA gearboxes are not in our catalogue (the case
  runs the config's made-up 0.3 kg cm² motor).

Conclusion for the record: on the motion profile the two tools agree; on the load at the pulley the result depends first
on the moved mass and friction, which our single axis does not take from the axis it names; with the catalogue's inputs
a rigid hand calculation agrees with Festo within 9 %, and our simulation is higher by the controller's overshoot of the
acceleration at the start of a move (the belt's stretch adds 3 %).

## Tools not run

| Tool | Case | Why not run |
| --- | --- | --- |
| Siemens TIA Selection Tool, S210 + 1FK2 | A, B | Opened in the browser on 13 December 2026 (tiaselectiontool.siemens.com, no login needed to start a project). Its catalogue lists "Drive design (integrated in the TIA Selection Tool with SIZER)", marked "In Kürze konfigurierbar"; choosing it answers that the feature is not available in the cloud and offers the desktop download. The desktop version is a Windows installer with Siemens' licence to accept: left to the owner. |
| Festo Handling Guide Online / Electric Motion Sizing for an EXCT | B | Not tried in this session (time); the EXCT-30 is a two-axis gantry, which Electric Motion Sizing hands to "Mehrachs-Handling". The formula comparison of `docs/validation.md` stands for it. |
| IMI Bahr Linear Axis Configurator | E | bahr-modultechnik.de now leads to IMI Norgren; its Linear Axis Configurator (bahrconfigurator.norgren.com, opened without login on 13 December 2026) has a "system calculation" from forces Fx, Fy, Fz, moments Mx, My, Mz, mean speed, acceleration, carriage extension and stroke: a guide-load selection, no motor sizing. Entered: horizontal, Fz 19.62 N (the 2 kg payload), 0.73 m/s mean speed (1.6 m in 2.2 s), 10 m/s², 800 mm stroke, all moments 0. "Start calculation" showed no result; the form notes that all occurring moments must be considered, and case E defines no lever arm for them. Left to the owner with the payload's place on the carriage. |
| Festo Electric Motion Sizing, case C/D with our motor | C, D | The tool offers Festo motors only; a 1FK2 cannot be entered. |

For the owner: install the TIA Selection Tool (offline) and enter case A and case B as listed above; the figures to
compare are the motor's peak and RMS torque, speed and utilisation of the table "Our results".
