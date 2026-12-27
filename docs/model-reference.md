# Model reference

Deutsche Fassung: [Modellreferenz](de/modellreferenz.md).

The equations the simulator solves, taken from the code and its comments. Each section names the source file. Config keys are written as `table.key`; their units are in the [config reference](config-reference.md).

- [Structure of one time step](#structure-of-one-time-step)
- [Integrator](#integrator)
- Components: [belt](#belt-sections), [guide friction](#guide-friction-lugre), [motor shaft](#motor-shaft-friction-ripple-cogging), [slide presliding](#slide-presliding-friction), [tooth meshing](#tooth-meshing), [gearbox](#gearbox), [hard stops](#hard-stops), [drive and motor](#drive-and-motor)
- Machines: [T-gantry](#t-gantry), [single axis](#single-axis), [delta picker D3](#delta-picker-d3), [linear delta](#linear-delta), [toggle press](#toggle-press)
- Motion: [controller](#motion-controller), [profile generator](#profile-generator), [corner blending](#corner-blending), [path planners](#path-planners), [input shaper](#input-shaper)
- [Analysis quantities](#analysis-quantities), [verdicts](#verdicts), [other analyses](#other-analyses), [effect views](#effect-views), [fit](#fit)
- [Known shortcuts](#known-shortcuts), [other simplifications](#other-simplifications)

Hand calculations on the T-gantry and the single axis that name a pulley of 20 mm, a belt of 5·10⁵ N and 0.1 kg/m are the tests' round values (`HAND_VALUES` of the two crates), not the shipped parts.

Notation: x, z tool axes; a, b pulley angles (after the gearbox); φ motor shaft angle; r pulley radius; i gear ratio; T belt tension; τ torque; ω speed; g = 9.80665 m/s².

## Structure of one time step

Source: [`sim.rs`](../crates/sim-components/src/sim.rs), [`control.rs`](../crates/sim-components/src/control.rs).

One base step `sim.dt_s` (62.5 µs):

1. The controller reads the motor angles and speeds from the state at the start of the step and runs the loops that are due:
   - profile generator, every `profile.cycle_s` (1 ms): new tool setpoints, input shaping, inverse transformation, fieldbus delay
   - position loop, every `drive.position_cycle_s` (1 ms)
   - velocity loop, every `drive.velocity_cycle_s` (125 µs)
   - current loop, every base step: the voltage each winding gets over the step
2. The machine is told whether the payload is attached, whether the cycle dwells and whether the drives are disabled.
3. The mechanics and the winding currents are integrated together over the base step with the voltages held constant (zero-order hold, as an inverter holds its voltage over a PWM period); the motor torque follows the current within the step. With the drives disabled, the mechanics alone, with no torque from the current; a servo rotor that turns keeps the drag of its iron loss (`effects.iron_loss`), held over the step at the step start's speed ([iron loss](#motor-model-additions-of-14-november-2026)).
4. The drives take the step's end: current, electrical energy, copper loss and shaft work; then the DC links (a shared one after all drives), the trip, and the winding's heating.
5. The machine ends the step (`Machine::after_step`: tooth jumps, the gearboxes' and slides' friction anchors), and with `effects.part_heating` the parts warm by the losses at the step's end.

The simulation never looks at the wall clock. The same config and the same commands give bit-identical results.

## Integrator

Source: [`integrate.rs`](../crates/sim-core/src/integrate.rs).

Classical fourth-order Runge-Kutta with `sim.substeps` (4) sub-steps per base step, so the mechanical step is 15.6 µs. The integrator treats the state as one vector and does not know which entries are positions. The simulation (`Sim::step` in [`sim.rs`](../crates/sim-components/src/sim.rs)) hands it the machine's state with seven entries per drive appended (`WINDING_STATES`), and one more for the work of an obstacle's push (`effects.crash`). For the servo the first four are the winding current and, from zero at the start of the step, the electrical energy ∫ u i dt, the copper loss ∫ R i² dt and the shaft work ∫ τ ω dt; the other three rest. A stepper and an induction motor keep their phase currents or fluxes there. The machine and the core know nothing of the windings; the drive gives their rates (`DriveParams::winding_rates`).

**The winding's own part is exact** (since 23 December 2026). A servo's current, and each of a stepper's two, settles with its winding's time constant L / R: i' = −λ i + n(t, x), λ = R / L, with the voltage held over the step and the back-EMF and the couplings in n. The sub-steps take −λ i out of the Runge-Kutta scheme by its integrating factor (Lawson's method, `Rk4::step_relaxing`), about the value the current would settle at under its rate at the start of the sub-step. With k₁ to k₄ the stages' whole rates, E = e^{−λ h / 2} and F(t) = (1 − e^{−λ t}) / λ, only what changes within the sub-step is left to the scheme, mᵢ = kᵢ − k₁ + λ (iᵢ − i₁):

```text
i₂  = i + F(h/2) k₁
i₃  = i + F(h/2) k₁ + h/2 m₂
i₄  = i + F(h) k₁ + h E m₃
i⁺  = i + F(h) k₁ + h/6 (2 E (m₂ + m₃) + m₄)
```

At a constant speed the current is exact whatever h λ is, and the scheme keeps the fourth order in everything else, the energies ∫ u i dt, ∫ R i² dt and ∫ τ ω dt among them, which the plain stages integrate with the same currents. The reference point matters: about u / R, the back-EMF left to the scheme, the drive's trace was off the independent reference by 1e-8 of its peak, a hundred times the plain scheme's error (`the_drive_with_delays_filters_feedforward_and_limits_matches_the_python_reference`). Solving the winding exactly between two half steps of the rest (Strang's splitting) keeps only the second order and the energies apart by as much: the test `the_relaxing_step_keeps_the_order_and_the_energy_a_splitting_loses` halves the step of a motor on a winding and finds the error falling at least 16 times with the one and 4 times with the other. An induction motor's four fluxes, which the frame's turning couples, stay in the plain scheme.

Assumptions: the winding voltages are held over a base step (zero-order hold), as an inverter would; the torque follows the current within the step. Friction, backlash and belt slack are not handled as events; they are integrated through with the step. The step-size test (halving the step changes the travel by less than 1 %) is what justifies that.

### Whole steps where the error allows them

Since 24 December 2026 a base step is first tried whole, as one Runge-Kutta step of 62.5 µs, and taken again from its start in `sim.substeps` where its error is above `sim.step_tolerance` (`Sim::advance_with_windings`). The error costs nothing: the second stage gives the midpoint rule's step too, and the two differ by h/6 (k₁ − 4 k₂ + 2 k₃ + k₄), a term of h³ (`Rk4::error`), taken per state as a share of the largest size that state has had. It overstates the fourth-order step's own error, which is of h⁵. Under a rate r that is too fast for the step it grows with (r h)³, so it finds such a step before the run diverges: the slides' friction bristles of the linear delta relax with a rate that rises with the speed and pass the scheme's bound of 2.785 / h there (test `a_step_too_long_for_the_friction_is_taken_again_finer`). After a step in sub-steps the next one is tried whole again once its error, scaled by `substeps`³, is under half the tolerance. A step in which something is touched, or for which the machine asks finer ones (a hard stop, a loose part, a slider on a worn pin), is never whole. How large the tolerance may be is a machine's own: the energy budget has to close to 0.1 % on every config of it, those without any damping included. Most ship with 3 · 10⁻³, the dual-arm SCARA and the palletiser with 10⁻². The T-gantry has 10⁻³: without damping its belts' vibration lost 0.23 % of the energy at 3 · 10⁻³ and 0.003 % at 10⁻³, as with fixed sub-steps.

The base step stays as it is, because it is the drive's current-controller cycle: a longer one would be another drive. On every shipped machine the RMS torques, currents and following errors over a second of the cycle are within 0.5 % of their peak of those at eight times the sub-steps, all fixed (`whole_steps_give_the_figures_of_fine_ones`). The rule does not look at the clock, and what it remembers (whether to try, the states' sizes) is part of a snapshot, so runs stay bit-identical.

## How far the numerics may have a figure wrong

Source: [`numerics.rs`](../crates/sim-components/src/numerics.rs). `sim-cli numerics MACHINE`, `verdicts --numerics`, `report --numerics`; in the app the box "numerical error" beside "Check the cycle"; in Python `numerics(config)`.

Every figure of a cycle comes out of a finite step. The study runs the cycle five times side by side: as configured (whole steps where the error allows them); with every step in `sim.substeps`, in twice and in four times as many; and as configured with the figures taken from every second base step only. From these, for each figure and each check:

- **The order.** With q₁, q₂, q₄ the figure at the step, half and a quarter of it, p = log₂((q₁ − q₂) / (q₂ − q₄)). The method is of fourth order: where p lies in 3 to 5.5, the figure closes in as it should, and Richardson's estimate q₄ − (q₂ − q₄) / 15 is what an infinitely fine step would give.
- **The error** of the figure as configured is its distance from that estimate, plus what is left open in the estimate (a fifteenth of the last change), plus the sampling error. Where the order is another one, Richardson does not apply, and the error is twice what the runs lie apart. That is the case behind contacts, stick-slip, backlash and a peak that jumps to another moment, and the order column shows it (empty, or a number that is not 4).
- **At least a thousandth of the value**, unless every run gave exactly the same. The drives' encoders count (`effects.encoder_resolution`): another step moves the moment of a count, and a peak torque that hangs on one jumps by its worth, or in five runs just does not. That scatter does not get smaller with the step: on four shipped machines runs with 1 to 33 times the sub-steps differed by 10⁻⁸ to 7 · 10⁻⁴ of the value, 32 against 33 times by as much as any. So on the shipped machines, whose integration error lies below it, no figure shows the order 4, on nine of them not at a single sub-step with ideal sensors either: Richardson's estimate is there for a machine whose step is too coarse for it.
- **The sampling error** is what taking the figures at half as many moments changes: peaks are read at every base step (belt tensions, guide loads and the path every millisecond), and sums are formed there.

A check whose value lies nearer to its limit than this error, or that comes out the other way in one of the finer runs, is **undecided**: it does not count as passed, `verdicts`, `numerics` and `report` end with exit code 1, and the report, the summary and the notes (`within-numerical-error`) say so. The study is run where it is asked for, because the finest run takes four times as long as the fixed sub-steps do and those about three times as long as the adaptive ones; without it each front end says "numerical error: not checked".

What it does not see: the base step `sim.dt_s` is the drive's current-controller cycle and the controllers' cycles are the drive's own, so they are not made finer; `thermal-warm-start` is a small difference of temperatures, and runs with five to nine times the sub-steps lay up to 1.02 · 10⁻⁴ K apart where the study told 1.0 · 10⁻⁴ K (its limit is 0.1 K); a figure all of whose runs share a wrong model has the same error in all of them; and an error band is a different thing (`--bands`): that is what uncertain *inputs* do, and on nearly every check it is far larger.

## Belt sections

Source: `Belt` in [`mech.rs`](../crates/sim-components/src/mech.rs).

A *section* is the belt between two points that hold it: a driven pulley or a clamp. Idlers in between are free, so the tension is the same along the whole section. A section has a geometric length `geo` (set by the pose) and holds `mat` of unstretched belt (changed by the pulleys feeding belt in or out).

```text
e        = geo − mat                                   stretch
k        = EA / mat                                    stiffness
T_el     = EA · e / mat                                elastic tension
T        = T_el + c_s · (d geo/dt − d mat/dt)          with damping
tension  = max(0, T)                                   with effects.belt_slack
```

**Damping variants.** `c_s` is one of:

| Switches | c_s |
| --- | --- |
| `belt_damping` on, `belt_material_damping` off | `belt.damping_n_s_m`, the same for every section whatever its length |
| both on | `belt.damping_time_s` · EA / mat: in proportion to the section's stiffness, so a short section damps more |
| `belt_damping` off | 0 |

**Slack.** With `effects.belt_slack` the tension cannot go below zero. With the switch off the belt can push. Each machine counts the seconds during which any section has a tension of zero or less (signal `belt.slack_time`). The teeth jumping over a pulley is an effect of its own ([belt tooth jump](#belt-tooth-jump)).

**Energy-consistent form.** The force that pulls on the clamps and the load is `tension`. The force on the belt material that a pulley feeds into the section is larger:

```text
material = tension + T_el · e / (2 · mat)  =  tension + T_el · strain / 2
V        = ½ · EA · e² / mat                           stored energy
```

Stretched belt carries its strain energy along when it passes a pulley, and `material` is −∂V/∂mat. The pulleys are driven with `material`, the load with `tension`. The factor is about 1.0003 and makes the model conserve energy exactly. A slack section (e < 0) has tension and material force both max(0, T) and no stored energy.

**Pretension and pulley radius.** A section of length `geo` at pretension T₀ holds geo / (1 + T₀/EA) of unstretched belt. The pulley radius is taken to hold at pretension, so a pulley feeds `r_mat = r / (1 + T₀/EA)` of unstretched belt per radian. That makes the kinematics exact for an evenly tensioned belt.

**Tooth stiffness** (`effects.belt_tooth_stiffness`). The teeth in mesh on a driven pulley are a spring `belt.tooth_mesh_stiffness_n_m` in series with the section. It is modelled as extra belt length EA / k_tooth, added to the geometric length once per driven pulley the section ends at. Then k = EA / mat is belt and teeth in series: 1/k = L/EA + 1/k_tooth.

**Belt mass** (`effects.belt_mass`). Lumped on the pulleys as inertia, not spread along the belt: see each machine.

**Temperature** (`effects.temperature`). EA is multiplied by `temperature.belt_stiffness_scale`; with `effects.thermal_feedback` also by the belt's stiffness factor at its temperature (`ThermalFeedback::belt_stiffness_factor`, see [temperature feedback](#temperature-feedback)). A product that leaves EA at zero or below is refused.

**At rest.** The unstretched belt per section at an equilibrium is found by bisection from two conditions: the tension differences the load needs, and the total amount of belt, which is fixed.

Not modelled: the tooth's contact beyond its stiffness and the jump below, wear, a belt mass that moves with the load. The spans' sideways vibration is reported as a frequency only ([below](#sideways-vibration-of-the-belt-spans)).

## Belt tooth jump

Source: `ToothJump` in [`mech.rs`](../crates/sim-components/src/mech.rs); `effects.belt_tooth_jump`, off by default, elastic model only (the rigid model has no tensions). Needs `effects.belt_mass`: the belt's mass is what slides.

**Climbing out.** At a driven pulley with the sections a and b on either side (tensions T_a, T_b), the teeth climb out of the grooves when

```text
|T_a − T_b| > c · max(0, min(T_a, T_b))        c = k · z_m · p / r
```

Each of the z_m teeth in mesh (`ratings.belt_teeth_in_mesh`) is held in its groove by the tension's radial pull over one pitch, T · p / r, and pushed out by its share of the effective pull times the tangent of an effective flank angle; k = 1 / that tangent is `belt.tooth_jump_factor` (an estimate, 2.4, bounds 1.2 to 4.8: flank, friction and the tooth's give together, not derived from the tooth profile). Summed over the teeth the pull the pulley takes is proportional to the slack side's tension, as the torque at which timing belts jump is reported to rise with their installation tension (no maker's chart was read for the factor). On a pulley drive with both sides at P ± F/2 the teeth jump at F = c P / (1 + c/2): with 10 of 25 teeth in mesh, c = 2.4 · 10 · 5 mm / 20 mm = 6 and F = 1.5 P, between the makers' rule of a pretension at least the effective pull (slack side at P/2) and the slack side going slack at 2 P. With the EXCT-30's 10 of 20 teeth c = 7.54 and F = 1.58 P.

**The jump.** Per driven pulley the elastic state carries six more entries (`JUMP_STATES`): the belt's slip over the pulley u (m of belt), its rate w, the direction of a jump under way (0 while in mesh), u where it began, the jumps counted and the ridge force F_s. The sections see the pulley angle plus u / r, so a slip of u feeds u · r_mat / r of material from one section into the other. While the teeth are out (decided after each base step, `Machine::after_step`):

```text
m · (r · d²a/dt² + d²u/dt²) = F − F_s · sin(2π d / p)     belt, F = belt torque / r its pull towards +u, d = u − u_start
J' · d²a/dt² = gear + r · F_s · sin(2π d / p) + mesh       pulley, J' = J_pulley − m r²
F_s = c · min(T_a, T_b) at the moment it climbed out, held over the jump
```

m is the belt's mass that the machine lumps on that pulley (single axis: the whole belt; T-gantry: half of it on each). The belt moves on its own and the pulley holds it back with a ridge force, the potential F_s p / (2π) (1 − cos(2π d / p)); with its kinetic energy ½ m ((v + w)² − v²) on top of what the pulley's lumped inertia counts (v = r da/dt), the energy is exact. Where the belt crosses the next groove (|d| = p) the teeth fall in: u is set to u_start ± p, the jump is counted (`pulley.<motor>.tooth_jumps`), and belt and pulley run on at the speed that keeps their momentum (a plastic impact). Where it slides back over the groove it left, it falls in there, uncounted. Where the pull settles below the ridge the belt stays half out, carrying the load through the ridge. What changes the energy at once (the start, the landing) is reported as `power.tooth_jump` over that base step, so the energy budget closes; a jump is found at the end of a step and lands up to one step late, so in a run that ratchets the budget's remainder grows (the single axis at 90 N of pretension, `sim-cli analyze single-axis --set effects.belt_tooth_jump=true --set belt.pretension_n=90 --budget FILE`: 11.18 J, 15 % of the 74.59 J supply, in the jumps and 0.37 % unaccounted at the base step; the test `jumping_teeth_fail_the_check_and_close_the_energy_budget` records 0.21 % at half the step and 0.14 % at a quarter and holds it within 1 %).

Signals: `pulley.<motor>.tooth_jumps` (count) and `pulley.<motor>.tooth_slip` (u, m), `power.tooth_jump` (W). Verdict `belt-tooth-jump`: the jumps during the measured pass, which must be 0.

Assumptions: one jump law per pulley, with the configured teeth in mesh or, with `effects.belt_wrap`, those of the wrap at the pose ([Belt wrap](#belt-wrap)); no radial motion of the belt, so the energy with which the tension presses a tooth back into its groove is not modelled (a tooth that climbs out and falls back takes nothing); the teeth themselves are not hurt (their load is `belt-tooth-load`).

## Belt wrap

Source: `wrap_angle` in [`mech.rs`](../crates/sim-components/src/mech.rs), `Machine::belt_wraps`; `effects.belt_wrap`, off by default (so that earlier results stay as they were). The teeth in mesh on a driven pulley are counted from the angle φ by which the belt wraps it at the pose, in place of `ratings.belt_teeth_in_mesh`:

```text
z_m  = φ / (2π) · 2π r / p = φ · r / p                    teeth in mesh
lean = atan2(h, d) − asin((r + r₂) / sqrt(d² + h²))       per span, to the next wheel at (d, h), radius r₂
φ    = π − lean_upper − lean_lower
```

r₂ is positive where pulley and wheel lie on either side of the belt, negative where on the same side, 0 for a clamp; a span that leaves level leans by 0. With it the tooth-jump law's c = k · z_m · p / r becomes **c = k · φ**, whatever the pitch and radius, and the belt's tooth load (`belt-tooth-load`) counts φ · r / p teeth (at most 12) at the smallest wrap of the measured pass.

Both machine crates give their geometry: the T-gantry its carriage idlers (`idler.radius_m`) beside the carriage at the heights ±(r + r_i), the single axis the clamp at the pulley's height and the idler as large as the pulley at the far end. In both the spans leave the motor pulleys level at every pose: **φ = π wherever the carriage is**, 12.6 teeth on the default configs' pulley (r = 20 mm, p = 5 mm, against the 10 configured), 10 of the EXCT-30's 20. The tooth-jump limit is then 2.4 π = 7.54 times the slack side, against 6 with the configured 10 teeth.

Assumptions: the wheels stand where the scene draws them; the belt's sag and the teeth's give do not change the wrap.

A machine file works the wrap out for any layout (`geometry::wrap` in [`sim-netlist`](../crates/sim-netlist/src/geometry.rs)): each wheel has a radius signed by the way the belt runs round it (+ anticlockwise, − clockwise, 0 a clamp), the straight run from wheel a to wheel b leaves in the direction t = cos α e + sin α e⊥ with e the unit vector between the centres, D their distance and sin α = −(ρ_b − ρ_a) / D, and the wrap is how far t turns round the pulley, in its sense, from 0 to 2π. For the crates' layouts that is the φ above ([machine files](machine-files.md#the-belts-wrap-and-a-leaning-axis)).

## Sideways vibration of the belt spans

Source: `span_frequency`, `span_detuning`, `drive_excitations` in [`mech.rs`](../crates/sim-components/src/mech.rs); each machine's `span_signals`; `effects.belt_span_vibration`, off by default. Signals and a check only: nothing acts back on the motion.

Each free span between two of the points that guide the belt (pulleys, idlers, clamps) is a string at the live tension of its section:

```text
f1 = sqrt(T / μ) / (2 L)          μ = belt.mass_kg_m, L the span's length, T its section's tension; 0 when slack
```

The belt's own speed would lower it by 1 − v² / c² (c = sqrt(T / μ), 55 m/s at 300 N and 0.1 kg/m), below 0.2 % here, left out. The drives excite the belt at the tooth mesh |v_pulley| / p and, with `effects.torque_ripple`, at the motors' ripple and cogging orders times their turns per second. `belt.span_detuning` is the smallest min |f1 − f_e| / f1 over spans and excitations, capped at 1 (a span far from every excitation, a slack span or a machine at rest). Spans: single axis 3 (motor pulley to carriage, motor pulley to idler, idler to carriage), T-gantry 8 (clamp to carriage idler, carriage idler to motor A, motor A to the lower left carriage idler, down to the Z-bottom idler and up again, to motor B, motor B to the carriage idler, carriage idler to the clamp), their lengths those of the sections' geometry without the teeth in mesh.

Verdict `belt-span-resonance`: the lowest `belt.span_detuning` while the axes run at a steady speed (every acceleration setpoint 0, some speed setpoint not), sampled once per millisecond, must stay at or above `ratings.belt_span_resonance_band` (0.1). A sweep through a resonance while speeding up passes in moments; a cruise on one does not. On a linear axis the spans' lengths change during a cruise, so their frequencies sweep, and a sweep across an excitation in a cruise fails the check as well: it is slow, the ±10 % band of a 200 Hz span 0.5 m long takes 0.2 L / v = 0.1 s at 1 m/s, 20 periods, enough for a lightly damped span to ring up. The default T-gantry fails it so (`sim-cli verdicts t-gantry --set effects.belt_span_vibration=true`: detuning 6.44e-6; its Z axis runs at 0.4 m/s: the tooth mesh at 0.4 m / 5 mm = 80 Hz meets spans 4 and 5, down to and up from the Z-bottom idler, whose frequency changes with z). Belt makers ask to keep a span's natural frequency away from the drive's excitations without a figure; 10 % is the separation usually kept from a resonance (an estimate).

Not built: the amplitude. A lumped first-mode oscillator driven by the tension's fluctuation would need a damping of the sideways motion that nobody publishes and a forcing term (tension times the span's curvature) that has no measurement to be checked against; the frequency and the check need neither. Only the first mode; its harmonics n f1 are not checked.

## Guide friction (LuGre)

Source: `Lugre` in [`mech.rs`](../crates/sim-components/src/mech.rs).

One internal state s per contact, the bristle deflection:

```text
g(v)   = λ · ( F_c + (F_s − F_c) · exp(−(v / v_s)²) )
ds/dt  = v − σ₀ · |v| · s / g(v)
F_f    = σ₀ · s + σ₁ · ds/dt + b · v
```

F_c `coulomb_n`, F_s `stiction_n`, v_s `stribeck_m_s`, σ₀ `bristle_stiffness_n_m`, σ₁ `bristle_damping_n_s_m`, b `viscous_n_s_m`. In steady sliding F_f = g(v)·sign(v) + b·v.

**The bristles' damping fading with the speed** (`effects.bristle_damping_fade`, on as shipped, off where a config has no switch): σ₁(v) = σ₁ exp(−(v / v_d)²), v_d = v_s / 10 (Olsson, "Control Systems with Friction", Lund 1996, Eq. (3.8); v_d a tenth of v_s as in his section 3.6). A constant σ₁ makes the contact give energy back where it breaks away with its bristles bent to the stiction level, whenever σ₁ > b F_c / (F_s − F_c): the condition under which the LuGre map v → F is passive (Barabanov and Ortega 2000, as Koopman, Jeltsema and Verhaegen restate it, CDC 2008, Proposition 4.1, Eq. (21); it has no factor 4, which belongs to Olsson's sufficient bound σ₁(v) |v| ≤ 4 g(v) of his Property 3.3). The single axis's guide (b 20 N s/m, F_c 15 N, F_s 20 N) allows 60 N s/m against its 1500; every shipped guide has 1500 N s/m against a bound of 10 (stepper axis) to 120 N s/m (induction lift). By experiment, the contact alone driven at a given speed (Euler, 1 to 2 ns): a reversal from −0.1 to 0.1 m/s at 1, 10 or 100 m/s² gives no energy back with either damping, but the constant σ₁ dissipates 23.5 mJ against 17.7 mJ at 100 m/s² (34.4 against 32.4 mJ at 10 m/s²); a breakaway from the bent bristles to 1 m/s gives none back at 100 m/s², and 5.8 mJ (against 99 mJ dissipated over 3 ms) at 1e4 m/s², 10.7 mJ at 1e6 m/s²; with the fade none in any of them. The fade keeps σ₁ where the bristles hold (presliding, µm/s) and takes it off where they slide. It is on in every shipped config since 13 December 2026, so that the shipped friction is passive (it was off at first: σ₁ = 1500 N s/m was set for the constant damping, and the experiment shows no energy given back at the shipped accelerations). A config without the key, as every one written before, keeps the constant σ₁, so that its results stay. Switching it on moved the verdicts of the 20 configs with LuGre guides by up to 2.5 % in torques, currents and temperatures, and passed or failed none that did not before (single axis: settling 20.76 → 19.18 µm, motor-thermal 1.812 → 1.808 K; T-gantry: motor-s1 0.1690 → 0.1684 N m, gearbox-peak 2.207 → 2.193 N m); more where the constant σ₁ had damped a ringing while sliding: the stepper axis's settling 10.86 → 3.88 µm, its motor-peak 0.436 → 0.474 and stepper-synchronism 0.422 → 0.467 rad, the linear delta's settling 73.5 → 63.3 µm, and the T-gantry's small braking-resistor powers (motor A's peak 4.67 → 1.21 W). Test: `the_bristle_damping_fades_so_that_a_breakaway_gives_no_energy_back` (1500 / e = 551.82 N s/m at v_d; the breakaway at 1e4 m/s² gives back 5.7 mJ with a constant σ₁ and nothing with the fade). The T-gantry's SciPy reference (`reference/scipy_reference.py`) follows the switch. A `stiction_n` below `coulomb_n` counts as `coulomb_n` (F_s = max(F_s, F_c)): breaking away never takes less than sliding. That matters where the uncertainty bounds of the two overlap, as for the X guide in `exct-30.toml`. With `effects.temperature`, F_c, F_s and b are multiplied by `temperature.friction_scale`.

**Load dependence** (`effects.load_dependent_friction`). The factor λ scales the Coulomb and stiction levels with the guide load:

```text
λ = (preload + |load|) / (preload + |nominal load|)
```

The nominal load is the load the levels were given for. What the load is, per machine:

| Guide | Load | Nominal load |
| --- | --- | --- |
| Single axis | m · g · cos(incline), m with the payload if attached | carriage alone |
| T-gantry X | (carriage + Z axis + payload) · g + \|tilt\| | (carriage + Z axis) · g |
| T-gantry Z | \|side\| + \|tilt\| | 0 |

The bristle state settles at the rate σ₀ |v| / (λ g(v)). Stiff bristles on a light contact at speed take that beyond what the integrator follows (1e6 N/m, 12 N, 2.5 m/s: 2.1e5 1/s, against 1.8e5 1/s for RK4 at the default step), and the friction force then grew without bound. Above 1e5 1/s the bristles therefore settle at 1e5 1/s, with their force scaled by 1e5 / rate so that sliding still takes the level. No shipped config reaches that with its own values; the EXCT-30's bounds do, with the X guide's Coulomb level low and its bristle stiffness high together.

with, on the T-gantry, side = m_z · a_x and tilt = 2 · side · (z_com_drop − z) / guide_spacing. The viscous term does not scale.

**Simplification.** a_x here is not the true acceleration. It is the X acceleration that the commanded motor torques would give a loss-free rigid machine at the pose, over the rigid model's mass matrix (`commanded_ax` in the T-gantry crate):

```text
F_x = i (τ_A + τ_B) / r          F_z = i (τ_A − τ_B) / r − W_z
a_x = (F_x · M_z − M_xz · F_z) / (M_x · M_z − M_xz²)
```

M_x the masses X moves (carriage, Z axis, payload, the motors' and idlers' equivalent masses, the cable chain, the belt runs), M_z those Z moves, M_xz the belt runs' coupling of X and Z. The Z axis's weight is in F_z as the rigid model has it (M a = F + gravity): without it the torque that holds the Z axis up would, through the coupling, count as X acceleration. The true acceleration would make friction depend on itself, and its absolute value would turn every belt vibration into extra friction. The same loads are what the signals `axis.<id>.guide_load` report.

**Feedforward and planner.** The friction feedforward (`Lugre::planned`, see [fine interpolation and precontrol](#fine-interpolation-and-precontrol)) bends a bristle by the planned travel and takes its force, g(v) + b · v once it slides, at the load at rest. The time-optimal planner takes each guide's Coulomb and viscous part as c + b v at the motors (`Machine::rigid_friction`) and its Stribeck rise apart, per guide (`Machine::rigid_friction_rise`): λ (F_s − F_c) · exp(−(v_p / v_s,p)²) at the path speed v_p, with v_s,p the guide's Stribeck speed over its axis's rate along the path, so that the planner holds room for the most it takes at the speeds up to v_p. The machine files give it ([path planners](#as-fast-as-the-motors-allow---time-optimal)).

## Motor shaft: friction, ripple, cogging

Source: `ShaftFriction`, `Ripple` in [`mech.rs`](../crates/sim-components/src/mech.rs).

```text
g(ω)    = s_seal · (T_c + (T_s − T_c) · exp(−(ω / ω_st)²))            sliding level, from breakaway to Coulomb
τ_shaft = g(ω) · tanh(ω / ω_s) + b · ω + T_0(ω, ν)                     friction opposing the speed
τ_out   = τ · (1 + ρ · sin(n_r · φ)) + T_cog · sin(n_c · φ)           torque at the shaft for a torque τ from the current
```

T_c `friction_coulomb_nm`, b `friction_viscous_nm_s_rad`, ω_s `friction_smoothing_rad_s`; ρ `ripple_fraction`, n_r `ripple_order`, T_cog `cogging_nm`, n_c `cogging_order`. The Coulomb step is smoothed with tanh so that a shaft at rest sees no chattering torque. Ripple and cogging are one harmonic each.

- **Breakaway** (`effects.motor_stiction`). The level falls from the breakaway torque T_s `friction_breakaway_nm` at rest to T_c along a Stribeck curve over ω_st `friction_stribeck_rad_s`. A breakaway below T_c counts as T_c, as for the guides; off, T_s = T_c. With the tanh smoothing the shaft holds up to T_s near rest as a steep viscous slope, not as a stuck state: a drive that pushes below T_s creeps at a fraction of ω_s.
- **The gearbox's no-load torque** T_0 (`effects.gearbox_drag`, see [gearbox](#gearbox)) acts on the shaft too: the motor turns the gearbox's input.
- **Seals over temperature** (`effects.thermal_feedback`). On a geared motor the shaft's seal is the gearbox's input seal and runs in its lubricant: s_seal = (ν / ν_ref)^m with m `thermal_feedback.seal_viscosity_exponent` and ν the gearbox's lubricant at its temperature (see [temperature feedback](#temperature-feedback)); 1 without the feedback.

Assumptions: the tanh smoothing stands for the bristles of a friction state (no presliding displacement, no dwell-time growth of the breakaway); the seal exponent is an estimate (0.33, bounds 0 to 0.5): no seal maker's curve of breakaway over temperature was read.

## Slide: presliding friction

Source: `ShaftFriction::presliding_force`, `torque_at`, `commit` in [`mech.rs`](../crates/sim-components/src/mech.rs); read by `RotaryJoint::linear_from_config` in [`joint.rs`](../crates/sim-components/src/joint.rs), committed by `JointMachine::after_step` in [`chain.rs`](../crates/sim-components/src/chain.rs).

The joint kit's slides (screw, rack and linear motor axis, the SCARA's quill) smooth their guides' Coulomb step with tanh, as the motor shafts do. A load below the level then makes the carriage creep at v_s · atanh(F / g) (0.49 mm/s for a fifth of the level at v_s = 2 mm/s), and a drive at rest holds no force against it: its integrator unwinds as the carriage creeps. With `effects.slide_presliding` the level is a state of its own, Dahl's law over the travel x:

```text
g(v)   = F_c + (F_s − F_c) · exp(−(v / v_st)²)                      level, from breakaway to Coulomb
z(x)   = s g − (s g − z0) · exp(−σ |x − x0| / g)                     from the anchor [x0, z0], s = sign(x − x0)
F_f    = z(x) + b v                                                  friction opposing the motion
```

F_c is the Coulomb level of `[slide]` with the nut's preload drag (screw) or the attraction friction (linear motor), F_s `friction_breakaway_n` plus the same, v_st `friction_stribeck_m_s`, σ `presliding_stiffness_n_m`, b the viscous friction. After each base step the anchor moves to where the step ended, [x, z(x)] (`Machine::after_step`; `Machine::memory` carries it, so a snapshot restores it). Sliding one way the force goes to ±g within a few g / σ; at rest it stays where it is, however long, since the travel and not the time moves it; at a reversal it turns over a presliding travel, through zero after g ln 2 / σ from a sliding level. Before the first step it is 0. Off, the friction is the smoothed step as before, to the bit.

Assumptions and shortcuts: Dahl's law closes no small loop, so a carriage that rings on its screw while a load pulls it moves on a little with each swing until the ringing has died (12 µm on the screw axis inclined by 5° with its drive disabled, `a_presliding_slide_holds_its_load_without_creeping`); no damping of the bristles (LuGre's σ₁), no dwell-time growth of the breakaway; the level is evaluated at the speed within the step; the motor shaft's own friction stays smoothed. A reload (`Sim::reconfigure`) starts the state again from 0.

## Slide: friction of the lubricant's film

Source: `ShaftFriction::viscous_at` in [`mech.rs`](../crates/sim-components/src/mech.rs); read by `RotaryJoint::linear_from_config` in [`joint.rs`](../crates/sim-components/src/joint.rs).

Rolling elements running in oil or grease drag with (ν n)^(2/3) (Palmgren's speed-dependent moment; SKF's present model has the power 0.6), so the curve of a guide, a nut or a bearing flattens where a viscous friction keeps rising. With `effects.film_friction` the slides of the joint kit follow it:

```text
F_v(v) = c v_f (|v| / v_f)^(2/3) sign(v)
```

c is `slide.friction_viscous_n_s_m`, v_f `slide.friction_film_speed_m_s`: at v_f both laws give the same force, below it the film drags more, above it less. Off, F_v = c v as before, to the bit.

Assumptions: the exponent is the fully flooded one; a grease that starves at high speed drags less, and a warm one too (no temperature acts on the slides' friction). Read off a maker's curves as a check of the exponent: the no-load torque of Harmonic Drive's component sets between 500 and 3500 r/min goes with the speed to the power 0.67 to 0.70 at −10 °C, 0.50 to 0.60 at 20 °C and 0.39 to 0.51 at 40 °C (`catalog/tools/harmonicdrive_no_load_readings.csv`). On the measured ball screw the law is no clear gain (docs/validation.md, "Against measured data"), so its config leaves it off.

## Tooth meshing

Source: `ToothMesh` in [`mech.rs`](../crates/sim-components/src/mech.rs).

A force along the belt at each driven pulley, periodic in the belt travel:

```text
F_mesh = F_t · sin(2π · travel / pitch)
```

F_t `belt.tooth_force_n` (0 with `effects.tooth_meshing` off), pitch `belt.tooth_pitch_m`. It acts on the pulley as the torque r · F_mesh(r · angle).

## Gearbox

Source: `Gearbox` in [`mech.rs`](../crates/sim-components/src/mech.rs).

Between motor shaft (angle φ) and pulley (angle θ). Stiffness, damping and backlash are at the output side.

```text
twist    = φ / i − θ
e        = max(|twist| − β/2, 0)                       twist beyond the dead zone; β = backlash_rad
ẇ        = dφ/dt / i − dθ/dt                           the twist's rate
τ        = sign(twist) · f(e) + z(x) + c_g · ẇ         while e > 0, else 0; z the hysteresis (below), x = sign(twist) · e
τ_out    = τ · η^t                    t = tanh(τ · ω_out / 0.5 W) ≥ 0, driving
τ_out    = τ · (η · r_b)^t            t < 0, driven back (η · r_b at most 1)
τ_rotor  = τ / i                                       reaction on the motor shaft
```

r_b (`Gearbox::back_ratio`) is the efficiency driven back over the one driving: 1 for a gear that loses alike both ways, so that the load driving back gets τ / η; a screw sets it from its lead angle ([screws and worms](#screws-and-worms-driven-back)). Without play (no backlash and no lost-motion band) the flanks touch at zero twist too, where the hysteresis holds.

The spring f(e), as gearbox makers measure the torsional characteristic with the input locked:

```text
f(e) = K1 · e² / (2 b)                                 e < b: the lost-motion band, the flanks come into full contact
f(e) = F(e − b/2)                                      beyond it
F(x) = K1 · x                                          x ≤ T1 / K1
F(x) = T1 + K2 · (x − T1 / K1)                         up to T2
F(x) = T2 + K3 · (x − T1 / K1 − (T2 − T1) / K2)        beyond
```

**The band behind a converter.** Behind a screw, rack or drum (`Converter::apply_back` in [`transmission.rs`](../crates/sim-components/src/transmission.rs)) the converter's spring (compliance c, in m/N) is in series with the flanks, and over the band the flanks stiffen while the converter's spring does not (`Gearbox::band_compliance`). With the flanks' own stiffness k_f = K1 / (1 − c K1) and T_b = k_f b / 2 the torque at which they leave the band:

```text
e = sqrt(2 b T / k_f) + c T                              T < T_b: in the band, a quadratic in sqrt(T)
e = b/2 + T / K1  (and the segments above)               beyond it; 1 / K1 = 1 / k_f + c
```

The band itself is the gearbox's angle times the lever; the line beyond the band keeps its offset b/2. The hysteresis's friction is scaled so that its loop is as wide at the joint as the gear's, 2 · lever · T_h / K1, and its reversal stiffness becomes series(K1 + σ) − series(K1). Without the converter c = 0 and f(e) = K1 e² / (2 b) as above. Test: `the_gear_behind_a_converter_is_in_series_with_its_spring_over_the_band_and_the_hysteresis` (transmission.rs).

b `lost_motion_band_rad` and T_h = K1 · w / 2 with w `hysteresis_rad` (`effects.gearbox_lost_motion`, else both 0); T1, T2, K2, K3 `stiffness_t1_nm`, `stiffness_t2_nm`, `stiffness_k2_nm_rad`, `stiffness_k3_nm_rad` (`effects.gearbox_stiffness_curve`, else T1 = T2 = ∞: one stiffness K1 = `stiffness_nm_rad`). The twist at a torque T is then Harmonic Drive's T / K1, T1 / K1 + (T − T1) / K2 or T1 / K1 + (T2 − T1) / K2 + (T − T2) / K3 (plus b/2 past the band). T_h is a friction in the flanks and bearings: loading and unloading run on curves apart by 2 T_h / K1 = w in angle, Harmonic Drive's "hysteresis loss" (1 arcmin for sizes 25 and 32 at ratio 50 and up). It is a state, Dahl's friction model on the contact twist x (the twist beyond the backlash, signed), in parallel with the spring:

```text
dz/dx = σ · (1 − sign(ẋ) · z / T_h)        |z| < T_h, σ = gearbox.hysteresis_stiffness_factor · K1 (1 where the key is absent)
τ     = f(e) · sign(twist) + c · ẋ + z
```

Each gearbox keeps the anchor (x₀, z₀) where the last base step ended (`Gearbox::commit` from every machine's `after_step`); within a step z = s T_h − (s T_h − z₀) exp(−σ |x − x₀| / T_h), s the sign of x − x₀, which is Dahl's law solved exactly for a twist that runs one way. Loaded far one way z reaches ±T_h and the loop is w wide at zero torque; at rest the gear holds the z it stopped with; at the small amplitudes of a frequency response z is a spring of σ beside K1 (the gear is K1 + σ stiff there, not locked). The energy is the spring's plus z² / (2σ), the hysteresis takes s · ẋ · z² / T_h, so the energy balance holds with all of it. Tests: `the_hysteresis_loop_is_as_wide_as_given_and_holds_its_torque_at_rest` (T_h = 1.4545 N m on K1 = σ = 1e4 N m/rad: zero torque at ±1.4545e-4 rad after loading to ±0.01 rad, −1.4545 N m held at zero twist, z = T_h (1 − 1/e) = 0.919419 N m at x = T_h / σ, 0.290592 W lost at 0.5 rad/s either way), `a_gear_with_hysteresis_answers_small_signals_as_its_stiffness` (1e-7 rad at 100 Hz: (K1 + σ) in phase within 1 %, almost nothing in quadrature; the old rate-switched friction gave 45 times the spring's torque in quadrature).

No-load running torque (`GearDrag`, `effects.gearbox_drag`), at the input, added to the motor shaft's friction:

```text
T_0(ω, ν)    = T_0,ref · (ν / ν_ref · |ω| / ω_ref)^(2/3) · sign(ω)
η_teeth      = 1 / (1 / η − i · T_0,ref / T_η)                at most 1
η(T2, ω, ν)  = T2 / (i · (T2 / (i · η_teeth) + T_0(ω, ν)))    the gearbox's efficiency map
```

T_0,ref `no_load_torque_nm` at ω_ref `no_load_speed_rpm` and 20 °C (`thermal_feedback.reference_c`), as makers quote it (Neugart: "average idle torque"; WITTENSTEIN: T012 "at n1 = 3000 rpm and 20 °C gearbox temperature"; Harmonic Drive: charts over speed and temperature). The exponent 2/3 is Palmgren's law for the drag of rolling bearings in oil, M0 ∝ (ν n)^(2/3) (SKF's rolling bearing catalogue), which carries both speed and viscosity. Harmonic Drive's chart of a size 32 gear at 2000 r/min falls from about 50 to 27 N cm from 20 to 40 °C, a factor 0.54; the law with B = 4000 K gives 0.56. With the drag the configured efficiency η (`gearbox.efficiency`) holds at the output torque T_η `efficiency_torque_nm` at ω_ref and 20 °C: the teeth's own efficiency η_teeth is what is left of it. Below T_η, at speed and in the cold the drag takes a larger share, so the efficiency falls, as the makers' charts show (Siemens' gearbox manual: in the partial load range, especially cold, the efficiency is always lower). This one map serves planetary, strain wave and worm gears; its points are tested in `the_efficiency_map_falls_at_part_load_slow_speed_and_in_the_cold_as_calculated`. With the drag on, [temperature feedback](#temperature-feedback) takes the viscous share of the efficiency as 0: the drag is that share.

- **Stiffness and backlash.** Inside the dead zone nothing is transmitted. With `effects.gearbox_backlash` off, β = 0.
- **Flanks cannot pull.** With backlash on, if the damping term would reverse the torque while the flanks separate (τ · engaged < 0), the torque is zero. With backlash off the connection is a plain spring-damper and can pull, as a coupling does.
- **Efficiency.** The loss is on the output torque. When the gearbox drives the load (power positive) the output gets τ · η; when the load drives back it gets τ / (η · r_b), τ / η for a gear that loses alike both ways. The exponent fades with tanh below 0.5 W of transmitted power, so a gearbox at rest has no torque step. Near zero power that fade is a damper of up to τ² |ln η| / 0.5 W on the output's speed; held at a large torque it is stiffer than a sub-step h resolves on the inertia J the gear drives there, so the simulation cuts that base step's sub-steps into ⌈c h / (κ J)⌉, κ = 1 (0.5 gives the same holds to 1e-11 at twice the cuts, 2 holds a lift on a compliant base 3 N off), at most 256 (`Machine::substeps_wanted`, from the step's start, for a gear within 40 widths of zero power; the joint machines and the scissor file tell it): the model is the same and the results converge to it. A lift held at 27 kN against a ceiling: 28 225.43 N (28 242.9 N at the plain 4 sub-steps, 28 225.43 N at 64), budget 4.2e-8 of the supply (2.3e-4 before); on a compliant base 5.3e-8 (1.9e-4); a six-leg platform at 52.95 kN against a slab, the 64-sub-step run's force to 2e-7 (53.4 kN at the plain 4), budget 2.7e-7, its 1.5 s hold 187 s instead of 40 s. No default cycle reaches it. With `effects.gearbox_efficiency` off, η = 1.
- **Mesh friction** (`effects.gearbox_mesh_friction`, in place of the faded factor). The efficiency's loss is a friction in the mesh, at the output against the housing, in proportion to the torque the gear passes and against the output's motion at any speed, and it sticks at rest:

  ```text
  τ_s     = sign(twist) · f(e) + z                          what the spring and hysteresis pass (the damping left out)
  μ       = 1 − η                                           η the teeth's efficiency (with the drag: η_teeth)
  μ_b     = μ                    for r_b = 1;    μ_b = max(0, 1 / (η · r_b) − 1)   for a gear with its own back efficiency
  F       = clamp(σ_m · (θ − a), lower, upper)              [−μ_b |τ_s|, μ |τ_s|] for τ_s ≥ 0, [−μ |τ_s|, μ_b |τ_s|] below
  τ_out   = τ − F
  a      ← θ − F / σ_m                                       at each step's end (`Gearbox::commit`)
  ```

  σ_m is `gearbox.mesh_stiffness_factor` times K1 (1 where the key is absent), a the anchor where the last step ended. Sliding forward the output gets τ_s (1 − μ) = η τ_s, as with the efficiency; driven back it takes τ_s (1 + μ), so the back-driving efficiency follows as 1 / (1 + μ) = 1 / (2 − η): 0.833 at η = 0.8, where the faded factor gives η either way. A gear with r_b ≠ 1 (a screw's or worm's lead angle) is driven back at exactly η r_b, as the faded factor has it (`the_mesh_friction_is_bounded_by_the_back_efficiency_when_driven_back`). At rest a gear holding a load L stands while τ_s lies between L / (2 − η) and L / η: it holds anything in between, and breaks away lifting at L / (i η) at the motor and lowering at L / (i (2 − η)) (`a_held_gear_stands_inside_its_friction_band_and_breaks_away_at_its_ends`). Around zero load the friction μ K |x| takes, from one turning point A₁ to the next, μ K (A₁² + A₂²) / 2 of the spring's K (A₁² − A₂²) / 2: the friction law alone keeps (1 − μ) / (1 + μ) of the amplitude a cycle, ζ = ln((1 + μ) / (1 − μ)) / 2π = 6.45 % at η = 0.8 (`a_ring_around_zero_load_decays_by_the_hand_calculated_damping`, with a stiff bristle). With the bristle of K1 the friction first turns round by sticking on 2 K, from the bound at A to the other at x₁ = A (1 − μ) / (1 + μ), then slides on K (1 − μ) and K (1 + μ): A₂² / A² = ((1 + μ²)(1 − r²) + (1 − μ) r²) / (1 + μ) with r = (1 − μ) / (1 + μ), 7/9 a half cycle at η = 0.8, so a cycle keeps 7/9 and ζ = ln(9/7) / 2π = 4.0 % (`the_shipped_bristle_rings_down_by_its_hand_calculated_ratio`), where the faded factor leaves a small ring (below its 0.5 W) about 1 %. With the no-load running torque (`effects.gearbox_drag`) the two make the efficiency map above: the catalogue's η at its rated point, less at part load (`mesh_friction_and_drag_give_the_catalogue_efficiency_and_less_at_part_load`: 0.9 at 50 N m, 0.774527 at 5 N m). The friction's power F ω is booked as its loss, where the gearbox's loss goes (its loss row, `part_heating`, `thermal_feedback`, which sets η and so μ); the bristle's store F² / (2 σ_m), at most (μ τ)² / (2 σ_m) (4e-7 J on the planar cable robot's winches), is counted with it and not in `Gearbox::energy`. Booking the store's rate instead, sticking or sliding as decided at a step's end, missed 1.80 J of the planar cable robot's 38.17 J: within a step the anchor stands and the friction slides at its bound throughout, also where the ends said it sticks. Shortcuts: σ_m is K1 unless the factor is set, as the hysteresis's Dahl stiffness (presliding takes μ of the twist). The energy budget does not choose it: with the friction booked as its whole power the belt axes, whose light pulleys stick to the housing first, close their passes at K1, 3 K1 and 10 K1 alike (the single axis under 1e-6 of its pass unaccounted, the T-gantry 4e-6, as with the friction off; gearbox loss per pass 3.04659 J on the single axis at all three, 8.70004, 8.70027 and 8.70029 J on the T-gantry, against 3.04944 and 8.82445 J with the friction off); the 1.4 and 2.0 % they missed at 10 K1 were the earlier bookkeeping's. It is off on the belt machines as shipped, and on in the arms, cable robots and mover. Behind a screw, rack or drum (`Converter::apply_to`) σ_m is capped where the bristle on the lighter of the rotor's inertia seen at the load and the output's own would settle faster than a quarter of the bristle rate limit (2e8 N/m for the cable robots' 0.32 kg drums; no shipped gear reaches it); before a gearbox's first step and in a machine that does not commit its gearboxes after each step (the four-arm delta's arms, the gearboxes of a rigid model) the faded factor stays; the rigid models' gearboxes keep it.
- **At rest** under an output torque the twist is τ / k_g + β/2 on the matching side; without one it is 0, the middle of the backlash (`Gearbox::static_twist`).

Assumptions: the hysteresis's stiffness at a reversal σ is K1 where `gearbox.hysteresis_stiffness_factor` is absent, as in every shipped file (no maker publishes the loop's shape at a reversal), so the D3 and D2 gearboxes (half an arcmin) are twice as stiff at small amplitudes: the D3's velocity loop crosses over at 305 Hz with it and 259 Hz without (the old rate-switched friction locked it at 19 Hz). Inside one base step a twist that turns back follows the curve from the step's start, not Dahl's reversal (the steps are 62.5 µs). The machine's state vector does not carry z: a state set from outside (a crash's stop, `adopt_state`) keeps the gearbox's anchor from before. The lost-motion band is in the gearbox's angle; behind a screw or rack its stretch by the converter's spring is left out. The drag acts on the motor shaft with its friction, but its loss is the gearbox's (`ShaftFriction::drag_power`): it is in the gearbox's loss row and with `part_heating` it warms the gearbox (`the_gearbox_drag_warms_the_gearbox_to_its_resistance_times_the_drag_power`: the single axis cruising at 250 rad/s at the motor, 0.107342 N m of drag, 26.8355 W, 53.671 K at 2 K/W). A worm's tooth efficiency does not fall with sliding speed. The tooth efficiency is at most 1: where the catalogue's no-load torque at its reference speed is more than its whole loss (the SP+ 100: 0.93 N m at 3000 r/min, where 6 % of 259 N m at ratio 20 is 0.78 N m), the gearbox reaches 93.3 % instead of 94 % at T2N and 20 °C. The gearbox's own inertia (`gearbox.inertia_at_input_kgm2`) turns with the rotor: J_rotor in the equations is `motor.rotor_inertia_kgm2` plus it.

### Screws and worms driven back

Source: `BallScrew`, `WormGear`, `Converter::apply_back` in [`transmission.rs`](../crates/sim-components/src/transmission.rs); [`sim-netlist/src/worm.rs`](../crates/sim-netlist/src/worm.rs).

A thread of lead angle β (γ for a worm) and friction angle ρ loses differently driving and driven back. The gearbox carries the difference as its back ratio r_b = η_back / η (above): a converter applied behind it multiplies the gearbox's efficiency by its own η and r_b by η_back / η (`Converter::apply_back`, with `effects.gearbox_efficiency`).

```text
ball screw (THK), tan β = lead / (π d):   η      = (1 − μ tan β) / (1 + μ / tan β)      driving the nut
                                           η_back = (1 − μ / tan β) / (1 + μ tan β)      the load driving the screw
worm, ρ' = atan(μ / cos α_n):              η      = tan γ / tan(γ + ρ')                  the worm driving
                                           η_back = tan(γ − ρ') / tan γ                  the wheel driving
```

- **Screw** (`effects.screw_lead_efficiency`; a config without the switch has it off). μ is `screw.friction_coefficient`, d `screw.nominal_diameter_m`; the two efficiencies replace `screw.efficiency`, which is a catalogue's lumped figure (the nut's preload drags apart). Off, both are `screw.efficiency`. A screw whose η_back is 0 or less (tan β ≤ μ) locks itself and is refused. Test: `the_screw_driven_back_loses_by_thks_back_efficiency_and_a_locking_one_is_refused` (μ = 0.003, tan β = 0.318310: 0.9896302 back against 0.9897172 driving).
- **Worm in the joint kit's rotary table** (`table.gear = "worm"`, `[worm]` `lead_angle_deg`, `friction_coefficient`, `pressure_angle_deg`, both angles below 45°): the gearbox gets η and r_b = η_back / η. A worm with η_back ≤ 0 is refused. Test: `a_worm_gear_has_the_hand_calculated_efficiencies` (γ = 5°, μ = 0.05, α_n = 20°: η_back = 0.38997; at 2° below 0).
- **Worm stage in a machine file** (`machine.worm`, counted with `effects.gearbox_efficiency`; the motor's gearbox then keeps only what a screw or rack behind it loses). A worm that turns back multiplies the gearbox's output torque by η^t driving and η_back^t driven back, t = tanh(τ ω / 0.5 W) as the gearbox's fade (`worm::factors`). With `effects.thermal_feedback` both efficiencies warm by the gearbox's law, 1 − η → (1 − η) f, forward at least 0.01; a locking worm stays locked.
- **Self-locking worm** (η_back ≤ 0, machine files only). Coulomb's law at the mesh without a fade. With o the torque the wheel takes and s the sign of the speed, the mesh drags

  ```text
  D = (1 / η − 1) · s o            on the driving flank, s o > 0
  D = (1 − η_back) · (−s o)        on the overhauling flank, s o < 0
  ```

  so D ω ≥ 0 always: driven back the motor has to push, by −η_back of the load's torque over i. Elastic model (`worm_drag`): the drag acts on the rotor, at the levels the gear spring's torque gives (`worm::levels`), never along the motion; where the level would stop the rotor within `STICK_TIME_S` (1 ms) it takes the rotor's speed out over that time, so at rest it holds anything between the two levels: a locking worm holds its load with no motor torque. Rigid model (`rigid_locking`): o is an unknown beside the accelerations; the overhauling flank takes its load from the torque the wheel holds at rest (`overhauling_drag`), since a heavy wheel on that flank has no unique rigid solution (Painlevé's paradox); below a wheel speed of `STICK_SPEED` (1e-3 rad/s) it sticks, decelerating at −v / `STICK_TIME_S`.

### The bearing that takes a screw's thrust

With its ratings in `[screw]` (`parts.screw_bearing`; `transmission::ThrustBearing`) the double direction angular contact bearing is judged beside the nut. Its two ball sets share the axial force F as the nut's halves do, point contacts against each other with the preload P: the loaded one P · (1 + F / (2√2 P))^1.5, the other F less, and F alone from 2√2 P on, where the other set goes loose (SKF gives 2.8 P). The preload is the whole one; the nut's falls to 0.6 of it (ISO 3408-5). Each set's life is ISO 281's (C / P_i)³ · 10⁶ turns with P_i its axial load, the two combined as the nut's halves (`screw-bearing-life`); the more loaded one's highest load stands against C0 / `static_safety_factor` (`screw-bearing-static`), the screw's speed against the bearing's (`screw-bearing-speed`).

### Screw stiffness along the stroke

Source: `BallScrew::travel`, `TravelCompliance`, `Gearbox::at`, `Gearbox::travel_force` in [`transmission.rs`](../crates/sim-components/src/transmission.rs) and [`mech.rs`](../crates/sim-components/src/mech.rs).

A ball screw's axial stiffness is the shaft between the fixed bearing and the nut in series with the nut and the support bearings (THK, Hiwin):

```text
1 / K_screw(a) = c_shaft(a) + 1 / K_nut + 1 / K_bearing
c_shaft(a)     = a / (E A)                    fixed-free, fixed-supported, supported-supported (one end holds it axially)
               = a (L − a) / (E A L)          fixed-fixed
a              = |s − q_b|                    clamped to [L/1000, L]
```

with A the root section, E = 2.06e11 Pa, q the joint's travel and q_b `screw.fixed_bearing_at_m`, the travel at which the fixed bearing stands. Without `effects.screw_stiffness_with_position` (off where absent; on in the shipped configs with a screw and the machine files, off in the measured screw's dataset, whose fit was made with the far end's) the gearbox gets K_screw at the softest place for the whole stroke (`BallScrew::softest_position`: a = L, or L/2 fixed-fixed). With it the gearbox is still built there, and with the nut at s its springs K1, K2, K3 are each in series with dc = c_shaft(a) − c_shaft(softest), and the band's series spring is c + dc (`Gearbox::at`; the flanks' own k_f stays).

**The transmission error** (`effects.transmission_error`, off; `mech::TransmissionError`). Pitch errors, eccentric gears and the meshing of the teeth put the unloaded output off the rotor's angle over the ratio, by the same amount each time the gears stand in the same place:

```text
φ_out = s + e(s)        s = θ / i
e(s)  = Σ A_k sin(n_k s + p_k)
```

with n_k `gearbox.transmission_error_orders` (per turn of the output), A_k `transmission_error_amplitudes_rad` and p_k `transmission_error_phases_deg`; Σ n_k A_k has to stay below 1, or the output would turn back. The gearbox's spring, play and hysteresis act on φ_out less the joint, and the flanks' torque T comes back on the rotor as T (1 + e′(s)) / i: the ratio of the moment, so that T φ̇_out at the output is the rotor's power and the error does no work of its own. A rack, screw or drum behind the gearbox takes the error along as a travel, A_k r over n_k / r. The error is a function of the place alone. Measured on a rack drive, the slow run between the flanks predicts the runs at 0.3 m/s to 1.3 µm RMS; on a cycloidal gearbox size and phase keep over direction, speed and temperature, but not under load ([against measured data](validation.md#against-measured-data)), which the model leaves out.

**The hysteresis along the stroke.** The hysteresis (`gearbox.hysteresis_rad`, its Dahl stiffness `gearbox.hysteresis_stiffness_factor` times K1) is a friction across the gear's own flanks, so it acts on the gear's own twist, which the spring's force tells (F / K_g), not on the twist x through gear and screw, which grows with the shaft at the same force. `Converter::apply_back` reduces it to x at the softest place: a friction T_h K1 l / K_g at the joint, a loop 2 T_h / K1 wide in x, σ′ = series(K1 + σ) − K1. With the nut at s its state lives on y = r x, r = K1(s) / K1 (K1 x at the softest place and K1(s) x are the same force), with the softest place's T_h and σ; in x that is r T_h, r² σ and the anchor (y₀ / r, r z₀) (`Gearbox::at`, `commit`). The anchor's twist stays y₀ with r beside it (`Gearbox::twist_scale`): the branch compares x r with y₀, the product `commit` stored, so that at the anchor it is not rounding's, and there it goes by the gear's own twist's rate y′ / r = x′ + x (r′ / r) s′, which a nut travelling at a standing twist turns alone. The friction follows K1 as the build has it, the loop keeps its width in x, and a load carried along the stroke leaves the state where it was: on the twist x with the far end's values a constant force wound it up, the twist changing by F dc (1 − e^{-2} = 0.865 of the friction at the far end slid back to 0.131 at a place 4/3 as stiff, against the 1.153 it holds there now). The reversal stiffness r² σ′ is the softest place's series value, elsewhere off from series(K1 + σ) − K1(s) by second order in σ / K1 (both the gear's own estimate: no maker publishes the loop's shape at a reversal). The store z² / (2σ′) is the softest place's in y; the place moves y by x r′(s) against the friction z / r, work the rotor does: the rotor feels z x r′ / r per unit of s (r′ / r = −K1(s) c′(s)) and `loss_power` books the store's change along y as stored (`Gearbox::hysteresis_place`), so what is lost is z (z / T_h) y′ / r and nothing less than 0. No shipped config has a hysteresis behind a screw whose stiffness follows the nut (`effects.gearbox_lost_motion` off or `hysteresis_rad` 0 there), so no shipped figure moves.

The mesh friction's bristle (`gearbox.mesh_stiffness_factor` times K1) is a stiffness of the gear's own flanks, as the hysteresis's Dahl stiffness is, and since 21 November 2026 follows K1 along the stroke as that does: σ_m r with the nut at s (`Gearbox::at`), and `commit` leaves its anchor by the bristle there (`the_mesh_bristle_behind_a_screw_follows_the_nut`: pulled back by 1.5e-6 m after sliding, 0.186667 N where the far end's anchor read 0.315556). Its bound μ |held| follows the nut through the spring's force. Its store F² / (2σ_m) stays out of the budget (`loss_power`: the friction's whole power F w is booked as lost; booked as a rate the store missed 1.80 J of 38.17 J on a carriage hung in cables, the stick or slide of a step not known at its end), at most (μ |held|)² / (2σ_m) per gear. A budget run with the joint kit's mesh friction on (screw axis, SCARA; their screws follow the nut): unaccounted −8.97e-6 J before, −8.80e-6 J after of 215.3 J on the screw axis's cycle, −1.73e-7 and −1.78e-7 J of 89.5 J on the SCARA's; their gearbox losses the same to 1e-6 (the SCARA's screw 0.8233404 to 0.8233412 J), the bristle being a factor no maker publishes whose tenth to ten times leave them the same.

**The damper along the stroke.** `screw.axial_damping_ratio` ζ is the damping ratio of the mass m behind the nut on the screw's own axial spring K_screw, wherever the nut is: c_c = 2ζ √(K_screw(a) m). That is the ratio a loss factor η = 2ζ of the screw (nut, bearings, the shaft's material) gives at that mode as well, η K / ω with ω = √(K / m), so a structural loss and a viscous damper held at its ratio agree; a dashpot c held constant would let the ratio fall as √(K_far / K) where the screw is stiffer. With the nut at s, c_c = c_c(softest) √(K_screw(a) / K_screw(softest)), and the gear's damper and the screw's in series are laid out anew for K_screw(a) (`TravelCompliance::dampers`, with the formulas of `Converter::apply_back`, `mech::series_dampers`): the damper b, the Maxwell arm's K_m and τ. An arm the build folded into the damper (τ under 10 µs at the softest place) stays folded, its K_m τ at the place. The arm's store K_m (x − u)² / 2 changes with s at a fixed state u like the spring's, by (x − u)² K_m′(s) / 2: the rotor feels it and `loss_power` books it as stored (`Gearbox::arm_place`), so the dampers' own power is what is lost. The wafer handler's column (the coupling's damper in series) rings with 0.0421, 0.0410, 0.0404 at the nut 0.1, 0.2, 0.3 m from the bearing and 0.0401 at the far end; with the far end's dampers held it was 0.0293, 0.0333, 0.0368.

**Where the nut is, and its energy.** The nut sits on the shaft's point the rotor has turned to it, s = φ / i (the joint's travel q plus the twist): the shaft between the bearing and the nut is the material the rotor has turned in, so its length follows the rotor, not the load. With the spring's torque T and the twist e held, its energy changes with s by ∂V/∂s = −T² c′(s) / 2 (its complementary energy holds c T² / 2 of the converter's compliance, for any curve of the gear's in series). So the nut passes the shaft's force T alone, as a free body of the nut has it, and the rotor's reaction is (T − T² c′ / 2) / i (`Gearbox::travel_force`): turning new shaft into the loaded length takes or gives that energy. The term is booked in `loss_power` as stored, not lost. At rest the spring carries the load F, twisted as at s = q plus the twist (`static_twist_at`), and the rotor holds F − F² c′ / 2 (`Gearbox::held_at`): the wafer handler's column (110 N) by 2e-4 N less, 1.9e-6 of its weight.

The modes, the equilibrium and the planner's train (`RotaryJoint::train_at`, `Machine::trains` of `chain.rs`, the wafer handler and the machine files) take the stiffness at the pose (`chain.rs`, the wafer handler, the parallel SCARA's stroke, the machine files' drives). The pose tolerance of `chain.rs` (`rest_sag`) takes the twist at the nut at each of its poses (`static_twist_at`); the wafer handler's and the parallel SCARA's (their own `rest_sag`, an allowance with no pose) take the screw where it is softest on the stroke (`Gearbox::softest`: an end of the travel, or the shaft's middle where both ends are held and the travel reaches it), not the shaft's far end beyond the stroke (`the_rest_sag_takes_the_screw_where_it_is_softest_on_the_stroke` in both crates); as shipped other terms set both allowances, unchanged (the wafer handler's 0.1 mm floor, the parallel SCARA's arms' play, 0.2596 mm). The loop margins (`sim-cli margins`) are measured at the start pose and at each pose the cycle stops at (below, hammering across a backlash). The fit's twist of a train (`identify::fit_joints`) takes the spring where the nut is, the trace's motor angle over the ratio (`Machine::twist_at`, `JointMachine`'s; by default `twist`, whose stiffness holds along the stroke): the screw axis with 1 N m twists 2.5804e-4 rad more with the nut at 0.3 m than at 0.1 m, i² T Δs / (E A) by hand (`the_fits_twist_behind_a_screw_is_the_springs_at_the_nut`); `twist` alone keeps the far end's. At the start pose, with the switch on, at its stiffness, not the softest: on the shipped configs all stay ok, the gain margins moving by −0.7 to +3.4 dB (tripod 18.90 to 18.20 dB, screw axis 17.62 to 17.15 dB, SCARA's quill 15.66 to 19.10 dB; 26 November 2026).

Tests: `the_screw_compliance_along_the_travel_is_the_stiffness_at_the_nut` (dc and its slope against `BallScrew::stiffness`, both mountings), `a_gear_behind_a_screw_takes_the_nuts_travel_force_from_its_energy` (the output's force and the rotor's reaction are the energy's slopes through the band and the three segments; the rotor's misses by up to 1.2e-4 without T² c′ / 2), `the_column_rings_stiffer_with_the_nut_near_its_bearing` (the wafer handler's column 438.4518, 386.1882, 349.0392, 320.8907 Hz with the nut 0.1 to 0.4 m from the bearing, by hand; at rest nothing moves), `the_energy_closes_with_the_screw_stiffness_following_the_nut` (loss-free energy and the loss budget with the switch on), `the_hysteresis_behind_a_screw_acts_on_the_gears_own_twist` (the friction, the loop's width, the state carried along the stroke at a force, the loss against the power in less the store's rate), `the_budget_closes_with_a_hysteresis_behind_the_screw` (the wafer handler's cycle with a 1e-3 rad hysteresis: 6.4e-6 J of 48.13 J unaccounted, 4.7e-6 J without it).

## Hard stops

Source: `HardStop` in [`mech.rs`](../crates/sim-components/src/mech.rs).

For an axis whose stroke runs from 0 to S:

```text
beyond = pos − clamp(pos, 0, S)
F      = −k_s · beyond − c_s · v        only while F pushes back towards the stroke, else 0
```

A stop never holds on. With `effects.hard_stops` off there is none.

**A shock absorber ahead of the stop** (`mech::Buffer`, `hard_stop.buffer_*`, `parts.buffer`), over its stroke s:

```text
F = −k_b · beyond − c_b · v                                  within s
F = −k_b · beyond − k_s · (beyond − s) − (c_b + c_s) · v     past it (at the upper end; the lower likewise)
c_b = sqrt(2 · W · m_max) / s
```

k_b is the return spring. On the damper c_b alone a mass m that comes with the energy W goes sqrt(2 W m) / c_b = s · sqrt(m / m_max) far, so every mass up to m_max stops within s. A self-compensating absorber keeps its force nearer to constant; the linear damper's peak is up to twice as high for the same energy, on the safe side for the machine. `verdicts` judges, per axis in metres and without simulating a crash, the energy E = ½ m v² + F_drive · s of the axis at its highest speed with its motors at their peak torque against W (`buffer-energy`), and the effective mass 2 E / v² against the range the absorber is made for (`buffer-mass`, at most 1: the larger of its share of the most, and of the least over it). m is what the motors turn and push at the middle of the travel, their rotors included; on a machine whose axes share carriages (linear delta) all of it is put on one absorber, on the safe side.

The damper takes hold at once as the axis touches, a step in the force that a sub-step across it integrates with an error at each contact (about the third power of the sub-step). A base step in which an axis may cross a stop's face (the one it moves towards is nearer than two steps at the axis's speed), or that begins inside a stop (`HardStop::met_within`), has its sub-steps cut 16 times finer (`mech::STOP_SUBSTEPS`, `Machine::substeps_wanted`), on every machine with stops: joints, slides, carriages, the crane's travels and hoist, the cable robots' winches, pneumatic cylinders. An axis resting in a stop is cut all the while: that the plain step holds the stiff contact there is not shown for every machine. For a pneumatic cylinder it is (the config is refused otherwise), and cylinders rest in their stops most of the time, so theirs are cut only where the stop takes hold or lets go (`HardStop::substeps_at_the_face`): the pneumatic axis's cycle runs 7 times as fast for it, its results the same to 5e-5. The palletiser's upper arm swinging into its stop keeps its energy to 5.3e-9 J of 2.8 mJ over 10 s (1.3e-5 J before); every machine and machine file pushed into a stop from rest near an axis's end keeps it to 6e-7 of the push's work at most (`a_machine_driven_into_a_stop_keeps_its_energy`; up to 2e-4 without the cuts, the toggle press). Of the default cycles only the pneumatic axis's meets stops (its cylinders end on them); the others are not cut.

## Drive and motor

Source: [`drive.rs`](../crates/sim-components/src/drive.rs). One drive per motor; all have the same settings. The loops close on the motor's own encoder.

### Winding

The motor is one equivalent winding with resistance R, inductance L and the back-EMF of the turning rotor:

```text
L · di/dt = u − R · i − k_e · ω
τ         = k_t · i − T_Fe(ω)
```

k_e = k_t in SI units (`effects.back_emf` off: k_e = 0). T_Fe is the drag of the iron loss on the shaft, 0 without `effects.iron_loss` ([iron loss](#motor-model-additions-of-14-november-2026)); with field weakening the reluctance torque joins k_t i, with `effects.magnet_temperature` both constants scale with the magnets' flux. Each base step the voltage u (and the resistance R, at the temperature the step starts with) is held, and the current is integrated together with the mechanics (see [integrator](#integrator)), with ω the motor's speed at each stage of the integration:

```text
di/dt = (u − R · i − k_e · ω) / L           in the integrated state, with the torque k_t · i(t) on the shaft
E_el  = ∫ u · i dt                           electrical energy of the step; P = E_el / dt, negative while the motor feeds back
E_cu  = ∫ R · i² dt,   W = ∫ τ · ω dt         copper loss and shaft work of the step
```

With the back-EMF on, u · i = R i² + d(½ L i²)/dt + τ · ω + T_Fe ω at every moment (also under saturation, see below), so the electrical energy, the copper loss, the winding's stored energy and the work on the shaft close to the integration's error (the [energy budget](#energy-budget) checks it). Before 12 November the current was stepped exactly over a base step with the speed of its start, its power taken by the trapezoid rule, and the mechanics turned under the torque of the current at the end of the step. That held torque was a numerical phase lead of half a step: on undamped elastic configs it put 3 to 5 % of the supply into the mechanics, and on damped ones it hid part of the ringing (peak motor torque 3 % lower on the default T-gantry, 8 % on the single axis; see [PROGRESS](development/PROGRESS.md)).

Assumptions: no three phases, no PWM, no inverter dead time. Field weakening (the winding as the q axis of a d-q model) and iron loss are effects of their own, below ([field weakening](#field-weakening)). Below the current loop there is nothing.

### Torque saturation

`effects.torque_saturation`: the torque constant falls with the square of the current to `torque_constant_at_max_current_nm_a` at `max_current_a`:

```text
τ = k_t · i · (1 − s · min(1, (i / i_max)²)),      s = 1 − k_t,max / k_t
```

The current setpoint is the inverse of this curve, limited to `max_current_a` (Newton's method from below; exact to rounding). So the motor gives the torque that is commanded, up to its maximum torque at its maximum current. A curve that loses more than a third of its torque constant (s > 1/3) turns down before the maximum current; the setpoint then stops at the top of the curve, i_max / sqrt(3 s).

The back-EMF constant falls with the torque constant: e = k_e · ω · (1 − s · min(1, (i / i_max)²)). The electrical power u · i is then the copper loss plus the shaft power, with saturation as without.

**A back-EMF constant of its own.** `drive.back_emf_constant_v_s_rad` (optional; absent or 0: equal to the torque constant, the shipped configs' behaviour) is the maker's printed voltage constant in the one winding's scale (√3 times the line-to-line RMS constant, as `catalog` converts it). The servo winding then has k_e ≠ k_t: the winding equation, the back-EMF feedforward of the current loop, the voltage limits (`voltage_limited_current`, field weakening's `d_current_for` and `field_weakened_torque`) and the DC link's power u · i use k_e, the torque stays k_t i. The electrical power is then the copper loss plus the shaft power plus (k_e − k_t) · i · ω (times the saturation and magnet factors both constants share). A real motor has one flux linkage: the two printed constants differ because they are measured apart, the voltage constant at no load with the magnets cold (about 20 °C), the torque constant at the rated point with the magnets warm (their flux falls by about 0.1 % per kelvin) and with the iron loss and saturation of the load taken off the shaft. (k_e − k_t) · i · ω is therefore not a loss the motor has but the model's bookkeeping of using both constants at once: the voltage side (conservative for the voltage limits) and the torque side each as printed. The drive books it as `Drive::emf_loss` (the winding's step energies less copper, shaft and stored energy, exact) and the energy budget shows it as the row `emf.<motor>` next to the copper loss, where a constant is set apart from k_t or the iron loss drags the shaft (that drag's power is booked in the same row); the constants' share is signed as i ω is: motoring it is positive (it then stands roughly for the iron loss), braking negative, the winding returning (k_e − k_t) |i| ω more than the shaft gives, which no real motor does; over a cycle that share is (k_e / k_t − 1) times the shaft's net work (`sim-cli analyze single-axis --set drive.back_emf_constant_v_s_rad=0.5175 --set effects.iron_loss=false`, k_e 15 % above k_t: 11.34 J of a 90.50 J supply, the budget closing to 2e-9 of it). It does not warm the winding model (the rated rise of the catalogue holds the real losses already). A stepper keeps one constant for both and an induction motor has none: the key is read for the servo only. Test: `drive::tests::a_back_emf_constant_apart_from_the_torque_constant_costs_voltage_and_books_the_difference` (k_e 0.5, k_t 0.45, R 4 Ω: 2.25 N m at 340 rad/s on 190 V where equal constants give 4.1625 N m; 100 rad/s at 2 A takes 116 W = 16 W copper + 90 W shaft + 10 W loss).

### Winding heating

`effects.winding_heating`: one thermal mass. ϑ is the temperature rise of the winding above its surroundings.

```text
R(ϑ)     = R · (1 + 0.0039 · ϑ)                          copper
I_rated  = motor.rated_current_a
P_rated  = R(ϑ_rated) · I_rated²                              with effects.iron_loss: R(ϑ_rated) · I_0², I_0 = motor.stall_current_a
dϑ/dt    = ( ϑ_rated · (P_cu + P_Fe) / P_rated − ϑ ) / τ_th     P_cu = E_cu / dt, the mean R(ϑ) · i² of the step
```

P_Fe is the iron loss's heat ([iron loss](#motor-model-additions-of-14-november-2026), 0 without it). At the rated current the winding settles at `rated_temperature_rise_k`; with the iron loss at the stall current at standstill and at the rated current at the rated speed. The warmer resistance is used in the winding equation above. A disabled drive has no current, so its winding cools by the same equation with P_cu = 0: ϑ falls by the factor e every τ_th (`a_disabled_winding_cools_by_the_exponential`). Stepped once per base step (explicit Euler; with dt / τ_th of 3.5e-8 its error is far below anything that shows). The thermal time constant is half an hour, so a simulated cycle hardly warms the winding; the analysis therefore reports the rise the winding would *settle* at (see [analysis quantities](#analysis-quantities)).

Assumptions: copper loss and, with `effects.iron_loss`, the iron loss heat; the surroundings are at a fixed temperature; no housing, no second thermal mass (but see the three nodes below); the torque constant does not change with temperature (but see the magnet temperature below).

### Motor thermal nodes

`effects.motor_thermal_nodes` (off in the shipped configs; read as off where a config has no switch): three nodes, the winding ϑ_w, the stator and housing ϑ_h, and the surroundings, as two heat capacities in a chain. The resistances add up to the one-node model's, R = ϑ_rated / P_rated, and the heat capacities too, C = τ_th / R; the winding has the share s = `motor.winding_resistance_share` of the resistance and the time constant τ_w = `motor.winding_time_constant_s` against the housing (both `[estimate]`: Siemens publishes one thermal time constant per motor, the catalogue's τ_th):

```text
R_w = s · R            C_w = τ_w / R_w
R_h = (1 − s) · R      C_h = C − C_w = (τ_th − τ_w / s) / R          τ_w < s · τ_th, or the config is refused
τ_w · dϑ_w/dt               = s · P_cu · R − (ϑ_w − ϑ_h)
(τ_th − τ_w / s) · dϑ_h/dt  = (ϑ_w − ϑ_h) / s − ϑ_h / (1 − s)
```

The steady state is ϑ_w = P · (R_w + R_h), the one-node model's, and ϑ_h = P · R_h: the settled rise the analysis reports and `motor-thermal` judges is the winding's and does not change; the analysis reports the housing's settled rise beside it (`MotorLoad::housing_rise`). On the way the winding warms much faster than the one node: with s = 0.25, τ_w = 60 s, τ_th = 1800 s it is at 16.2 K after 60 s (one node: 3.3 K) and 78.3 K after 1800 s (one node: 63.2 K) of a loss that settles at 100 K. A winding started warm (`start_temperature_rise_k`, the warm start) starts with its housing where that rise settles it. The one-node model stays the fallback with the switch off.

Test: `three_thermal_nodes_settle_at_the_sum_of_the_resistances_and_step_as_by_hand` (drive.rs; the step response by its two eigenvalues, −7.36e-4 and −1.935e-2 1/s, at 60 s and 1800 s, and the steady state 100 K / 75 K).

### Current loop

Every base step:

```text
i_meas   = i + noise
e_i      = i(τ_cmd) − i_meas                       i(τ): τ / k_t, or the inverse of the saturation curve
u_wanted = K_pi · e_i + I_i + e                    the drive adds the back-EMF e it expects at its measured speed ω_f:
                                                   e = k_e · ω_f · (1 − s · min(1, (i / i_max)²)), saturated (below) at
                                                   the winding's current i of the step's start, not the measured one
u        = clamp(u_wanted, −U_q, +U_q)             U_q = sqrt(U_max² − u_d²): the q axis gets what the d axis leaves of the voltage circle
u_applied = u, `drive.current_delay_cycles` base steps later    (effects.drive_delay; 0 without)
I_i     += (K_pi / T_ni) · e_i · dt                only while u is not clamped (anti-windup)
```

The d axis comes first. Its steady voltage is u_d = R · i_d − p · ω · L · i, the reactance of the q current with p the pole pairs (`motor.pole_pairs`; no reactance where the config has none) and, with `effects.field_weakening`, the d current i_d of the winding's own model (below). Without field weakening i_d = 0 and the winding meets (R i + k_E ω)² + (p ω L i)² ≤ U_max² at most (the torque-speed chart's voltage limit, `DriveParams::voltage_limited_current`; the kt = kE = 0.45, R = 4 Ω, L = 10 mH, 4 pole pairs, 190 V test winding has 3.474 N m at 300 rad/s, 2.709 at 330 and 1.956 at 360 where the reactance-free R i + k_E ω ≤ U gave the current limit's 4.275 at 300), and braking at the peak torque is held to the current that circle allows (beyond it the q voltage cannot oppose the back-EMF and the current runs away). Above the speed where k_E ω alone exceeds U the circle (k_E ω − R i)² + (p ω L i)² ≤ U² leaves an interval of braking currents; its smaller end is the current the inverter's diodes force (`forced_braking_current`), which the drive, with `effects.torque_limit`, does not command below; where the circle leaves none, the nearest current R k_E ω / (R² + (p ω L)²) (test `braking_above_the_back_emf_equal_to_the_voltage_solves_the_voltage_circle`: 3.9743 to 12.7267 A at 450 rad/s, the current loop settling on the smaller). With field weakening the d current follows its setpoint with the voltage that moves it, held within the circle first (d axis first), and the q setpoint within the phase current's circle on the references, i_q,ref² + i_d,ref² ≤ min(motor, drive maximum current)², with the d setpoint, not the d current that is there, as a drive limits its current reference vector (test `the_current_circle_holds_the_q_reference_with_the_d_reference`: 5 A drive, d current −2 A, q reference 5 A at standstill where the d setpoint is 0 and 4.1922 A at 500 rad/s where it is −2.725 A; from the d current after the cycle's lag share it was 4.7512 and 4.5092 A). The currents themselves follow through the current loop and can stand above the circle while the drive goes into field weakening at full current: the single axis with the 1FK2205-4AF at 200 m/s² to 2 m/s (`sim-cli run single-axis --motor 1FK2205-4AF --set axis.x.max_acceleration_m_s2=200 --set axis.x.max_velocity_m_s=2 --set axis.x.max_jerk_m_s3=1e6 --move 0.9`, the audit's case) reaches 10.944 A against the drive's 10.9 A, 0.41 %, above it for 8.75 ms between 0.0226 and 0.0332 s (439 to 645 rad/s); with the circle taken from the d current it reached 10.980 A, 0.74 %. What is left is the q loop's lag behind its falling reference (the d setpoint grows with the speed, the q reference falls at up to 270 A/s): with twice the current gain (`drive.current_kp_v_a` 80) 10.926 A, 0.24 %. Without field weakening the q reference stands still at the circle and the q current overshoots it by at most 0.03 % accelerating and 0.2 % braking. `motor.<id>.voltage` is, for every motor kind, the amplitude of the phase voltage's space vector: the induction motor's and the stepper's vectors are phase amplitudes, the servo's (u, u_d), in the winding's units of three times the RMS phase voltage, is multiplied by sqrt(2) / 3 (a DC link U gives sqrt(3/2) · U at most, which is U / sqrt(3) at the phase).

U_max is sqrt(3/2) times `drive.bus_voltage_v`, or sqrt(3/2) times the DC link voltage of the moment with `effects.dc_link`, or unlimited with `effects.voltage_limit` off; with `drive.overmodulation` both times the six-step gain below. The factor: the one winding carries the RMS phase current I, and u · i is the power of all three phases, 3 · U_phase · I, so u is three times the RMS phase voltage. A DC link U gives a phase amplitude of U / sqrt(3), which is U / sqrt(6) RMS, and 3 / sqrt(6) = sqrt(3/2). `drive.bus_voltage_v` is the DC link voltage itself, and the DC link's energy bookkeeping below works with it unscaled. With K_pi = L / T and T_ni = L / R the current follows its setpoint with the time constant T (0.25 ms in the default configs).

**Overmodulation** (`drive.overmodulation`, a drive key, off in the shipped configs and where absent). The inverter runs into six-step (square-wave) operation, and the model raises the voltage limit to the square wave's fundamental, without its harmonics:

```text
U_max = g · sqrt(3/2) · U_dc       g = 2 sqrt(3) / π = 1.10266   three-phase bridge (servo, induction): six-step's 2 U / π over U / sqrt(3)
                                   g = 4 / π                     a stepper's H-bridges: the square wave ±U over U
```

It acts wherever the voltage limit does: the current loop, the field weakening's d current, the voltage-limit curve of the torque-speed chart. The linear fade of the [torque-speed curve](#torque-speed-curve) holds at the sinusoidal limit, U_max / g; at the raised voltage its two speeds move as at any other voltage. Test: `overmodulation_raises_the_voltage_limit_to_the_six_step_fundamental` (440 rad/s, e = 198 V, R = 4 Ω on 190 V of winding voltage: (190 · 1.10266 − 198) / 4 = 2.87625 A, 1.29431 N m, where the sinusoidal limit leaves none).

**Forced braking current.** Without field weakening and with `effects.torque_limit`, braking above the speed at which k_E ω alone exceeds U_max, the drive does not command less than the current the inverter's diodes force (`forced_braking_current`):

```text
i_forced = (R e − sqrt(a U² − x² e²)) / a,     e = k_E |ω|, x = p |ω| L, a = R² + x²     0 while e ≤ U
i_forced = R e / a                              where a U² < x² e² (the circle leaves no current)
```

at most the motor's maximum current; a setpoint that brakes less, or motors, is set to −i_forced in the direction of the speed.

### Velocity loop

Every velocity cycle T_v:

```text
ω_raw    = (encoder − encoder_before) / T_v        or the true speed with an ideal encoder
ω_f     += α_v · (ω_raw − ω_f)                     α_v = 1 − exp(−T_v / velocity_filter_s); 1 with the filter off
ω_cmd    = K_v · e_pos + w_v · (ω_set + α_set · t) speed setpoint interpolated between profile cycles
e_ω      = ω_cmd − ω_f
τ_wanted = K_p · e_ω + I_ω + w_τ · τ_ff + τ_fr(ω_set + α_set · t)
                                                   PI part and feedforward part are the signals
                                                   motor.<id>.torque_feedback and .torque_feedforward
τ_filt  += α_τ · (τ_wanted − τ_filt)               torque setpoint filter
τ_notch  = notch(τ_filt)                           with effects.notch_filter
τ_cmd    = clamp(τ_notch + τ_inj, torque range at ω_f), `drive.velocity_delay_cycles` velocity cycles later
                                                   (effects.drive_delay; τ_inj is the analysis's test injection, 0 otherwise)
I_ω     += (K_p / T_n) · e_ω · T_v                 unless that pushes further into the limit (anti-windup)
```

### Drive current limit

`effects.drive_current_limit` (on in the shipped configs): the drive gives no more than its maximum output current `ratings.drive_max_current_a` (a drive by name sets it). The velocity loop's torque range above is narrowed to the torque of that current, where that is below the motor's:

```text
torque range = [low, high] ∩ [−τ(I_drive), +τ(I_drive)]      τ(i) = k_t · i · (1 − s · min(1, (i / i_max)²)), the saturation curve
```

So the current setpoint i(τ_cmd) stays within min(motor, drive maximum current), and the velocity integrator stops while the setpoint sits on the limit, the same anti-windup as at the motor's limit; the same with `effects.torque_limit` off. A cycle that asks more than the drive gives then shows it: the axis accelerates at what the drive's current gives, a = (k_t · I_drive · i / r − F_friction) / m_total, falls behind its plan and catches up later. `drive-peak-current` judges the current the velocity loop asks for (i(τ_demand), at most the motor's maximum current under saturation), so a cycle held at the drive's limit fails it, as one held at the motor's limit fails `motor-peak`. The demand that a following error built up may then fail `motor-peak` too. Without the rating, or with the effect off, nothing is held and the drive's maximum current is only judged. `check_limits` (the warning that the axis limits ask more of a motor than it has) takes the torque of that current too, where it is below the curve.

Tests: `the_drive_current_limit_holds_the_torque_to_the_lower_of_motor_and_drive` (drive.rs: 5 A at 0.45 N m/A holds 3.8 N m to 2.25 N m; 10.9 A leaves the motor's 3.8), `a_move_held_at_the_drive_current_limit_accelerates_at_the_hand_calculated_rate` (single axis, 0.5 A: a = (0.225 · 250 − 15) / 6.125 = 6.735 m/s²; with the motor at 0.18 N m, below the drive, 4.898 m/s²; the shipped cycle at 70 % of its peak current fails `drive-peak-current` and lags further).

### Drive overload

`effects.drive_overload` (off in the shipped configs; read as off where a config has no switch): SINAMICS drives give their maximum current only for a short time and then fall back to their base load current. Since 14 November 2026 the image has two nodes, as the SINAMICS power units model a slow heat sink and the fast chips on it: x = x_s + x_c, x_s' = ((1 − w) q − x_s) / τ_drive, x_c' = (w q − x_c) / τ_c, q = (i / I_rated)², w = `ratings.drive_chip_share` and τ_c = `drive_chip_time_constant_s` (`[estimate]`s, 0.3 and 1 s; w = 0 is the one node below). The trip level becomes r² − (r² − 1) ((1 − w) exp(−t_max / τ_drive) + w exp(−t_max / τ_c)); `repeating_peak` repeats each node by itself. Hand calculation: `the_two_node_overload_image_trips_after_the_hand_calculated_time` (3 A module, 9 A for 0.25 s: trip 1.66914, at 6 A from the rated load after 0.8203 s, where one node takes 0.6811 s). The drive keeps a thermal image of its power unit (i²t), stepped exactly every base step with the RMS phase current i (with field weakening the hypotenuse of q and d current):

```text
x' = ((i / I_rated)² − x) / τ_drive            x = 1 at the rated current held
trip = r² − (r² − 1) · exp(−t_max / τ_drive)   r = I_max / I_rated: the maximum current from the rated load for t_max
x ≥ trip  → limit = I_base, until x ≤ 1 again
```

I_rated, I_max and I_base are `ratings.drive_rated_current_a`, `drive_max_current_a` and `drive_base_load_current_a` (a drive by name sets them: an S120 Motor Module's base load current is the catalogue's, about 0.85 of its rated current; Siemens publishes none for the S210, so 0.85 of its rated current is taken, `[estimate]`); τ_drive = `drive_overload_time_constant_s` and t_max = `drive_max_current_time_s` are `[estimate]`s (10 s and 0.25 s in the shipped configs: the Siemens load duty cycles are not in the catalogue files). While tripped, the velocity loop's torque range is narrowed to the torque of I_base, as for the drive current limit above.

`drive-overload` judges the image's peak when the cycle repeats for long against the trip level. The image is linear in its start: one started at x₀ lies (x₀ − x_start) · exp(−t / τ) above the measured pass's at every t, and the start a repeating pass returns to is x₀ = f / (1 − exp(−T / τ)), with f = x_end − x_start · exp(−T / τ) what the pass added (`analysis::repeating_peak`; sampled once per millisecond). Where the image tripped in the pass the drive was not linear any more; the check fails there anyway.

Tests: `a_step_at_twice_the_rated_current_clamps_after_the_hand_calculated_time` (drive.rs: 3 A rated, 2.6 A base load, 9 A for 0.25 s, τ = 10 s: trip 1.19752; 6 A from cold clamps to 2.6 A after −10 s · ln(1 − 1.19752 / 4) = 3.558 s, and the image is back at 1 after another 5.842 s), `the_overload_image_of_a_repeated_cycle_peaks_at_the_hand_calculated_level` (1.5 I_rated held: 2.25; 2 I_rated for 0.5 s of 1 s: 2.04999).

w_v and w_τ are the feedforward factors (0 with the switch off). The notch is a biquad with centre `notch_frequency_hz` and Q = frequency / bandwidth.

**Margins.** `Drive::torque_injection` is a test torque d added to τ_notch before the limit; a drive's own measurement function works the same way. With the machine holding a pose (the start pose, and each pose the cycle stops at, below), a sine d on one motor gives the loop's answer u = τ_notch and the torque that acts e = u + d, both correlated with sine and cosine at the velocity cycle over whole periods (at least 0.1 s to settle, 0.1 s to measure). Then L = −U / E is the open-loop response at that motor, with everything in it: velocity filter, PI, torque filter, delays, current loop, the elastic mechanics (the other motors' loops closed) and the position loop around it; and |S| = |E| / |D| = 1 / |1 + L|. `analysis::loop_margins` follows the phase of L along the frequency axis without jumps and shifts it by whole turns so that it lies between −360° and 0° at the first gain crossover (without a crossover: between −270° and 90° at the lowest point). It reads off, interpolated in log |L| and phase between points, the phase margin 180° + ∠L at each gain crossover (the smallest counts; negative: unstable) and the peak of |S|. Stability is a Nyquist count of the crossings of the negative real axis (the phase through −180° or an odd multiple) beyond −1, |L| > 1: a falling one is an encirclement of −1, a later rising one undoes the last falling one not yet undone. The count starts at a phase of 0 at the gain of the lowest point, as the small circle of the Nyquist contour around s = 0 turns the phase by −90° per integrator, so a loop whose integrators lag past −180° below the measured range counts that crossing too. The loop is stable when no falling crossing is left. The gain margin is −20 log |L| at the worst falling crossing not undone: those with |L| < 1 (in practice above the crossover) give a positive margin, one left with |L| > 1 a negative one (L encircles −1, unstable). A falling crossing beyond −1 that a rising one undoes (the phase turned past −180° and back below the crossover) is the conditionally stable kind: a gain that falls would be the danger there, and the margin for that is not given. A point at which the torque limit was hit, or at which the loop moved on its own (what of e is neither the injected sine nor a constant is larger in RMS than the injection), is no measurement of L: it is NaN, the margins are not valid and NaN (`LoopMargins::valid`, `stable`); `sim-cli margins` says `FAIL` for an invalid or unstable loop. Tests: `margins_are_signed_and_say_an_unstable_loop_is_unstable` (L = ωc e^(−jωτ) / (jω): 100 Hz, 0.5 ms: 72°, 13.979 dB; 200 Hz, 0.5 ms: 54°, 7.959 dB; 300 Hz, 1 ms: −18°, −1.584 dB; 400 Hz, 1 ms: −54°, −4.082 dB), `a_conditionally_stable_loop_is_stable` (L = K (1 + s/a)² / (s (1 + s/b)² (1 + s/c)), a, b, c = 2π · 300, 30, 3000 Hz: stable at K = 3e5, 6.1e5, 1.2e6 with 30.7°, 41.6°, 42.4°), `a_lead_with_positive_phase_at_the_first_point_keeps_its_phase_margin` (a type-0 lead loop: 24.0° at 1516 Hz, not −336°), analysis; `an_unstable_velocity_loop_is_reported_unstable` (single axis at 0.3 N m s/rad), axis. `velocity_loop_margins` does this for every motor at 60 points from 10 Hz to a quarter of the velocity loop's rate (2 kHz), and where |L| < 1 at 10 Hz (the gain crossover below the band: a soft-geared loop of a few hertz) on down at the same spacing until |L| > 1, to 1 Hz, plus the machine's resonances at the start pose (`Machine::modes`) inside that band, plus, in up to 8 rounds, the geometric middle of each two neighbours whose response turns by more than 30° or changes by more than 3 dB and that lie more than 0.1 % apart (`refinement`), each point on a simulation of its own started from one settled snapshot, with a tenth of each motor's own rated torque, for the config and for each value of `[bounds]` at its low and at its high bound (`sim-cli margins MACHINE [--bands]`). Not every one of those points is measured (since 22 December 2026, `loop_search`): a margin is read between two or three of them, so a 0.2 s sweep at the same amplitude first estimates the whole response (the ratio of the Fourier integrals of −u and e over the record; below the band corrected by what the estimate of the config as it is was off by), and only the points that the estimate, with at least 2 dB and 15° of room for its error, says could set a margin are measured, both ends of every gain crossover among them, on the same frequencies; where the points measured show a larger error the room grows to 1.5 times it, and past 6 dB or 40° the loop is measured whole. Two loops whose torques in that sweep never differ by more than 1e-4 of its amplitude are measured once (a bound a motor does not feel, motors equal by symmetry). The margins are those of the whole response (`a_few_points_give_the_margins_of_*`, control). The app's loop response and `velocity_loop_responses` measure every point. The velocity gains of all three configs were chosen with it (see the [user guide](user-guide.md#tune-gains-and-use-input-shaping)). The measurement runs with `effects.gearbox_efficiency` off: at standstill the efficiency's fade with the transmitted power (η^tanh(P / 0.5 W)) acts as a large damper on the small test torque and would hide the loop. `gearbox_drag`, `gearbox_lost_motion` and `motor_stiction` are off in it for the same reason (since 24 December 2026): at rest they damp the test torque, not the moving axis, and the belt axis would read 81.6° of phase margin for its 56.6°. And it runs with the motor encoders unrounded and without noise (`Controller::unrounded_encoders`), the speed still their difference per velocity cycle: above a few hundred hertz the test torque swings the motor by less than a count (the mover track's 3 N its 1.05 kg by 0.03 µm at 1.6 kHz against 1 µm counts), and the rounding, not the loop, was read: the six movers of the mover track gave 16.3 to 32.9 dB over the poses with the payload (13.4 to 34.7 dB with the force ripple off, 21.0 to 26.8 at the start pose), each as it stood in its count, where the loop has 17.13 dB (16.96 to 17.29 dB with the force ripple, ±2 % of force with the mover's place in its pole pitch, ±0.17 dB), the linear motor axis 24.03 dB, 35.07 dB with the ripple off, where it has 22.10 dB (`the_loop_margins_do_not_read_the_encoder_counts`, control). An ideal encoder (`effects.encoder_resolution` off) would not do: its speed is the true one, without the difference's half-cycle lag, and the mover track would read 11.39 dB. Without a gain crossover in the measured band the phase margin is NaN (not measurable), the gain margin infinite. Friction near standstill damps the loop at this amplitude (the motor's Coulomb friction is smoothed over 0.5 rad/s), so the margins are lower with friction off, as in a cruise.

**Hammering across a backlash.** Inside a gearbox's play the measurement sees the rotor alone, without the load: a loop that is stable there can be unstable with the flanks in contact. In between, the play's describing function (the spring force of a dead band of half-width δ under a sine twist of amplitude A, k (1 − (2/π)(asin(δ/A) + (δ/A)√(1 − (δ/A)²))) for A > δ) rises from 0 to the flanks' stiffness k, so where the loop with the load engaged reaches −1 at some effective stiffness, there is an amplitude at which the rotor swings from flank to flank in a limit cycle: it hammers. Whether that limit cycle is reached, and whether it lasts, is a question of large signals, so `analysis::backlash_hammering` decides it by a time run, with `effects.gearbox_backlash` on, on the measurement's config (gearbox efficiency off): from the settled start pose a sine of the motor's own rated torque is added to what the loop asks for, its frequency rising logarithmically from 10 Hz to a quarter of the velocity loop's rate in 0.2 s (it takes the rotor across the play at each frequency in turn), then taken off. The loop hammers when, in both 0.1 s windows from 0.1 to 0.3 s after the sweep, the torque it asks for swings about its mean by more in RMS than the margin measurement's test torque (a tenth of the rated torque, the size beyond which a point counts as moving on its own), the later window at least half the earlier (not a ring that dies away), and when the same run with the play off stays below that (otherwise the play is not the cause). It reports the frequency (crossings of the mean in the later window) and the peak of the torque asked for about its mean. `velocity_loop_margins` runs it per motor and run, and `LoopMargins::stable` is false for a loop that hammers, whatever its small-signal margins; `sim-cli margins` then says `FAIL` and names the motor on stderr ("hammers across the backlash at 650 Hz, 0.77 N m"), the app's loop-response tab in red. A falling sweep did not set it off reliably (it ends at low frequency, where the loop holds the rotor), a single torque pulse only sometimes; the rising sweep set it off in all eight of its variants tried at 0.08 and 0.1 (rated or peak torque, from 10 or 100 Hz, in 0.05 or 0.2 s). Test: `the_tool_turn_hammering_across_its_play_is_found_by_the_margins`, five-bar: its tool turn's loop at 0.08 N m s/rad, the rotor's friction at its high bound of 0.1 N m, reads 74.7° and 11.55 dB inside the play and hammers at 690 Hz with 1.38 N m; with the config's 0.05 N m the test torque alone sets it off and the measurement is not valid, since the gear's drag and the shaft's breaking away are out of it (24 December 2026). At 0.1 it hammers at 680 Hz; at the shipped 0.025 and at 0.06 it does not. **The margin across the play** (`analysis::play_margin`, `LoopMargins::play_margin_db`, the last column of `sim-cli margins`): how far the gain of a loop may rise before it can hammer. It is a time run too, so everything the loop has is in it (current loop, delays, sampling, the machine): at the gain where the loop is unstable without any play (its gain margin, at most 20 dB) the sweep above starts the swing, then the gain falls by 2 dB/s in steps of 0.1 dB until the torque asked for swings by no more than the test torque in RMS. The gain it dies at is the least at which a swing across the play keeps on once something has started it. The friction is off in it, with ripple, tooth meshing and lost motion (`linear::in_motion`): a Coulomb force's first harmonic 4F / (πAω) fades as the swing grows, so what friction adds is not to be counted on. Empty where the play is not what limits the gain: no swing lasts, or it lasts as far down with the flanks held together (the five-bar's arms: down to 4.7 dB with the play, to 3.7 dB without it). Five-bar's tool turn: −4.86 dB at 0.08 and +2.82 dB at 0.033, both with the integral time of 10 ms it had until 25 December 2026 and putting the onset at 0.0457 N m s/rad (as shipped since, 0.025 with 40 ms: +5.31 dB); the kick alone, with the friction off, sets it off from between 0.046 (quiet) and 0.047, within 5 % (`the_margin_across_the_play_says_where_the_tool_turn_hammers`), with the friction on between 0.06 (quiet) and 0.07 (hammering), the friction still damping a swing of a few rad/s at the rotor.

Until 25 December 2026 the margin was worked out from the small-signal response with the play's describing function: κ(A) = 1 − (2/π)(asin(δ/A) + (δ/A)√(1 − (δ/A)²)) on the gear's whole impedance c + k/s. That put the onset at 0.049, too kind by 5 to 8 %. The current loop was not missing in it (the measured response has it); the flanks were: they push and cannot pull, and at 500 Hz the gear's damper, c ω = 245 N m/rad at the rotor, is stronger than its spring, k = 129, so soon after the twist's peak the force would turn to a pull and is cut. The damper works on the closing half of each contact only. With the cut in the first harmonic the same balance gives 0.0413 at 490 Hz (in the test), with the harmonics 3 to 7 as well 0.0436 at 475 Hz: a describing function tells this onset only within some 10 %, hence the time run. The figure is told, not judged: the verdict is the kick at the gain as it is. **Over the cycle's poses** (`analysis::margin_poses`): the margins, the margin across the play and the kicks are measured at the start pose and at each other pose the cycle stops at (the targets of `cycle.segment`, once each; the start pose alone without a cycle), each pose a run of its own named `start.pose=[...]` in `sim-cli margins` (the start pose's run is still ""), with the machine's resonances at that pose among its points; `--bands` varies the bounds at the start pose only (values of the config, not poses: bounds times poses would multiply the 8600 s of the shipped sweep). `LoopMargins::stable` is judged per run, so a loop that fails at any pose says `FAIL`; on stderr `sim-cli margins` names per motor the least phase margin, gain margin and margin across the play over the poses with the pose. `backlash_hammering` kicks the loop at every pose and reports the hardest hammering with its pose (`Hammering::pose`, an index into `margin_poses`). The five-bar's tool turn at 0.1 N m s/rad hammers hardest at the start pose (2.39 N m, with the payload) and as hard over the pick (at [−0.1525, −0.5, 0.095, π/2]); its margin across the play is 5.31 dB with the payload and 5.61 dB without it. The T-gantry's lowest margins are not at its start pose: motor A 51.1° and 9.18 dB at [0.1, 0.05] (|S| 1.93), motor B 55.9° and 9.57 dB at [0.9, 0.35], against 57.7° and 9.93 / 9.84 dB at the start (26 November 2026). Run time of `sim-cli margins` on 4 cores: the five-bar 26.8 s at the start pose alone, 99.4 s over its four poses; the T-gantry 8.6 s and 31.8 s.

### Position loop

Every position cycle T_p, t the time since the profile cycle wrote the setpoints:

```text
φ_target = φ_set + ω_set · t + α_set · t² / 2      effects.fine_interpolation; φ_set held without it
φ_cmd   += β · (φ_target − φ_cmd)                  β = 1 − exp(−T_p / precontrol_balance_s); 1 with it 0
e_pos    = φ_cmd − φ_measured                      motor encoder, or the load-side scale (effects.load_encoder)
K_v · e_pos is held until the next position cycle  signal motor.<id>.speed_from_position
```

One encoder sample per base step serves both loops: the position loop and the velocity loop of the same step see the same reading, with the same noise.

#### Fine interpolation and precontrol

A SINAMICS S120 or S210 in DSC (dynamic servo control) closes the position loop in the drive at the speed loop's cycle, with Kv, the controller's position setpoint and its speed precontrol, while the controller's interpolator (IPO) sends them every 2 to 8 ms. Between two setpoints the drive interpolates. `effects.fine_interpolation` does so here: the position setpoint runs on as pos + v t + a t²/2 from the last frame, the derivative of which is the speed feedforward the velocity loop already ran on as v + a t, so the two agree and the following error does not see the setpoint's steps. At the next frame the extrapolation is off by the jerk's j T³/6 (4 ms, 1000 rad/s³: 11 µrad), against v T of a held setpoint (100 rad/s: 0.4 rad). Siemens' cubic fine interpolator needs the next frame and delays by one IPO cycle; this one needs none and is as smooth where the acceleration is continuous. `drive.position_cycle_s` may equal `velocity_cycle_s`. Without the switch (a position loop in the controller, at the IPO cycle) the setpoint is held, and its steps of v T go through Kv into the torque (14 November measurements in PROGRESS).

The motor speed and acceleration setpoints come from the inverse kinematics at the setpoint pose moved a moment h = 1 ms along the plan, x ± v h + a h²/2: the first difference is the speed, the second the whole acceleration, J⁻¹ a plus the term d(J⁻¹)/dt · v that a kinematics that is not linear (the deltas, the arms) adds at speed.

The torque feedforward (`effects.torque_feedforward`, weight `drive.torque_feedforward_factor`) is, by `drive.torque_feedforward_model`:

- `rigid`: the rigid model's inverse dynamics at the setpoint pose, speed and acceleration, gravity included and coupled between the motors. What a controller with a dynamic model sends as torque precontrol. The shipped configs use it.
- `inertia`: J_k · α_set,k per motor, J_k the torque the rigid model needs for a unit acceleration of motor k alone at `start.pose` less what it needs at rest. What a drive's own speed/torque precontrol does with the load inertia entered (S120 p1498), as the commissioning of a belt axis or a gantry usually leaves it: no gravity (the speed loop's integrator takes it; on a vertical axis the controller often adds it as a supplementary torque), no speed terms, no coupling, one inertia for the whole workspace.
- off (`effects.torque_feedforward = false`): the speed loop alone.

`effects.friction_feedforward` adds the friction characteristic τ_fr at the speed setpoint, S120 p3820-p3839: points (ω_i, τ_i) at rising speeds, linear between them and from (0, 0) to the first, held beyond the last, with the sign of the speed. A real drive records them at ten constant speeds (p3845); a config takes the recorded points. With `drive.friction_feedforward_model = "machine"` it adds in place of the characteristic the friction of the machine's own model along the plan (`Machine::planned_friction`), worked out by the controller every profile cycle and sent with the setpoints: the guides under the load at rest with their bristles bent by the planned travel (σ₀ dz = v dt within g(v), its exact step over the cycle, plus b v; `Lugre::planned`), so that they turn over within the presliding travel at a reversal and stay bent when the plan stops, as the guide's own do (until 22 December 2026 a function of the speed, g(v) tanh(v / v_s) + b v, which let go at the stop, [validation](validation.md#friction-feedforward-in-the-shipped-configs)); the gearbox's mesh friction and the joints' presliding friction the same way, where those effects are on (`Gearbox::planned_friction_at_rotor`, `ShaftFriction::planned`), the motor shaft's friction with the gearbox's drag, the joints' friction, idlers, the cable chain and the drums, each at its own speed through the kinematics' Jacobian and carried to the motor through the ratios, and through the gearbox's efficiency in the direction of what the gearbox passes at rest (friction plus the weight it holds, or a cable's tension). At a steady speed that is `Machine::steady_friction`. The gearbox's loss on the weight is in it, on the joint machines the loss on the inertia and velocity torques too; what it leaves out: that loss on the other machines, extra guide load from acceleration, the brake and the stops, and damping, which does no work at steady speed. Every registered machine tells it, and so do the machine files' belt, screw and rack machines, linkages and deltas (a self-locking worm's drag left out) and the scissor lift. At a constant speed the velocity loop's integrator then carries nothing (`the_machine_friction_feedforward_is_the_steady_friction_and_the_integrator_carries_nothing`, single axis: 0.197548 N m at 1 m/s by hand; one such test per machine crate). Where it is on in the shipped configs, and what it does there, is in [validation](validation.md#friction-feedforward-in-the-shipped-configs).

`drive.precontrol_balance_s` balances the speed precontrol (S120 p2536, the PT1 of the position controller's speed precontrol): the position setpoint goes through a first-order lag before the position loop compares it. The speed feedforward moves the motor through the closed speed loop, which lags by about its equivalent time constant; delaying the setpoint by as much leaves the position loop less to correct. The following error is then the one against the balanced setpoint. The dead time p2535 is not modelled. Off (0) in the shipped configs, as a drive comes commissioned.

`effects.load_encoder` closes the position loop on a load-side measuring system (S120 direct measuring system): the tool axes as the elastic model has them, in steps of `drive.load_encoder_step`, turned into motor angles by the inverse kinematics. The speed loop stays on the motor encoder. Belt stretch, gear twist and backlash are then inside the position loop, and the following error is the load's.

Tests: `fine_interpolation_runs_the_setpoint_on_between_profile_cycles`, `the_friction_feedforward_is_the_characteristic_at_the_speed_setpoint`, `balancing_lags_the_position_setpoint_by_its_time_constant` (drive.rs); `the_constant_inertia_feedforward_is_j_times_the_motor_acceleration`, `a_load_side_encoder_measures_the_following_error_at_the_load`, `both_loops_read_one_encoder_sample_per_step`, `a_long_profile_cycle_with_fine_interpolation_keeps_the_peak_torque` (sim-machines control tests).

### Electronic cam

A machine that has a cam (`Machine::cam`, the crank and cam machines of `machine-crank-cam` with `cam.run = true`) runs it as
its cycle: the controller moves a master m from rest to its speed V by a sin² ramp of `cam.ramp_s` (m' = V sin²(π t /
2T), m'' = V π / (2T) sin(π t / T)), steady after, and down by the mirror ramp after a stop. The slave's setpoint is
s(m) + offset, its speed s'(m) m' and acceleration s''(m) m'² + s'(m) m'' (`cam::slave_motion`), s from
`sim_components::cam` (VDI 2143 segments or a cubic through a table). The offset keeps the slave where it stands when the
cam starts; the master keeps its position between runs. These setpoints go through the inverse kinematics, the torque
feedforward and the drives as every other motion's. One pass of the cycle is one master period once the master is up to
speed, so the analysis measures the second steady period. The cam's peaks at speed V, |s'| V, |s''| V² and |s'''| V³, are
checked against the axis limits (`limit-cam-*`). A mechanism's process force (`Mechanism::process_torque`: a press force,
a cut) is a generalized force at the joint outside the rigid model: in the dynamics, not in the feedforward, among the
rest in the torque breakdown, and its power given to the process is `power.process`.

### Torque-speed curve

```text
fade     = clamp( (ω₀ − |ω|) / (ω₀ − ω_rated), 0, 1 )
motoring : |τ| ≤ peak_torque · fade        in the direction of rotation
braking  : |τ| ≤ min(peak_torque, τ(i_brake))   i_brake the braking current the voltage circle allows (`voltage_limited_current`)
```

ω₀ `no_load_speed_rad_s`. Full torque up to the rated speed, falling linearly to zero at the no-load speed. Braking is held to the peak torque only, without the circle, where the config has no `motor.pole_pairs` or the voltage is unlimited. With `effects.torque_limit` off the torque setpoint is not limited; the analysis still judges against the curve. What it judges is the velocity loop's output before this limit (`torque_demand`), so a drive that sits on the limit shows as a utilisation above 1. This curve is a separate, configured limit; the voltage limit of the winding acts as well. It holds at the config's voltage (the sinusoidal limit of `drive.bus_voltage_v`); at another one (a sagging DC link, `drive.overmodulation`) each of ω_rated and ω₀ moves by the ratio of the speeds at which the voltage circle (R i + k_E ω)² + (p ω L i)² = U² still leaves that point's current (`voltage_limited_current` at the printed voltage) at the new and the printed voltage, solved for ω in closed form, so R, L and k_E enter; without R the speeds scale with the voltage (test `the_linear_fade_follows_r_and_ke_at_another_voltage`: 314 and 420 rad/s at 190 V move to 235.5 and 335.6 rad/s at 152 V, 1.3504 N m at 300 rad/s). With field weakening the curve follows from the d-q model instead (below).

### Field weakening

`effects.field_weakening` (on in the shipped configs since 14 November 2026; read as off where a config has no switch): the permanent-magnet synchronous motor in d-q axes. The one winding above is the q axis, scaled as it is (current the RMS phase current, voltage three times the RMS phase voltage, so R, L and U_max are the winding's: three times the data sheet's phase values); the d axis is scaled alike. The flux linkage is ψ = k_e / p, from the torque constant; p = `motor.pole_pairs`, L_q = `motor.inductance_h`, L_d = `motor.d_inductance_h`. With the electrical speed ω_e = p · ω:

```text
u_q = R · i_q + L_q · di_q/dt + k_e · ω + ω_e · L_d · i_d
u_d = R · i_d − ω_e · L_q · i_q
u_q² + u_d² ≤ U_max²                    voltage circle (the DC link through the modulation, as above)
i_q² + i_d² ≤ I_max²                    current circle (the motor's maximum current; the drive holds the q reference to it with the d reference, i_q,ref² + i_d,ref² ≤ I_max², the current loop follows)
τ = k_t · i_q + p · (L_d − L_q) · i_d · i_q
```

Above base speed the drive sets a negative d current: the least that brings the steady voltage within the circle for the q setpoint, from (c₀ + a · i_d)² + (R · i_d − b · i_q)² = U_max² with c₀ = R · i_q + k_e · ω, a = ω_e · L_d, b = ω_e · L_q (`DriveParams::d_current_for`). The q axis's current controller adds ω_e · L_d · i_d to the back-EMF it expects and gets what u_d leaves of the voltage, sqrt(U_max² − u_d²). The d current is held over the base step like the voltage: u_d · i_d joins the electrical power, R · i_d² the copper loss (and so the heating), the reluctance torque the shaft, so u_q · i_q + u_d · i_d = R (i_q² + i_d²) + L_q · i_q · di_q/dt + τ · ω still closes. The drive's thermal image, the RMS current of the analysis and `drive-current` see the phase current sqrt(i_q² + i_d²).

The torque-speed curve is then the most torque within both circles at each speed, over d currents from 0 to −I_max (golden section), up to `drive.peak_torque_nm`, motoring and braking apart; `motor-peak`, the report's curve and the app's plot use it. Towards high speed the best d current tends to the characteristic current −ψ / L_d.

Catalogue: Siemens publishes R, L, k_E and the pole pairs of the 1FK7 and 1FT7 (`motors_s120_electrical.csv`, `motors_s120.csv`); a motor by name sets `pole_pairs` and takes L_d = L_q (surface magnets, `[estimate]`). For the 1FK2 and 1FT2 none of these is published (not in the S120 configuration manuals 02/2022, the S210 operating instructions 06/2020 and 09/2022, nor the configurator's data sheet per article); R, L and k_E of a 1FK2 or 1FT2 by name are worked out of Siemens' armature short-circuit braking table (`siemens/winding_derived.csv`, `[derived]`): the short circuit's own equations, solved for the three, give the printed resistance of 40 motors 1FK7 within 0.86 to 1.09, and the 7.56 N m Siemens draws for the 1FK2105-4AF at 6000 r/min in field weakening come out as 7.5 N m.

Tests: `field_weakening_gives_the_hand_calculated_torque_above_the_voltage_limit` (drive.rs: 0.45 N m/A, 190 V, 9.5 A, 4 pole pairs, 10 mH, R → 0, at 500 rad/s: the circles cross at i_d = −5.625 A, i_q = 7.6557 A, 3.4451 N m, where the fading curve has none; the current loop settles there with |u| = 190 V and the power balance closes), `the_d_q_model_holds_the_published_points_of_a_1fk7` (1FK7042-2AF7 at 600 V: the rated 2.6 N m at 2.0 A and 314.16 rad/s within 6 % and inside the curve without d current; torque left at n_max,inv = 670.2 rad/s, where the fading curve ends at 538.9 rad/s; the best d current at 942.5 rad/s within 1 % of −ψ / L_d = −3.247 A). Siemens' torque-speed curves themselves are printed only as graphs and are not in the catalogue files, so the model is not checked against curve points.

Assumptions: the d current follows its setpoint at once (no d-axis winding state; but see the [d-axis dynamics](#motor-model-additions-of-14-november-2026)); the back-EMF in the d-current choice and the curve is unsaturated, the drive's own model of the motor, while the winding's is saturated: the d current leaves a voltage reserve of up to the saturation's share of the back-EMF. Taken saturated, the steady point sits on the voltage circle, where braking beyond the curve is unstable (the q voltage the circle leaves falls as the braking current rises, faster than R and the back-EMF's fall hold it): the test winding with 11 % saturation ran away to 18.8 A of its 9.5 A at 400 rad/s; the reserve costs it 3.6 % of torque at 380 rad/s (3.3255 against 3.4514 N m); the velocity loop's torque limit and the current loop take the DC link's voltage of the moment (`Drive::max_voltage`), the planner's and the analysis's curves the nominal bus; no MTPA below base speed for L_d < L_q beyond what the curve's search finds; `check_limits` judges the axis limits against the maximum speed and the curve at that speed, as a warning only (see [the axis-limit check](#axis-limits-and-the-motors)).

### Axis limits and the motors

`check_limits` (`Sim::limit_violations`, the warning at start-up) judges each motor by its own drive and motor (`[drive.<id>]`, `[motor.<id>]`, `[parts.<id>]`): the motor speed with every axis at its highest speed, in every combination of directions, at the middle pose, against its maximum speed (`drive.max_speed_rad_s`), and the rigid torque with every axis at its highest acceleration against its torque-speed curve at that speed (and the torque of the drive's maximum current, where lower). It is a warning, not a verdict: it takes every axis at its limits at once, which a cycle need not ask. The catalogue search and the optimiser used it as a screen before 14 November, against the shared rated speed and peak torque, and so ruled out motors that passed every verdict (on EXCT-30 at 400 V 32 of 84, the 1FT2205-2AC among them, which turns 157 of its 209 rad/s rated). Now they simulate every candidate, and the verdicts judge what the cycle asks: `motor-peak` against the curve, `motor-speed` against the maximum speed.

### Measurement effects

| Effect | Model |
| --- | --- |
| `encoder_resolution` | The position is rounded to whole counts of 2π / `encoder_counts_per_rev`. The speed is the difference of two positions per velocity cycle |
| `sensor_noise` | Gaussian noise (twelve uniform numbers summed) on the position, `encoder_noise_counts` counts standard deviation, before rounding; and on the measured current, `current_noise_a`. Pseudo-random from `noise_seed`, one stream per motor, so runs repeat |
| `velocity_filter`, `torque_filter` | First-order low-passes, computed once per velocity cycle |
| `drive_delay` | The voltage acts `current_delay_cycles` current cycles after it was computed, the torque setpoint `velocity_delay_cycles` velocity cycles after. Whole cycles |

### DC link and braking chopper

`effects.dc_link`: one DC link per drive, built from `[ratings]`.

```text
E      = ½ · C · U² − P · dt                            the capacitors give what the motor draws and take what it feeds back
fed    = clamp( E − ½ · C · U_bus², 0, P_line · dt )    with effects.regenerative_supply: the line module feeds back
burned = clamp( E − fed − ½ · C · U_th², 0, P_peak · dt )   the chopper switches the resistor in above the threshold
U      = sqrt( 2 · (E − fed − burned) / C )             but never below the bus voltage: the rectifier feeds from the line
drawn  = ½ · C · U_bus² − (E − fed − burned)            what the rectifier puts into the link, where that is positive
line   = drawn / η_line                                 what it takes from the line; η_line = ratings.line_module_efficiency
mains  = η_line · fed                                   what a regenerative supply gives the mains
loss   = (1 / η_line − 1) · drawn + (1 − η_line) · fed  the line module's (or the S210's rectifier's) loss, budget row line_module
trip   : U > dc_link_overvoltage_v, and U < dc_link_undervoltage_v where it is given
```

`ratings.line_module_efficiency` (at most 1) is read with `effects.dc_link`; the shipped configs have 0.98. Without the DC link simulated the supply gives what the motors draw, without loss.

Stepping the energy instead of the voltage is exact for any step size. P is the step's electrical energy E_el over dt (see [winding](#winding)). When a drive trips, all drives go off as with a Disable command, and stay off until Enable. Without the effect the DC link voltage stays at `drive.bus_voltage_v`.


### Motor model additions of 14 November 2026

**d-axis dynamics and warm resistance.** With field weakening the d current no longer jumps to its setpoint: it follows it as the tuned current loop does, with the time constant L_d / K_p (the controller's T_n = L / R cancels the winding's own), exactly per base step, as far as the voltage circle lets it: the d voltage that moves it is held within U_max (d axis first), and the q axis gets the rest. Only on its way back towards less weakening does the d axis wait for the q axis: it gets what the q voltage leaves of the circle, at the least what holds i_d (until 25 December 2026 it took the whole circle there, and in an abrupt stop from the top speed the rack axis's braking current ran away to 25 A of its 18 A, 21 N m of its 15 N m; test `an_abrupt_stop_from_the_top_speed_keeps_to_the_motors_current`). A q setpoint beyond what the two circles leave together (above the curve) gets the d current of the most q current that fits, not one that fills the current circle and leaves no torque. The d current's setpoint and u_d take the winding's resistance at its temperature, as the winding integration does. Tests: `the_d_current_follows_its_setpoint_with_the_current_loop_time_constant` (0.25 ms: −3.5289 A of −5.625 A after four cycles, the first cycle's 199 V held to the 190 V circle; −3.5557 A unbounded), `the_d_current_takes_the_warm_resistance`, `braking_at_the_voltage_limit_does_not_run_away` (the audit's −19.1 N m at 42.5 A at 400 rad/s on the old code, now within 3.8 N m, 9.5 A and 190 V at 380 to 450 rad/s, motoring and braking, saturation on and off).

**Voltage limit from R, L and the DC link.** `the_voltage_limit_gives_the_hand_calculated_torque_from_r_l_and_the_dc_link`: a winding of the 1FK2205-4AF's size at 540 V (R = 2 Ω, L = 15.67 mH, its estimate until 24 December 2026, now 4.33 Ω and 19.1 mH worked out of Siemens' braking table; 4 pole pairs) has 15.614 N m at 600 rad/s and 17.818 N m at 500 rad/s by a hand search over the d current, where the old linear fade gave none and 1.595 N m. The current loop and the velocity loop's torque limit use the DC link's voltage at each moment (`DriveParams::torque_range_at`), so a sagging DC link limits the torque at speed: `a_dc_link_ten_percent_low_lowers_the_velocity_loops_torque_limit_at_speed` (the field weakening test's motor at 500 rad/s, 171 V of 190: i_d = −6.38711 A, i_q = 7.03241 A, 3.16459 N m against 3.4451 N m; without field weakening the fade's speeds scale with the voltage, 1.91195 against 3.22642 N m at 330 rad/s). The planner's curve uses the nominal bus.

**Iron loss.** `effects.iron_loss` (on in the shipped configs): Siemens' static data (M_0 at I_0) and rated data (M_N at I_N, n_N) both hold for the rated rise of 100 K, so at the rated speed iron and the other speed-dependent losses take P_Fe,N = R(ϑ_rated) (I_0² − I_N²). Over speed P_Fe = P_Fe,N (n / n_N)^1.5 (hysteresis with the frequency, eddy currents with its square; one exponent stands for both, as no maker prints the split). The copper loss is then referred to the stall current, at which it alone brings the winding to its rated rise. The iron loss heats the one node, or with `motor_thermal_nodes` the housing's. With two nodes the winding sees the housing's rise, (1 − s) R of the whole resistance R (s `motor.winding_resistance_share`), so it takes P_Fe,N = R(ϑ_rated) (I_0² − I_N²) / (1 − s) to bring the rated point to the rated rise: the winding settles at R_th (P_Cu + (1 − s) P_Fe) = R_th P_Cu(I_0). The signal `motor.<id>.iron_loss` and `MotorLoad::iron_loss` are this heat, so with two nodes they read 1 / (1 − s) of the one node's (1.43 times at s = 0.3): the heat that brings the winding to the rated rise through the housing in this model, not a second measure of the motor's losses. Until 13 December 2026 the two-node model had the one node's P_Fe,N, and the rated point settled below the rated rise: 88.7 K at s = 0.3 and 81.1 K at s = 0.5 for 100 K on the 1FK2103-4AH. The housing then settles at (1 − s) (rated rise + s R_th P_Fe,N) at the rated point, above the (1 − s) rated rise it has at the stall current (79.17 K against 70 K at s = 0.3 with R 4 Ω, I_0 3 A, I_N 2.5 A): with `magnet_temperature`, whose reference is the housing at the stall point (the torque constant is M_0 / I_0), the flux at the rated point is 1 + α 9.17 K, 1.1 % less at −0.12 %/K, where the one node has it at 1. Tests: `iron_loss_at_a_speed_is_the_hand_calculated_share_of_the_rated_loss` (R 4 Ω, I_0 3 A, I_N 2.5 A: 15.29 W at the rated speed, 1.911 W at a quarter; settled 100 K at the rated current and speed, and at the stall current at standstill), `two_thermal_nodes_with_the_iron_loss_settle_the_rated_point_at_the_rated_rise` (s = 0.3: 21.843 W, the winding at 100 K, the housing at 79.167 K), `the_rated_point_settles_at_the_rated_rise_with_one_and_two_thermal_nodes` (the 1FK2103-4AH at 400 V with one node and s = 0.3 and 0.5).

The same losses drag a servo's shaft. The printed rated point holds them too: the shaft gives M_N at I_N and n_N, so k_t I_N (with the model's saturation) − M_N is what iron and friction take there. The drag at the rated speed is T_N = k_t I_N − M_N − the motor's own friction at n_N (`motor.friction_*` with `motor_friction`), at least 0, and over speed T_N ω / √(|ω| ω_N), so its power follows the same (n / n_N)^1.5; smooth through standstill. The shaft gets the air-gap torque less it, the budget books its power in the `emf.<motor>` row, and a disabled drive's turning rotor has it too (its work over the step is the integrated one: the torque held over the step times the angle turned, or with the pulses off after a trip the drag integrated with the step's stages). This power and P_Fe,N above are two numbers on purpose: P_Fe,N is the heat as the winding feels it, in copper-loss watts, the drag's power what the shaft loses. On the 144 1FK7/1FT7 rows of `motors_s120.csv` with a printed winding resistance the torque gap's power (k_t I_N − M_N) ω_N is a median 2.9 times R (I_0² − I_N²), and the printed efficiency's losses beyond copper side with the gap (median 0.75 of it, 2.3 times the thermal split): iron and bearings sit nearer the housing and heat the winding less than its own copper. Taking the thermal split as the drag, as first written, left the shaft above the printed rated torque by the rest of the gap (a median two thirds of it); taking the gap as the heat would put the rated point above its rated rise. On the S210 catalogue 97 of the rows the single axis's config can take have a drag; on the others the model's saturation curve gives at most 2.91 % less than M_N at I_N (the 1FT2108-5SB at 230 V), which no drag can fix. Tests: `the_iron_loss_drags_the_shaft_and_the_budget_closes_with_it` (T_N 0.1 N m: 0.05 N m at a quarter of the rated speed, the budget's row 31.4 W at the rated speed, the heat 15.29 W), `every_catalogue_motor_reaches_its_rated_point_inside_the_voltage_limit` (the shaft at I_N and n_N is M_N to 1e-9 on the 97 rows).

**Magnet temperature.** `effects.magnet_temperature` (off): k_t and k_e scale with 1 + α (ϑ − ϑ_rated), α = `motor.magnet_temperature_coefficient_1_k` (−0.0012/K), ϑ the winding's rise (the housing's with `motor_thermal_nodes`). The catalogue's k_t holds at the rated rise; a cold motor has 12 % more. With `motor_thermal_nodes` the magnets sit at the housing's rise, which at the rated state is (1 − s) times the rated rise, and the flux is compared with that: 1 at the rated state (it compared the housing's rise with the winding's rated one before, 1.03 at s = 0.25). Test: `cold_magnets_give_the_hand_calculated_torque_per_amp`.

**S1 check.** `motor-s1` (servo motors only) judges the RMS torque at the mean speed against the S1 curve:

```text
printed curve (ω_k, T_k):  T_S1(ω) = T_k−1 + (T_k − T_k−1) (|ω| − ω_k−1) / (ω_k − ω_k−1)    T_1 below ω_1, the last T beyond the last ω
line:                      T_S1(ω) = max(0, k_t I_0 + (M_N − k_t I_0) |ω| / ω_N)                   continued beyond the rated speed
```

The printed curve is `motor.s1_curve_speed_rad_s` and `motor.s1_curve_torque_nm`: the same number of points, at least two, speeds rising from 0 or above, torques not negative, else the config is refused; both absent or empty: the line (`drive::s1_curve_of`, `s1_interpolated`). An S210 motor named in `[parts]` brings the curve `catalog/siemens/s1_curves_s210.csv` has for it, digitised from Siemens' graph: 88 of the 96 motors, each at one supply (400 V where it has a rated point at 400 V, else 230 V), and only when the motor is named at that supply; at another supply, or for a motor without a curve, the keys are taken out and the line holds (`catalog::set_s1_curve`). The line needs `motor.stall_current_a` (I_0, read whether or not `effects.iron_loss` is on); without it there is no `motor-s1` verdict, and the chart draws the rated torque flat. `motor-speed` judges the peak speed against `drive.max_speed_rad_s`. Test: `the_s1_check_judges_the_rms_torque_at_the_mean_speed_by_hand` (1FK2205-4AF: 5.4832 N m at 157.08 rad/s on the graph's curve, 5.3 N m on the line), `the_printed_s1_curve_is_read_linearly`.

**Braking resistor heating.** `effects.braking_resistor_heating` (with `dc_link`): ϑ' = (ϑ_rated P / P_continuous − ϑ) / τ_R, stepped exactly. Test: `the_braking_resistor_warms_by_the_hand_calculated_rise_in_a_pulse` (100 kW for 1 s on the 1.5 kW resistor, τ_R 60 s, 200 K: 220.38 K, 72.15 K at the end of its 68 s cycle).

**Line module loss when drawing.** With the DC link simulated, the line module (an S210's rectifier alike, with or without `effects.regenerative_supply`) draws P / η from the line for P into the DC link; the difference is its loss (`Drive::line_loss`, budget row `line_module`; at η = 0.98 it is 1 / 0.98 − 1 = 2.04 % of what the rectifier puts into the link). Test: `a_regenerative_supply_feeds_back_into_the_mains_up_to_its_power` (49 W motoring: 50 W drawn, 0.1 J lost in 0.1 s; η = 1 draws the 4.9 J the motor takes, as before 14 November 2026).

**Enable without DC link.** A drive enabled while holding a load draws its winding's L i² / 2 from the supply in its first step (`Drive::enable_energy`); with the DC link simulated it comes out of the link, as before.

Signals per motor: `d_current`, `housing_temperature`, `drive_overload_image`, `drive_overload_chip`, `iron_loss`, `braking_resistor_temperature` (0 where their effect is off).

**Regenerative supply.** `effects.regenerative_supply` (with `effects.dc_link`, off by default): the line module, an Active Line Module as on a SINAMICS S120, holds the DC link at the bus level from above as the rectifier does from below. What the motors feed back goes into the mains up to `ratings.line_module_max_power_w`; of it `line_module_efficiency` arrives there (`Drive::mains_power`) and the rest is the line module's loss (`Drive::line_loss`). Only what is beyond its power charges the capacitors and reaches the chopper. The shipped values are the smallest S120 Active Line Module of the catalogue (16 kW rated, 35 kW maximum) and an efficiency of 0.98 from its 0.28 kW loss at rated power. Hand calculation: `a_regenerative_supply_feeds_back_into_the_mains_up_to_its_power` (41 W fed back: 4.018 J into the mains and 0.082 J lost in 0.1 s at 190 V; limited to 20 W, the other 21 W charge 470 µF to 212.217 V); on every config the energy fed back is the efficiency times what the motors regenerated (`the_regenerative_supply_feeds_back_what_the_motors_regenerate`).

**Disabled.** A disabled drive's DC link discharges through its bleeder and the drive's own consumption, C dU/dt = −U / R_b: every step U ← U · exp(−dt / τ) with τ = `ratings.dc_link_discharge_time_constant_s`, exact for any step, then the step above with P = 0, so the rectifier catches it at the bus level and a regenerative supply takes what is above at once (`a_disabled_drives_dc_link_discharges_by_the_rc_exponential`: 220 V with τ = 0.2 s are 171.336 V after 0.05 s and the bus level after 69.9 ms).

Assumptions: the rectifier holds the bus voltage as a source with one efficiency at every power; no ripple; the chopper is an ideal power limiter up to `braking_resistor_peak_w`, not a switched resistor; the resistor heats only with `effects.braking_resistor_heating` (above), else its continuous rating is judged against the cycle's mean power; the line module is an ideal power limiter with one efficiency at every power, both ways; the bleeder draws only while the drive is disabled (enabled, its power, U² / R_b ≈ 0.1 W at 155 V, is left out).

**Shared DC link.** `effects.shared_dc_link` (with `effects.dc_link`): the drives of a machine have one DC link, as with one Line Module on a SINAMICS S120. After the current loops of all drives, one step of the same energy balance runs with the sum of their powers:

```text
E = Σ ½ C U_k² − Σ P_k · dt        C_link = n · C
```

then chopper, rectifier and trip as above, once, with one resistor of `braking_resistor_peak_w`. Every drive then has the link's voltage and reports the resistor's power and the trip as its own, so the braking checks show the same shared values for each motor; `dc-link-energy` compares one drive's share of the stored energy with one drive's share of the room, which is the same ratio as for the whole link. What a braking motor feeds back, a motoring one draws: only the net power charges the capacitors. Switched on while the machine runs, the sum above puts the energies of links at different voltages together (the voltages step to the common one; no energy appears or is lost). Assumptions beyond those above: the capacitance is the sum of the drives' (a Line Module's own is not counted), and the busbars have no resistance.

### Stepper motor

`motor.kind = "stepper"`. Source: [`stepper.rs`](../crates/sim-components/src/stepper.rs). A two-phase hybrid stepper in its usual sinusoidal form behind an open-loop step and direction drive (`drive.stepper_control = "open_loop"`, or no such key; with an encoder: [closed-loop stepper](#closed-loop-stepper)). With N rotor teeth (`motor.rotor_teeth`, 50 for 1.8°) and the rotor's electrical angle e = N (θ − θ₀), counted from where the drive was enabled:

```text
τ         = k_t (i_b cos e − i_a sin e) − T_d sin 4e        T_d: effects.detent_torque, motor.detent_torque_nm (4 N periods a turn)
L di_a/dt = u_a − R i_a + k_e ω sin e
L di_b/dt = u_b − R i_b − k_e ω cos e
```

R, L and k_t are a phase's (`resistance_ohm`, `inductance_h`, `torque_constant_nm_a`), k_e = k_t (0 with `effects.back_emf` off). Both phase currents are integrated with the mechanics as the servo's winding is; the electrical power is u_a i_a + u_b i_b, the copper loss R (i_a² + i_b²), the shaft work the whole torque's, the detent's included (the magnets give that share: see "Enable and detent").

**Drive.** The step generator runs the position setpoint on between profile cycles (pos + v t + a t²/2; in velocity mode or a fault's stop ramp it integrates the speed setpoint) and counts it in microsteps of 2π / (4 N `drive.microsteps`). The current vector of amplitude I = `drive.stepper_current_a` stands at the commanded electrical angle e_c: i_a = I cos e_c, i_b = I sin e_c, so τ = k_t I sin(e_c − e): the rotor sits on the magnetic spring of the holding torque T_hold = k_t I, at the load angle δ = e_c − e. The small-angle stiffness is N T_hold, the resonance sqrt(N T_hold / J) / 2π. Beyond the pull-out angle δ = π/2 the spring weakens; past π the rotor falls into the next equilibrium, four full steps (one electrical turn) on, and the open-loop drive goes on counting: the position is lost for good. There is no speed loop: the drive takes no torque setpoint (torque mode is refused, `error-open-loop`).

The chopper sets each base step the voltages that bring both currents to their setpoints by the step's end against the back-EMF of the step's start (the exact solution over the step, as a current-regulated chopper does over its PWM periods), the voltage vector held within the supply U (`drive.bus_voltage_v`, the simulated DC link with `effects.dc_link`). So the current falls short at speed and the torque with it.

**Pull-out curve.** In steady state at the electrical frequency N ω, with phasors (the back-EMF E = k_e ω as the real axis, Z = R + j N ω L): τ = k_t Re(I) and V = Z I + E. The pull-out torque is k_t times the highest Re(I) within |I| ≤ I and |Z I + E| ≤ U, the rightmost point of the intersection of two discs (braking: E with the other sign). It is the holding torque up to (R I + k_e ω)² + (N ω L I)² = U² and falls above. It is the stepper's torque-speed curve: "motor-peak" judges the delivered torque against it (open loop nothing asks for a torque), and the chart shows it.

**Enable and detent.** The electrical grid (the electrical zero and the detent's) is the rotor's own: the first enable puts it where the rotor stands, later enables keep it, and the drive's count starts on the grid's full step nearest the rotor, which the magnetic spring then pulls there by the model's dynamics (no jump of the state); the count stays that far from the controller's setpoint, as an open-loop drive's does (`Stepper::re_enabled`, `Phases::offset`; test `an_enable_keeps_the_grid_and_pulls_the_rotor_to_the_nearest_full_step`). The detent torque is the magnets' and acts with the drive enabled or disabled (since 22 November; before, a disabled drive gave none): disabled, the controller adds −T_d sin 4e at the step's start angle to the iron's drag and holds it over the step as it does the drag (`Controller::update`). It is conservative, its potential U = −T_d cos(4e) / (4N) (`Stepper::detent_potential`). Its work is part of the shaft's, and what the magnets give for it, the step's change of U from the rotor's angle at the step's start to its end, is booked as the drive's `emf_loss` (the budget's row "emf", `Drive::detent_moved`; disabled, the held torque's work as for the drag): U is never stored, so nothing appears or vanishes at an enable or a disable, and the budget closes inside a step (`the_budget_closes_inside_one_step_with_the_detents_potential`, 1e-9 J, and the step's U by hand to 1e-15 J). Before 22 November U was stored while the drive was enabled only, so up to T_d / (4N) entered or left the books unbooked at each switch: on the stepper axis without its losses, moved, disabled 50 ms and enabled again, 9.8e-5 J open, now 2.3e-6 J, the same moves with the detent off 2.1e-6 J (`the_steppers_detent_neither_appears_nor_vanishes_at_a_disable_or_an_enable`, sim-machines). A drive whose pulses a trip took off coasts on the iron's drag and the detent alike (`Sim::advance_with_windings`).

Assumptions: sinusoidal phases (no full-step or half-step current shapes); `drive.overmodulation` raises the H-bridges' limit to the square wave's fundamental, 4/π of the sinusoidal one, without the harmonics; no iron loss; the detent torque's shape is its first harmonic. Tests (`stepper::tests`): holding torque k_t I and the load angle asin(0.99) under 0.99 of it; the resonance 112.5 Hz of N = 50, T_hold = 1 N m, J = 1e-4 kg m² within 1 %; the corner speeds 31.89 rad/s (current, unloaded) and 39.70 rad/s (torque); a load of 1.3 T_hold slips by whole multiples of four full steps; jerk-limited ramps at 80 % of the pull-out torque keep in step and at 110 % fall out, below the corner and at 55 rad/s (0.793 N m by hand).

**Standstill current reduction** (`effects.standstill_current_reduction`, off as shipped). Once the step generator has given no step for `drive.standstill_delay_s`, the drive turns the current vector's amplitude down to `drive.standstill_current_share` of `drive.stepper_current_a`, and back up with the next step (stepper drives offer it as a hold current beside the run current with a delay between them, such as IHOLD, IRUN and TPOWERDOWN of the Trinamic TMC drivers). The holding torque falls with the current, the copper loss with its square; the load angle under a standing load rises to asin(T / (share · T_hold)), and a load above the share pulls the motor out of step. `motor-peak` judges a standstill against the share's torque from the moment it is lowered. The share and the delay are `[estimate]`: they are settings.

### Closed-loop stepper

`motor.kind = "stepper"` with `drive.stepper_control = "closed_loop"`. Source: [`stepper_foc.rs`](../crates/sim-components/src/stepper_foc.rs). The same motor, two phases and detent torque, with an encoder on its shaft and a field-oriented drive: the position and speed loops, the feedforwards, the filters and the monitoring are those of the servo. In the rotor's frame at the electrical angle e = N (θ_encoder − θ₀):

```text
i_d = i_a cos e + i_b sin e        L di_d/dt = u_d − R i_d + N ω L i_q
i_q = i_b cos e − i_a sin e        L di_q/dt = u_q − R i_q − N ω L i_d − k_e ω
τ   = k_t i_q − T_d sin 4e         |i| ≤ min(motor.max_current_a, ratings.drive_max_current_a),  |u| ≤ U
```

(Bodson, Chiasson, Novotnak, Rekowski, "High-performance nonlinear feedback control of a permanent magnet stepper motor", IEEE Transactions on Control Systems Technology 1, 1993.) The torque setpoint asks for i_q = τ / k_t; i_d is 0. A PI controller per axis (`drive.current_kp_v_a` = L / T, `current_tn_s` = L / R) gives the current each axis is to have at the end of the current cycle, and the voltages that take the phases there while the rotor turns on are worked out exactly, as the open-loop chopper's are: fifty electrical turns a revolution are 0.3 rad in a cycle of 62.5 µs at 1000 rpm, too many for a decoupling that is a cycle late. `drive.current_delay_cycles` holds the voltages back as for the servo. The voltage vector is held within the supply, the d axis first; an axis that is cut stops its integrator. The detent torque is not known to the drive: the speed loop works against it.

**Field weakening** (`effects.field_weakening`): above the speed at which the voltage is used up a negative i_d takes the back-EMF back, the least one that leaves the voltage for the i_q asked for, within the current circle. The rotor teeth are the pole pairs and both axes have the winding's inductance (`motor.pole_pairs` and `d_inductance_h` are a servo's and not read). Festo prints the EMMT-ST's peak torque at 48 V without and with it, so a motor by name brings the curve that fits the switch: the EMMT-ST-57-M gives nothing beyond 2600 rpm without and 0.24 N m at 3782 rpm with it.

**Torque curve and verdicts.** The curve is k_t times the highest i_q the two circles leave in steady state, up to `drive.peak_torque_nm` and the maker's printed curve. A rotor under control does not fall out of step for a load it cannot carry, it lags; so there is no load angle to judge (`stepper-synchronism` is not made). `stepper-torque-reserve` asks for the share of the curve left free at the worst point of the cycle, 1 − max(|τ| / τ_max(ω)), of at least `ratings.stepper_torque_reserve`. A following error, an overcurrent, a stop or a fault acts as on a servo ([drive monitoring](#obstacles-and-crash)). An encoder that slipped or stands still, or a wrong commutation angle, turns the current vector against the field by N times the angle at the shaft: 1.8° on the shaft is 90° and no torque.

Assumptions: one inductance for both axes (no reluctance torque), no saturation, no iron loss, the drive knows R, L and k_e exactly. Tests (`stepper_foc::tests`, `motor_kinds.rs`, `catalog_elements.rs`): [validation](validation.md).

### Induction motor

`motor.kind = "induction"`. Source: [`induction.rs`](../crates/sim-components/src/induction.rs). The standard d-q model with stator and rotor flux as states, in the frame the converter turns at the electrical speed ω_k, amplitude-invariant (a vector's length is a phase's amplitude), p pole pairs, ω_r = p ω:

```text
dψ_s/dt = u_s − R_s i_s − j ω_k ψ_s           ψ_s = L_s i_s + L_m i_r,   L_s = L_m + L_σs
dψ_r/dt = −R_r i_r − j (ω_k − ω_r) ψ_r         ψ_r = L_m i_s + L_r i_r,   L_r = L_m + L_σr
τ       = 3/2 p (ψ_s × i_s)                    P = 3/2 u_s · i_s,   copper loss 3/2 (R_s |i_s|² + R_r |i_r|²)
```

R_s is `motor.resistance_ohm` (warming with `effects.winding_heating`), R_r, L_m, L_σs, L_σr are `motor.rotor_resistance_ohm`, `magnetizing_inductance_h`, `stator_leakage_inductance_h`, `rotor_leakage_inductance_h`. The four fluxes are integrated with the mechanics; the energy closes with the magnetic energy 3/4 (ψ_s · i_s + ψ_r · i_r). The drive's current is the RMS phase current |i_s| / √2; the phase voltage's amplitude is at most U_dc / √3.

**V/f** (`drive.induction_control = "vf"`): open loop, the frequency follows the speed setpoint, ω_k = p ω_set, and the voltage rises from the boost (`drive.vf_boost_v`, line-to-line volts at 0 Hz) to the rated voltage at the rated frequency (`motor.rated_voltage_v`, `rated_frequency_hz`) and stays there above. With `drive.vf_slip_compensation` the frequency is raised by the rated slip (from the name-plate speed `drive.rated_speed_rad_s`) times the estimated torque over the rated torque; the converter estimates the torque from its own air-gap power, 3/2 u · i less the stator's copper loss, over the synchronous speed, filtered first order with `drive.slip_compensation_filter_s` (absent: the rotor's L_r / R_r; unfiltered the compensation rings at a few hertz). The rotor slips behind on the equivalent circuit's torque-slip curve; Kloss's formula τ = 2 τ_b / (s / s_b + s_b / s) holds when R_s is neglected.

**Field-oriented** (`"foc"`): the drive models the rotor flux, dψ̂/dt = (R_r / L_r)(L_m i_sd − ψ̂), turns its frame with it by the slip the model gives, ω_k = ω_r + R_r L_m i_sq / (L_r ψ̂), and controls i_sd for the flux (the rated flux up to the rated frequency, falling with 1/ω above: field weakening, and weaker only where the voltage and current circles leave no room at that flux for the torque asked for: the largest flux that does, `control_flux`) and i_sq for the torque τ = 3/2 p (L_m / L_r) ψ i_sq, both within the current limit (the smaller of `motor.max_current_a` and the drive's). PI current controllers with the decoupling the model gives: σ L_s di/dt = u − R_σ i + coupling, σ L_s = L_s − L_m² / L_r, R_σ = R_s + (L_m / L_r)² R_r; `drive.current_kp_v_a` = σ L_s / T and `current_tn_s` = σ L_s / R_σ give the current loop the time constant T. The servo's speed and position loops run on top.

**Torque curve.** The breakdown curve: the Thevenin form of the equivalent circuit with R_s, τ_b = 3/2 p / ω_e · U_th² / (2 (R_th + |R_th + j (X_th + X_σr)|)), at the V/f voltage (V/f) or the converter's (field-oriented, then also the current limit at the flux setpoint), and the peak torque `drive.peak_torque_nm`. V/f takes the maximum over the slip: the stator frequency runs ahead of the rotor by it, so the voltage is the V/f law's at ω_r + slip and the curve is the best torque of the circuit over that slip, motoring and generating apart (at 10 rad/s 17.95 N m motoring, where the breakdown at the rotor's own frequency gave 7.79; generating at the rated voltage and frequency −52.0 N m against −27.1). Field-oriented, the curve takes the flux of the most torque (`flux_setpoint`): the rated one up to the rated frequency and falling with 1/ω above, and weaker where the converter's voltage circle U_dc / sqrt(3) and the current circle leave more torque at a weaker flux, the top of ψ · i_q(ψ) (i_q the most both circles leave at ψ, i_d = ψ / L_m, motoring; a golden section finds the top, and none is searched where the rated flux is it: the voltage not binding and i_d at most the current amplitude over √2). The control keeps the rated flux (above the rated frequency its 1/ω cap) while the circles leave room at it for the torque asked for, and weakens it only as far as that torque needs, to the largest flux that leaves it (`control_flux`, a bracketed secant, Illinois, between the cap and the flux of the most torque: a handful of evaluations where a bisection took 30); asked for the curve's torque it sets the curve's flux, and the q current is held to what the circles leave at the flux set, so curve and delivered torque agree (by a run within 1 % at 110 to 150 rad/s on the 540 V link, `asked_for_the_curves_torque_the_field_oriented_control_delivers_it`). On a 540 V link the rated flux 0.995 Wb leaves 23.05 N m at 115 rad/s and 0.774 Wb 27.29 N m, which the control sets when asked for that torque (the curve said 25 N m before, and a flux held at 0.9 of the voltage on the d axis was no round number's worth of torque); at 140 rad/s 7.24 N m against 20.68 N m at 0.650 Wb; at 60 rad/s the current circle binds and the rated flux stays. The V/f scan is checked against the Thevenin breakdown at fixed frequency and a dense sweep (`the_v_f_scan_agrees_with_the_thevenin_breakdown_and_a_dense_sweep`). The drive's maximum current limits the curve through the currents, not through the servo torque constant. **Heat**: the copper loss of stator and rotor warms the one winding; the reference is the copper loss at the name-plate point (rated voltage, frequency and slip) from the equivalent circuit, which brings it to its rated rise (`Drive::thermal_current`).

**Iron loss and heat.** With `effects.iron_loss` the stator's iron loses P_Fe = `motor.rated_iron_loss_w` · (|ψ_s| ω_N / U_N)² · (f / f_N)^1.5: flux squared, the exponent of the frequency between hysteresis (1) and eddy currents (2), as for the servo. The converter feeds it on top of P; the current it takes beside the magnetizing one is left out. No maker prints its rated value: a motor by name takes 20 % of its losses P (1/η − 1) at full load, the average of common motors (an estimate, 15 to 25 %), and R_s, where the losses set it, loses that share. What the efficiencies at part load leave at no load does not tell it: beside the magnetizing current's copper loss nothing is left for the motors with six and eight poles. With `effects.motor_thermal_nodes` only the stator's copper heats the winding: the rotor's copper loss and the iron's go into the housing's node, of whose rise the winding sees 1 − s. At the name plate's point the motor settles at its rated rise either way. The rotor's resistance is not warmed (at full load it runs warmer than the stator, so its loss and slip are somewhat low), and its iron, which sees the slip frequency only, loses nothing.

Assumptions: no saturation of L_m, no skin effect in the rotor bars (R_r constant); V/f without a current limit controller; the field-oriented drive knows the motor's parameters exactly (no detuning unless the config's values differ from the motor's, which they cannot here). Tests (`induction::tests`, a 1.5 kW four-pole motor of round numbers): synchronous speed 1500 rpm and rated slip 4 % from the name plate; Kloss with R_s = 0 at three slips within 0.2 % (τ_b = 37.96 N m at s_b = 0.2846) and the breakdown with R_s, 27.10 N m, against the curve's top; the starting current 22.385 A amplitude (15.83 A RMS); a 5 N m load step under V/f costs 2.947 rad/s of slip by hand (within 6 %) and less than 0.4 rad/s compensated; the flux builds with L_r / R_r = 134 ms (63.2 % at one, 95 % at three); a torque step answers with the current loop's 0.5 ms.

**Machine files and verdicts.** [`machines/stepper-axis.toml`](../machines/stepper-axis.toml) (a NEMA 23 stepper on a small belt axis, 48 V, 16 microsteps), [`machines/stepper-servo-axis.toml`](../machines/stepper-servo-axis.toml) (the same axis with a Festo EMMT-ST-57-M under control, three times as fast) and [`machines/induction-lift.toml`](../machines/induction-lift.toml) (a 1.5 kW four-pole motor, gearbox 10, vertical belt lift, field-oriented), with [estimate] values. Siemens' S1 check ("motor-s1") is a servo motor's and not made for the other kinds; "stepper-synchronism" judges a stepper's highest load angle over the pass against the pull-out angle π/2 (above π it has lost steps). Tests: `crates/sim-machines/tests/motor_kinds.rs`.
### Start, disable, enable

A drive starts at rest already delivering the torque that holds the load, so a hanging axis does not sag: the velocity integrator, the torque filter and delay hold that torque, the current loop's integrator, output and delay the voltage R(ϑ) · i that holds its current, with the winding's resistance at its start temperature (before 14 November 2026 the cold one: a winding started or enabled warm began with a step of (R(ϑ) − R) i). At the start the holding torque is the machine's equilibrium at the pose the tool stands at (since 15 November 2026; before, at the pose the motor encoders read, the forward transformation of the motor angles, which the gearbox's twist or a belt's stretch puts some micrometres away: on the single axis with its backlash 8.7 µm, 5.3e-4 N m against 0.8e-4 N m of cogging and tooth meshing). An Enable has no machine state and holds at the pose the encoders read. At the start the DC link is at the bus voltage: the ½ L i² of the holding current is taken from it only at an Enable (below). Disabled drives give zero torque, current and voltage; their windings cool (with `effects.winding_heating`) and their DC links discharge (with `effects.dc_link`). The current in a winding when the pulses stop freewheels through the inverter's diodes into the DC link within microseconds, so in the first disabled step its energy ½ L i² is fed back (the drive's power for that step is −½ L i² / dt; without the DC link simulated it goes back to the supply). Enable restarts the loops holding where the motors stand; a winding keeps the temperature it has and a DC link the charge it has, less the ½ L i² of the current that holds the load (below the bus level the rectifier makes that up at the next step). A drive that tripped and is enabled again while its link is still above the trip level trips again unless the chopper brings it below within the step. Test: `disable_and_enable_conserve_the_electrical_energy` (windings plus capacitors across Disable and Enable, to 1e-9 relative).

## Stops

`Command::Halt(category)` stops the machine as a servo drive does, by the stop categories of IEC 60204-1 (`sim-cli run --stop-at SECONDS --stop-category N`, `sim-cli stop`, the FMU's `command.stop_category`, `ks.Sim.stop`, the OPC UA node `command.stop_category`). A move, path or cycle under way is dropped in each.

- **Category 0** (SINAMICS STO / OFF2): the torque off at once, as `Command::Disable`. The motors coast against what holds them (friction, gravity, the process) until the holding brakes engage.
- **Category 1** (OFF3, then off; as SS1): every drive's speed setpoint ramps down from the speed it measures on its OFF3 ramp, ω_rated / `drive.off3_ramp_s` (the same ramp as the fault reaction `"off3"`, whatever `drive.fault_reaction` is), the velocity and current loops following it with their torque and current limits (the drives' own: a segment's `torque_limit` on the way to a fixed stop ends with the cycle), the DC link and the braking chopper as in any move (the position loop open). Once every ramp is at zero and every motor below `drive.pulse_off_speed_rad_s`, the brakes are asked to hold with the torque still on; after `brake.engage_delay_s` the torque goes off. If `drive.ss1_time_s` runs out first, the torque goes off then, the brakes asked to hold at the same moment, as SS1's timer does.
- **Category 2**: the controller brakes the plan, the drives stay on. From where the plan stands at its speed v, every axis decelerates evenly to rest in T = max_i |v_i| / a_max,i (the axis limits `axis.*.max_acceleration_*`), so the tool keeps the direction it moved in and stops |v| T / 2 further on; then it holds there with torque on. A stop that would end outside the axes' range ends in T halved until it is inside (at most 8 times). The deceleration steps in and out (no jerk limit).

```text
category 1: s = v² / (2 a) + lag      t = v / a + lag      a = ω_rated / off3_ramp_s · (load per motor angle)
category 2: s = v T / 2               T = max_i |v_i| / a_max,i
category 0: s = v t_d − F t_d² / (2 m) + m v₁² / (2 (F + F_b))      v₁ = v − F t_d / m
```

with F what holds the axis (friction), F_b the brake's torque at the carriage and t_d the brake's engagement delay. The velocity loop follows a ramp somewhat behind, so the peak deceleration over 1 ms overshoots the ramp's at its start (6.0 against 5 m/s² on the single axis below); in category 2 the position loop follows the plan's steps in deceleration the same way (13.3 against 10 m/s²).

**Brake delays** (`effects.brake_delay`, off by default): the brakes engage `brake.engage_delay_s` after they are asked to hold (the drives off, or the end of a category 1 stop) and release `brake.release_delay_s` after they are asked to let go (the drives on again), to the nearest base step; the brake model of [Holding brakes](#holding-brakes) is unchanged. Meanwhile a disabled hanging axis falls: g_eff t_d² / 2, g_eff the weight less what friction holds over the moved mass; a drive enabled again holds against the brake until it lets go. Off, or with both delays 0, the brakes follow the drives within the step as before. The studies of a stop (`stop::study`, `stop::worst_case`, the safety distance, the mains outage of `networks`) count the engagement delay whatever the switch says and say so (`stop::with_brake_delay`).

The stop's state (the SS1 timer, the brakes' timer) is the controller's and goes with its snapshot. Tests on the rigid, loss-free single axis (`ideal_rigid`: 6.125 kg reflected, 4 kg carriage), each seen to fail with its part taken out:

| Test | By hand | Simulated |
| --- | --- | --- |
| `the_stops_travel_the_hand_calculated_distance_in_the_hand_calculated_time` | category 1 at 1 m/s, ramp 0.2512 s from 314 rad/s = 5 m/s²: 0.1 m in 0.2 s; category 2 at 10 m/s²: 0.05 m in 0.1 s | within 3 %; the tool's last 1 mm/s in category 2 within 20 % of the time (the position loop's lag) |
| `a_category_0_stop_coasts_the_hand_calculated_distance_with_the_brake_delay` | 10 N friction, 50 N brake, 0.03 s delay: 0.075435 m; no delay 0.051042 m | within 1 % |
| `a_hanging_axis_sags_by_hand_while_its_brake_engages` | upright, 39.227 N weight less 10 N friction on 6.125 kg: 2.1473 mm in 0.03 s (480 steps) | within 2 % |
| `a_category_1_stop_brings_the_hand_calculated_energy_to_the_dc_link` | 3.0625 J less 0.0593 J copper loss: 470 µF to 191.95 V; 4.7 µF: the resistor 2.9412 J | within 0.3 V and 2 % |

**Stopping distance** (`sim-cli stop MACHINE [--category N] [--points N]`, `stop::study`): the cycle (or the `[path]`, or `--path FILE`) runs once, to its end however long it is (over a simulated hour it is refused; until 24 December 2026 only its first minute was looked at), and where the drives trip on the way the rest is unseen, the result says so and nothing passes; the moments where each tool axis is fastest, where the machine's kinetic plus potential energy (`Machine::energy`) is largest, and N moments evenly over the pass (20 by default) are kept as snapshots of a second, identical run, and from each the stop is run until every axis stays below 10 mm/s or 0.01 rad/s for 0.1 s (`safety.standstill_speed_m_s`, `_rad_s`: an absolute speed, as a share of the axis's own would call a fast axis standing that still hurts; an axis that has turned round and swings on its belt and brake stands while it stays within 1 mm or 1 mrad of where it last turned, `safety.standstill_window_m`, `_rad`, as a drive's safe operating stop watches a place), at most for its horizon: three times the longest of the drives' OFF3 ramps from the motors' speeds at the trigger (`drive.off3_ramp_s` counts from the rated speed) plus the brakes' engagement delay and each tool axis's speed over its acceleration limit, at least 3 s, plus the 0.1 s. A stop still moving then has not ended (`Stop::ended`, the CSV's `stood`): its distance and time are what it had come to, and both `stopping-distance` and `stop-dc-link` fail. Until 13 December 2026 every stop was cut at 3 s (the winder's category 1 stop on its 5 s OFF3 ramp read 3.0 s, its stop now 4.93 s; it also leaves the web's range, so it fails on that); the single axis on a 5 s ramp from 1 m/s 1.872 m (by hand 1.870 m at 3 s) and now 1.992 m in 3.93 s (by hand 1.990 m, 3.98 s; `a_stop_on_a_five_second_ramp_is_followed_until_it_stands`). A coast without friction or brake ends no stop and fails (`a_stop_that_does_not_end_is_flagged_and_fails_the_stopping_distance`). Per stop: how far the tool got from where it was at the trigger, over the axes in metres (over all axes on a machine without one), and how far each axis got, the farthest (not the path, so that ringing does not add up), the stopping time, the peak deceleration over 1 ms, whether an axis went beyond its range by more than `Machine::setpoint_slack` (a hard stop), the DC link's peak voltage and the braking resistors' energy, and whether a drive tripped (it then coasts, as a disabled drive). The worst is the stop with the longest tool distance; `stopping-distance` judges it against `ratings.max_stopping_distance_m` where the config has it (on a machine without an axis in m, where the distance is in rad, against `ratings.max_stopping_angle_rad`), and fails whenever any stop went into a hard stop, since the end stop cuts that stop's distance short, and `stop-dc-link` (with `effects.dc_link`) the stops' highest DC link voltage against the trip level, failed when a stop tripped a drive. `brake-work` judges per motor the most work its holding brake took in one stop, the sum of its torque times what it slipped per step (m v² / 2 of what moves at the engagement, plus m g h on the way down; `a_brake_s_work_is_the_energy_it_stops`), against `ratings.brake_max_work_j`; without that key the work is given, not judged. The engagement delay of the brakes counts whatever `effects.brake_delay` says.

## T-gantry

Source: [`machine-t-gantry/src/lib.rs`](../crates/machine-t-gantry/src/lib.rs).

Two fixed motors A (left) and B (right) at the ends of the X beam drive one belt. The belt ends are clamped at the top of the Z axis, and it runs around an idler at the bottom of the Z axis:

```text
clamp → carriage idler → motor A → carriage idler → Z-bottom idler → carriage idler → motor B → carriage idler → clamp
```

### Kinematics

With pulley angles a and b after the gearbox:

```text
x = r/2 · (a + b)          z = r/2 · (a − b)
φ_A = i/r · (x + z)        φ_B = i/r · (x − z)         motor shaft angles
```

Both motors the same way moves X, against each other moves Z. With a stretching belt this holds only on average: motor angles, pulley angles and load positions are separate states.

### The three belt sections

The two motor pulleys cut the belt into three sections of uniform tension. With s = `span_min_m`, S_x and S_z the strokes:

| Section | From → to | Geometric length | Belt fed in |
| --- | --- | --- | --- |
| 1 | clamp → motor A | 2s + x + z | + r_mat · a |
| 2 | motor A → motor B | 4s + S_x + 2 S_z − 2z | − r_mat · a + r_mat · b |
| 3 | motor B → clamp | 2s + S_x − x + z | − r_mat · b |

The total length does not depend on the pose. With tooth stiffness, sections 1 and 3 get one tooth length and section 2 two.

```text
F_x = T₃ − T₁                          belt force on the carriage
F_z = 2 T₂ − T₁ − T₃                   belt force on the Z axis
τ_A = r_mat · (M₁ − M₂)                belt torque on pulley A (M: material force)
τ_B = r_mat · (M₂ − M₃)                belt torque on pulley B
```

Belt mass: half of the free belt is lumped on each motor pulley, J_pulley += ½ · ρ · L_total · r², which is exact for the runs that move at pulley speed. Summed run by run along the belt path (`belt_mass`), the runs at the clamp move with it, (v_x, v_z), the upper runs at the pulleys' surface speeds v_x ± v_z and the lower ones back at −(v_x ± v_z), and the runs down the Z axis, which pass the lower carriage idlers at 2v_x ± v_z, at (v_x, 2v_x + v_z) and (v_x, −(2v_x − v_z)): 2T / ρ = L_total (v_x² + v_z²) + 8 (s + s_z − z) v_x² + 4 (2x − s_x) v_x v_z (s the free span at each end, s_x, s_z the strokes). Beyond the lumps that is T = ½ m_xx v_x² + m_xz v_x v_z with m_xx = 8ρ (s + s_z − z) and m_xz = 2ρ (2x − s_x): the X coefficient ρ (L_total + 8 (s + s_z − z)) in all and the cross term 2ρ (2x − s_x) v_x v_z. Lagrange's equations give the speed terms 8ρ v_x v_z on X and −8ρ v_x² on Z. Where the frame sways at q' the whole belt sways with it, which adds ρ (4s + 2s_z) q' v_x (the vertical runs; the horizontal ones cancel) and ½ ρ L_total q'². Both models, the energy, the modes, the frame's momentum (for a [base](#compliant-base)) and the feedforward at speed (`feedforward_torque_moving`) have all of it; the machine file sums it the same way from its spans' speeds over ground ([machine files](machine-files.md)).

Belt weight: the vertical runs hang from the clamp, s + z long down to the upper carriage idlers, and from the lower idlers down to the Z bottom, s + s_z − z long; the horizontal runs keep their heights. The belt's potential is ρ g ((s + z)² − (s + s_z − z)²) + const = ρ g (2s + s_z)(2z − s_z) + const, so the belt holds up W_z = (m_z + ρ (4s + 2s_z)) g, the Z axis's weight and that of the runs that move with it (0.128 kg on the default gantry, `z_weight`): up a run the tension grows by ρ g per metre, so at rest 2T₂ − T₁ − T₃ = W_z (69.902 N, not m_z g = 68.647 N) in the sections' tension where they leave the pulleys. The potential energy is W_z z, the frame momentum's first moment has ρ (4s + 2s_z) z of the runs, and V + g · c stays the same along any motion (`the_belts_weight_is_at_its_first_moment`; until 21 November the runs moved in the momentum without their weight: V + g · c drifted by 0.4708 J = 0.16 kg · g · 0.3 m over the default cycle). The machine file weighs its runs where its frame momentum has them, from its spans' vertical speeds (`runs_height`), which gives the same 0.16 kg on its Z.

### States of the elastic model

23 states: positions x, z, a, b, φ_A, φ_B, q, u, w; their nine rates; the two LuGre states of the guides; the slack-time counter; the two brake states. With `effects.belt_tooth_jump` six more per motor pulley.

- x is the carriage relative to the frame. q is the frame deflection in X.
- u is the Z axis's centre of mass in X relative to the carriage.
- w is the beam's deflection under the carriage ([beam's vertical mode](#beam-sag)).

q, u and w stay 0 with their effects off.

### Equations of motion

Masses: m_z = Z axis + payload (if attached); m_car the carriage; m_c = m_car + moving chain mass m(x); m_idler,x and m_idler,z the [idlers](#idlers).

Carriage, Z axis, frame, leaning Z axis and beam mode, Lagrange's equations solved together over (x, z, q, u, w), each coordinate only with its effect on:

```text
T = ½ m_c v² + ½ m_z (v + u')² + ½ m_idler,x x'² + ½ (m_z + m_idler,z) z'² + ½ m_f q'²      v = x' + q'
  + ½ m_xx x'² + m_xz x' z' + ρ (4s + 2s_z) q' x' + ½ ρ L_total q'²                        the belt's runs (above)
  + ½ (m_car + m_z + m_b + M_b(x)) w'² − (m_z + m_v) z' w'                                   the beam mode
M · (x'', z'', q'', u'', w'') = (F_x, F_z, F_q, F_u, F_w)                                    M the mass matrix of T
F_x = T₃ − T₁ − F_f,x − F_idler,x − F_chain drag + F_stop,x + F_p,x + m′ v (½ v − x') + 8ρ x' z'
      + ½ M_b′ w'² − ½ k_b′ w²
F_z = 2T₂ − T₁ − T₃ − F_f,z − ½ u² (dk/dz + dc_g/dz) − ½ u² Σ T_i c_i′ − F_idler,z
      + F_p,z (1 + a′ u²) + F_p,x tip′ u + F_stop,z − W_z − 8ρ x'²
F_q = −k_f q − c_f q' + F_p,x − m′ x' v
F_u = tip · F_p,x + 2 a F_p,z u − Σ T_i c_i u − (k(z) + c_g(z)) u − c_u u'
F_w = (m_car + m_z + m_g) g − F_p,z − k_b(x) w − c_b w' − M_b′ x' w'
```

The process force acts at the tool tip, at x + q + tip · u, so on each of them; the lean's spring acts between carriage and Z axis, on u alone. The idlers spin with the belt's speed past the carriage, in which the frame's sway cancels, so they ride on x' alone. Without `effects.tool_flex` (and `effects.z_axis_bending`) m_z rides on v and u stays 0; without `effects.frame_compliance` q stays 0. c_g is the lean's [pendulum stiffness](#leaning-z-axis), c_i and a the belt runs' geometric stiffness and the tip's rise, k_b, M_b and c_b the [beam mode](#beam-sag), m_b, m_v and m_g the belt's masses riding on it.

Pulleys and motor shafts, for k = A, B:

```text
J_pulley · d²θ_k/dt² = τ_gear,out + τ_belt,k + r · F_mesh(r · θ_k)
J_rotor  · d²φ_k/dt² = ripple(τ_motor,k, φ_k) − τ_gear,rotor − τ_shaft(dφ_k/dt) − τ_brake,k
```

### Frame mode

`effects.frame_compliance`: the beam and its mounting are one mass `frame.mass_kg` on a spring `frame.stiffness_n_m` with damping, in X only. Belt, guide, idlers, chain and end stop push back on the beam with the force they put on the carriage. This is the portal's own sway, coupled to the belt both ways. What the whole gantry stands on is the [compliant base](#compliant-base) (`effects.base_compliance`), in series with it.

### Leaning Z axis

`effects.tool_flex`: the guide of the Z axis gives way sideways and in tilt. A force at the distance h from the carriage tilts with the arm h, so the compliance at the centre of mass is the sum of both:

```text
h      = z_com_drop_m − z                 centre of mass below the carriage
h_tool = z_tool_drop_m − z                tool tip below the carriage
k(z)   = 1 / ( 1/k_lat + h²/k_tilt )
tip    = k · ( 1/k_lat + h · h_tool / k_tilt )           tool-tip travel per u
f_z,flex = −½ · u² · dk/dz,     dk/dz = 2 · k² · h / k_tilt
```

The axis is softer the further it hangs below the carriage. The spring gets stiffer as the Z axis rises, which pushes back on Z (the last line; it keeps the energy balance exact).

The Z axis also hangs like a pendulum: held out by the spring's force F = k u, its centre of mass rises by F² r(h), r(d) = ½ ∫₀^d θ(s)² ds the shortening of the leaning bar (θ(s)/F = h/k_tilt + (h s' − s'²/2)/E I with s' = min(s, h), integrated by the 3-point Gauss rule, exact for it). Its weight adds the stiffness

```text
c_g(z) = 2 k² m_z g r(h)          (k² m_z g h³ / k_tilt² for a guide that only tilts)
```

on the lean, beside k, and −½ u² dc_g/dz on Z (`lean_weight_stiffness`). It is 0 without gravity. **The X position the simulator reports is the tool tip over the floor: x + q + tip · u**, and its speed likewise. The workpiece stands on the floor, not on the frame, so the frame's sway is part of path error, tracking error and the settling verdict. q and tip · u are also signals of their own. The process force acts at the tool tip: the share `tip` of it bends the Z axis, the rest pushes the carriage.

A machine file's `machine.lean` node is the same for any body leaning along a horizontal axis, its lean w beside the axes with the body's mass coupling it to its axis, [[M, m e_a], [m e_a^T, m]] · [a; ẅ] = [F; tip · F_p,a − k w − c ẇ] ([machine files](machine-files.md#the-belts-wrap-and-a-leaning-axis)); the T-gantry's file gives this crate's numbers to 1e-9.

`effects.z_axis_bending`: the Z axis also bends, a cantilever from the carriage of bending stiffness E I (`tool_flex.z_axis_bending_stiffness_nm2`), in series with the guide's give (alone with `tool_flex` off, whose stiffnesses are then infinite):

```text
k(z)   = 1 / ( 1/k_lat + h²/k_tilt + h³/(3 E I) )
tip    = k · ( 1/k_lat + h · h_tool / k_tilt + h² (3 h_tool − h) / (6 E I) )
dk/dz  = k² · ( 2 h / k_tilt + h² / (E I) )
```

The Z axis alone at z = 0: k = 3 · 1.4e4 / 0.3³ = 1.556e6 N/m, the tool moving (3 h_t − h)/(2 h) = 3 times as far as the centre of mass; with the guide 1.2206e5 N/m against 1.3333e5 without the bending.

Assumptions: the Z axis is a rigid body on a compliant guide (with `z_axis_bending` one bending cantilever lumped at its centre of mass, the same state u). Only its lean in X is a degree of freedom, not in Y and not in rotation as a state of its own. The payload sits at the centre of mass used for h.

### Beam sag

`effects.beam_sag` (elastic model): the X beam is a simple span `beam.span_m` between the posts, E I `beam.bending_stiffness_nm2`, the carriage `beam.carriage_at_zero_m` from the left post at x = 0. Carriage, Z axis, payload and the belt's runs that hang on them sag it under the carriage, and the tool is that much lower:

```text
a = carriage_at_zero + x,  b = L − a
sag(x) = (m_car + m_z + m_g) g · a² b² / (3 E I L)    (L³ / (48 E I) per newton in the middle; m_g the belt's share, below)
z_tool = z − sag(x),   ż_tool = ż − sag'(x) ẋ
```

At rest the Z axis stands sag(x) higher on its belt so that the tool is at its pose. With the default values: 110.15 N, L = 1.3 m, E I = 9.3842e4 N m²: 53.72 µm in the middle, 8.96 µm at the ends of the stroke. This is quasi-static.

With `effects.beam_vertical_mode` (elastic model; it takes the `[beam]` keys above even with `beam_sag` off) the beam's first vertical mode with the carriage on it is a coordinate w, the beam's deflection under the carriage (down), and the Z axis's z is relative to the carriage. Its keys: `beam.mass_kg_m` μ (5.33, the profile's) and `beam.damping_ratio` ζ (0.01). The carriage is kept 0.1 % of the span off the posts, where the stiffness would be infinite.

```text
shape φ: the span's static deflection under a point load at the carriage, φ = 1 there
k(x) = 1 / span_compliance = 3 E I L / (a² b²),   M(x) = μ ∫ φ² ds   (17 μ L / 35 in the middle)
T = ½ (m_car + m_z + m_b + M(x)) w'² − (m_z + m_v) z' w' + …,   V = ½ k(x) w² − (m_car + m_z + m_g) g w,   c = 2 ζ √(k (m_car + m_z + m_b + M))
m_v = μ (4 s + 2 s_z) the belt's vertical runs,  m_b = m_v + μ (4 s + 2 s_x) / 3,  m_g = m_v + μ (4 s + 2 s_x) / 2
z_tool = z − w (+ the lean's rise)
```

So the Z axis's acceleration drives the beam through −m_z, and the carriage's weight riding along the beam drives it through k(x) (a force on x of −½ k' w², and ½ M' w'² from the modal mass). At rest w is the quasi-static sag. By hand in the middle (k = 2.050e6 N/m, M = 3.37 kg, m_car + m_z = 11 kg, the belt's 0.197 kg below): 59.72 Hz with the Z axis held on a stiff belt (60.13 Hz without the belt riding on w); on the default belt the Z axis's own mode there (79 Hz) rides on w through −m_z and the vertical runs and the two couple to about 51 and 130 Hz by the same two masses (M = [[14.563, −7.128], [−7.128, 7]] kg, K = diag(2.050·10⁶, 1.73·10⁶) N/m) (the former estimate of about 100 Hz left out the carriage and the Z axis). The Lagrangian drops what the shape's change with x adds to the kinetic energy: a coupling ½ M′ w ẋ ẇ and ½ ∫ μ φₓ² w² ẋ², of the relative size w / L ≈ 5·10⁻⁵ and 10⁻⁹ of the kept terms at the 54 µm sag. The belt rides on w (since 21 November 2026, `belt_on_beam`): its vertical runs (μ (4 s + 2 s_z) = 0.128 kg) go down with the carriage whole, at z' − w' in Z as the Z axis (−0.128 kg more between z and w), and its horizontal runs, from the posts' pulleys to the carriage's idlers, tilt with it, a point at the share ξ of the way going down by ξ w: a third of μ (4 s + 2 s_x) = 0.069 kg in the kinetic energy, half (0.104 kg) in the weight on w, the first moment and the vertical momentum; about y the vertical runs at the carriage's x (their idlers' pairs either side of it), the tilting runs μ ẇ Σ len (x_post / 6 + x_idler / 3), their carriage end at the carriage's idler x_c ∓ d (d = 0.03 m and the idler's radius, as drawn; at x_c until 22 November), and their momenta along X w lower. The weight on the beam, carriage, Z axis and those 0.232 kg, also sags it quasi-statically (`effects.beam_sag`: 53.72 µm in the middle). The mode falls by 0.68 % (60.13 to 59.72 Hz); the runs' lengths change with w only to second order, left out (`the_belt_riding_on_the_beam_is_in_its_momentum`, `the_beams_vertical_mode_is_where_the_hand_value_has_it`). The beam's own mass moves with the mode in the frame momentum (vertical momentum −(p₀ ẇ + p₀′ ẋ w), p₀ = μ ∫ φ, 5 μ L / 8 = 4.33 kg in the middle, beside the 11 kg it carries); its weight on those points, −g p₀ w, is in the potential energy, and the beam's spring holds the stress of the beam's own sag, whose cross term with the mode is +g p₀ w (virtual work, EI u'''' = μ g): the two cancel, so V above and the dynamics stand, and the potential changes as −g · dc/dt at any x. ζ is the mode's damping ratio with the carriage and the Z axis on the beam. The damping is the loss row `power.beam`; the signal `beam.deflection` is w.

The belt's vertical runs hold the leaning Z axis back with their geometric stiffness. A run goes from a carriage idler, at the carriage where the guide tilts, to a point of the Z axis d below the carriage: the clamp (d = −(s + z)) or the Z-bottom idler (d = s + sz − z). Under the spring's force F = k u that point is out sideways by δ = F g(d) (g the guide's give, tilt and bending at that distance) and has risen along the Z axis by F² ρ(d) (ρ = ½ ∫ θ² of the leaning bar), so the run is longer by δ²/(2|d|) − sign(d) F² ρ(d), and K_uu gains Σ T_i c_i over the runs. A guide that only tilts turns the end about the idler and leaves the run as long as it was; what is left is the guide's sideways give and its product with the tilt, c = k² (1/(lateral² |d|) + 2 sign(d) h / (lateral · tilt)) per run without bending: about 5 N/m on the default gantry at z = 0.05 m, 3·10⁻⁵ of the lean's spring. With `effects.belt_run_offset` (off as shipped; since 21 November 2026) the upper runs of sections 1 and 3 reach the clamp e = `tool_flex.belt_offset_m` (0.04 m, the pulleys' diameter) to either side of the Z axis's line. The clamp, above the carriage, turns with the guide's tilt θ = k u h / tilt, so it lifts the right run's end by e θ and lowers the left one's: section 3 is longer and section 1 shorter by e k h u / tilt, first order in u (`lean_offset`; at z = 0.1 m 0.19704 u). In the lengths, the rest follows: the tensions put (T₁ − T₃) e k h / tilt on the lean (and its change with z on Z), the sections' own stiffness EA / l holds the lean with (k₁ + k₃)(e k h / tilt)² and couples it to X through K_xu = −(k₁ + k₃) e k h / tilt, and damping and energy go with them (`the_belt_runs_offset_puts_their_tension_difference_on_the_lean`). It is not small: the lean's lowest mode on the loss-free gantry at x = 0.9, z = 0.05 m falls from 18.75 to 17.55 Hz, which is why it has its own switch. Without it the runs are on the line. The process force's vertical part works on the tip's rise a(z) u² (the leaning bar is shortened by θ² d / 2): it is in the lean's and the Z axis's equations, in the modes and in the process row of the budget, and `tool_state` has the rise in the tool's height.

The modes the machine reports (`modes`; the lowest is `resonance_hz`, the input shaper's) are the generalised eigenvalues K v = ω² M v over the elastic coordinates the model has at that pose (pulleys taken as held): the carriage x on the frame, the Z axis's z on its belt, with `effects.frame_compliance` the frame's sway q, with the leaning Z axis its lean u:

```text
T as in the equations of motion, belt's runs and all; the pulleys and the belt lumped on them stand
K = Σ k_i g_i g_iᵀ + k_f e_q e_qᵀ + k_u e_u e_uᵀ,  k_i = EA / l_i (l_i the section's unstretched belt at rest)
g₁ = (1, 1), g₂ = (0, −2), g₃ = (−1, 1)          in (x, z): the sections' lengths change with x + z, −2z, −x + z
K_xx = k₁ + k₃,  K_xz = k₁ − k₃,  K_zz = k₁ + 4k₂ + k₃
ζ = vᵀ C v / (2 ω vᵀ M v)
```

Only modes that move the tool (along X by x + q + tip · u, or along Z) are reported, so that the input shaper aims at the lowest that does and the second shaper at the next one. With the default frame and the leaning Z axis that is four modes: the frame swaying with the carriage on it, the carriage swaying against the frame with the Z axis leaning, the Z axis on its belt, the Z axis's lean against the carriage. By hand without the lean at x = 0.5 m, z = 0.25 m, in (x, q): M = [[11.32, 11.16], [11.16, 41.42]] kg (11 kg, the belt's runs 0.32 kg on x, the whole belt's 0.42 kg swaying, its 1.6 m of vertical runs coupling), K = diag(k_b, 7.4·10⁵) with k_b = 2 · 5·10⁵ / l, l = 1.05 / (1 + 282.84 / 5·10⁵) m: 20.60 Hz and 55.64 Hz (the Z axis's mode on the belt above them). Against the model's own linearised equations at rest (`the_modes_are_those_of_the_linearised_derivatives_with_the_pulleys_held`), loss-free with the backlash off: 18.75 / 30.68 / 76.05 / 116.30 Hz at x = 0.9 m, z = 0.05 m and 20.53 / 53.23 / 83.05 / 201.02 Hz at (0.5, 0.25); without the belt's mass 18.81 / 30.79 / 78.52 / 119.47 and 20.64 / 53.91 / 83.05 / 206.56 Hz, as an independent reference has them (`crates/machine-t-gantry/reference/modes_reference.py`, to 1e-5 Hz). C holds the two sections' damping on the same g_i (`belt.damping_n_s_m` each, or with material damping `belt.damping_time_s` · k_i more), `frame.damping_n_s_m` on q and `tool_flex.damping_n_s_m` on u; the cross terms of a damping that is not proportional are left out. The stiffness of the control loops is not in it: under the servo the swing is a little faster (about 36 Hz where 34.59 Hz is reported, frame off, x = 0.9 m, z = 0.15 m).

The single axis reports one mode, its carriage on the belt with the pulley held: f = sqrt(k / m) / (2π), k = EA/l₁ + EA/l₂ (dT/dL of the belt section, l its unstretched belt at rest there: 1 + T/EA shorter than the geometric length, 0.07 % at 300 N on 4.5125·10⁵ N), m the carriage with payload and cable chain, ζ = c / (2 m ω) (62.53 Hz at x = 0.5 m). The machine file takes the same l (`rest_tensions` in sim-netlist), so file and crate agree to rounding. None in the rigid model.

### Idlers

`effects.idlers`: the four carriage idlers and the one at the bottom of the Z axis, all alike, turn with the belt that passes them. Belt passes the two upper carriage idlers at v_z, the lower carriage idlers at 2v_x + v_z (left) and 2v_x − v_z (right), and the Z-bottom idler at 2v_x. With m = J_idler / r_idler² per idler that is

```text
½ · m · ( 2 v_z² + (2v_x + v_z)² + (2v_x − v_z)² + (2v_x)² ) = ½ · (12 m) · v_x² + ½ · (4 m) · v_z²
```

so 12 idler masses on X and 4 on Z. They add inertia in Z but no weight. Bearing friction: each idler holds back the belt that passes it with the force `friction_nm` / `radius_m`, smoothed with tanh around rest:

```text
F_idler,x = 2 d · ( sg(2v_x + v_z) + sg(2v_x − v_z) + sg(2v_x) )
F_idler,z = d · ( 2 sg(v_z) + sg(2v_x + v_z) − sg(2v_x − v_z) )
```

### Cable chain

`effects.cable_chain`: the chain is fixed at the x = 0 end, so half of every metre the carriage travels joins the run that moves with it.

```text
m_chain(x) = mass_kg_m · ( length_at_zero_m + x/2 ),      m′ = mass_kg_m / 2
drag       = drag_n · tanh( v_x / friction_x.stribeck_m_s )
```

The mass grows as the carriage moves, so the equation of motion is d/dt(m · w) − ½ · m′ · w² = force. In the carriage equation that appears as chain_x = m′ · w · (w/2 − v_x), and the frame feels −½ · m′ · w².

A catalogue chain (`parts.cable_chain`) sets mass_kg_m = the chain's + the cables' (`cable_chain.cables_kg_m`, else the filling the maker states its clearance height for) and length_at_zero_m to at least π R / 2, the half of its bend that moves.

### Process force

`effects.process_force`: the force (`force_x_n`, `force_z_n`) acts on the tool tip while the cycle dwells at a target, and along the moves of a program that run at a feed. It is constant. Along those moves the path's own forces are added ([`process.rs`](../crates/sim-components/src/process.rs)): with the planned direction t (the unit vector of the planned velocity over the linear axes) F = −F_t t + F_n n + F_a e_3, n the left of the motion in the plane of the first two axes (t turned by +90°, its third component left out) and e_3 the third axis; at rest there is no direction and no force. The torque feedforward has the force on a feed move in it, loss-free as the rest of the rigid model: 500 N against a single axis with r = 0.02 m and i = 5 are 2 N m of feedforward, and 500 · 0.02 / (5 · 0.95) = 2.105 N m of motor torque through a gearbox of 95 %. Moves at a feed are planned within the axis limits, not by the motors' torque, so the force does not slow the plan; whether the motors bear it the verdicts say. The time-optimal plan runs the moves without a feed, which have no process force; its limits over the whole program (`profile.time_optimal_cycle_limits`) leave the force out.

### Hard stops

One per axis, at 0 and at the stroke, as [above](#hard-stops).

### Holding brakes

`effects.holding_brake`: while the drives are disabled, a brake on each motor shaft holds up to `motor.brake_torque_nm` and slips with that torque beyond. Each brake has one state, its deflection s:

```text
ds/dt   = ω − (s − clamp(s, −s_max, +s_max)) / T_slip        s_max = 1 mrad, T_slip = 50 µs
τ_brake = clamp( (τ_max / s_max) · s + c · ds/dt, −τ_max, +τ_max )
```

Held, the shaft sits on a spring that reaches the brake torque at 1 mrad, with the damping c critical for the rotor on that stiffness. The torque never exceeds the brake torque: beyond it the brake slips, and what s is deflected beyond 1 mrad is forgotten within 50 µs. A brake that engages at speed therefore decelerates the rotor with brake torque over inertia until it stands, at any speed. (The brake was a LuGre contact before; its bristle damping gave many times the brake torque when it engaged at speed, and above 178 rad/s its state was too stiff for the integration step.) A released brake forgets its deflection within 1 ms. With `effects.brake_delay` a brake engages and releases its delay after it is asked to (see [Stops](#stops)). Brakes exist in the elastic and in the rigid model, and on both motors (there is no separate "brake on Z"; holding Z takes both).

### Rigid reference model

`effects.belt_stretch = false`. Eight states: x, z, their rates, the two LuGre states, the two brake deflections. With belt force F_k = i · (ripple(τ_k) − τ_shaft − τ_brake,k) / r per motor (τ_brake,k the [holding brake](#holding-brakes) at the rotor speed i (v_x ± v_z) / r), reflected rotor mass m_r = i² J_rotor / r² and the gearbox loss factors λ_A, λ_B:

```text
( m_X + (λ_A + λ_B) m_r ) · a_x + ((λ_A − λ_B) m_r + m_xz) · a_z = λ_A F_A + λ_B F_B + mesh − F_f,x + 8ρ v_x v_z + extras_x
((λ_A − λ_B) m_r + m_xz) · a_x + ( m_Z + (λ_A + λ_B) m_r ) · a_z = λ_A F_A − λ_B F_B + mesh − F_f,z − W_z − 8ρ v_x² + extras_z
```

m_X includes both pulleys (2 J_pulley / r²), the idlers, the chain and the belt's runs m_xx; m_Z the pulleys and the idlers; extras_x holds the process force, the end stop, the idlers' and the chain's drag and the chain's −½ m′ v_x². The gearbox loses torque only on what it transmits, which is the motor torque minus what accelerates the rotor itself; that depends on the acceleration being solved for, and the loss factors are iterated to their fixed point (`mech::settled_loss`; three passes left up to 1.5e-4 of the acceleration). With a loss-free gearbox and a massless belt this collapses to two independent axes:

```text
( m_x + 2J/r² ) · a_x = F_x − F_f,x          ( m_z + 2J/r² ) · a_z = F_z − W_z − F_f,z
```

The rigid model has no belt stretch, slack, damping, tooth stiffness, backlash, gear stiffness, frame mode or leaning Z axis. Its brakes hold the whole machine on their spring (the damping is critical for the rotor alone, so held it rings a little before it stands). It reports the pretension as belt tension and twice the pretension as radial load.

### Feedforward torque and static hold

The torque feedforward and the motor-limit check use the loss-free rigid model, with the belt's runs and their speed terms at the tool's speed (`feedforward_torque_moving`; J = J_pulley + i² J_rotor):

```text
f_x = ( m_x + 2J/r² + m_idler,x + m_chain(x) + m_xx ) · a_x + m_xz a_z + ½ m′ v_x² − 8ρ v_x v_z
f_z = ( m_z + 2J/r² + m_idler,z ) · a_z + m_xz a_x + W_z + 8ρ v_x²
τ_A = r/(2i) · (f_x + f_z)         τ_B = r/(2i) · (f_x − f_z)
```

Friction is not in it (the friction feedforward is `steady_friction`: guides at their load at rest, idlers, chain, the gearbox's loss on force and weight, the shaft's friction). At rest each motor holds W_z r / (2i), with opposite signs.

### Signals

Besides the signals every machine gets: `belt.1/2/3.tension`, `axis.x/z.belt_stretch` (tool position minus r/2 (a ± b)), `axis.x/z.friction`, `frame.deflection` (q), `axis.x.tool_deflection` (tip · u), `beam.deflection` (w), `belt.slack_time`, `belt.span_detuning` (with `effects.belt_span_vibration`), `pulley.a/b.radial_load`, `axis.x/z.guide_load`, `gearbox.a/b.output_torque`. And those of the [effect views](#effect-views): torque parts, loss powers, energy parts, the friction split per guide and `belt.1/2/3.stretch`; the simulation adds `temperature.gearbox_a/b` and `temperature.guide_x/z`.

The gearbox output torque is the torque that turns the pulley, positive forwards. Elastic model: τ_gear,out, what the gear's spring and damper pass on, times the loss factor. Rigid model: λ_k · (F_drive,k − m_r · (a_x ± a_z)) · r from the solver's last pass, the motor's force less what its own rotor takes, times the loss factor.

**Scene.** `Machine::scene_point` maps a tool pose to the place where the scene draws the tool, so that a front end can draw a path there: (span + x, −0.05, z − stroke_z − span − 0.042), the flange under the Z axis. The scene itself draws the flange at the carriage's place on the beam, so at rest the two coincide; in motion the tool tip is off the drawn flange by the frame's deflection and the lean of the Z axis.

The belt wraps each motor pulley by half a turn, so the two sections that end there pull its shaft the same way: radial load A = T₁ + T₂, B = T₂ + T₃. The guide loads are those of the [friction model](#guide-friction-lugre): weight, side force and tilting moment from the commanded acceleration, without moments on single blocks. The X guide carries m_x g + |tilt|, the Z guide |m_z a_x| + |tilt|, tilt = 2 m_z a_x (z_com_drop − z) / guide_spacing. a_x is what the motor torques would give the loss-free rigid model (`commanded_ax`), over its mass matrix with the belt's runs, and with the Z axis's weight on the Z row: through the runs' coupling m_xz the torque that holds the Z axis up would otherwise count as X acceleration.

## Single axis

Source: [`machine-single-axis/src/lib.rs`](../crates/machine-single-axis/src/lib.rs).

A motor at the left end drives a carriage through a belt loop around an idler at the right end. x = r · a. The axis can be inclined (`geometry.incline_deg`).

| Section | From → to | Geometric length | Belt fed in |
| --- | --- | --- | --- |
| 1 | pulley → carriage, straight | s + x | + r_mat · a |
| 2 | pulley → idler → carriage | 3s + 2S − x | − r_mat · a |

Elastic model, 9 states (x, a, φ, their rates, the LuGre state, the slack-time counter, the deflection of the holding brake):

```text
m · d²x/dt²        = T₂ − T₁ − F_f + F_stop + F_extra − m · g · sin(incline)
J_pulley · d²a/dt² = τ_gear,out + r_mat · (M₁ − M₂) + r · F_mesh(r · a)
J_rotor · d²φ/dt²  = ripple(τ_motor, φ) − τ_gear,rotor − τ_shaft(dφ/dt) − τ_brake
F_extra            = F_process (while dwelling) − drag − ½ · m′ · v²
```

m is the carriage plus the payload if attached, plus the moving run of the [cable chain](#cable-chain) m_chain(x) with `effects.cable_chain`; drag and m′ are the chain's, with the Stribeck speed of `friction_x`. The chain's run has weight along an inclined axis like the carriage (lifting it from 0 to x takes mass_kg_m · (length_at_zero_m · x + x²/4) · g · sin(incline)), and does not load the guide. F_process is `process.force_x_n` with `effects.process_force`. τ_brake is the [holding brake](#holding-brakes) of the T-gantry, the same component (`HoldingBrake` in `mech.rs`, as `CableChain`), on the one motor shaft; in the rigid model (states x, v, the LuGre state and the brake deflection) it takes i · τ_brake / r off the drive force. The whole belt runs at carriage speed, so all of its mass sits on the pulley: J_pulley += ρ · (L₁ + L₂ − 2 l_tooth) · r², the belt less the teeth in mesh. The idler at the far end is free and has no inertia.

Rigid model, 4 states (x, v, LuGre state, brake deflection), with m_r = i² J_rotor / r²:

```text
a = ( λ · F_drive + F_mesh − F_f − m g sin(incline) + F_stop + F_extra ) / ( m + J_pulley/r² + λ · m_r )
```

λ is the gearbox loss factor on the transmitted force, taken at its fixed point (`mech::settled_loss`).

Signals: `belt.1/2.tension`, `axis.x.belt_stretch` (x − r · a), `axis.x.friction`, `belt.slack_time`, `pulley.m.radial_load` (T₁ + T₂), `axis.x.guide_load` (m · g · cos(incline), without the chain), `gearbox.m.output_torque` (elastic: τ_gear,out; rigid: λ · (F_drive − m_r · a) · r). And those of the [effect views](#effect-views), with `belt.1/2.stretch`; the simulation adds `temperature.gearbox_m` and `temperature.guide_x`.

`Machine::scene_point` maps x to where the scene draws the carriage: (span + x, −0.03, 0.06).

Not on the single axis: frame mode, leaning tool, idler inertia and friction. Its one mode, the carriage on the belt, is described under the [T-gantry's modes](#beam-sag); none in the rigid model. In the rigid model, as in the elastic one, disabled drives leave it to the holding brake.

## Delta picker D3

Source: [`sim-netlist/src/spatial.rs`](../crates/sim-netlist/src/spatial.rs) (the crate reads its tables into it; a machine file's linkage node of three arms builds the same machine), with the joint of [`joint.rs`](../crates/sim-components/src/joint.rs). Equations after the research note of 13 November 2026: Williams, "The Delta Parallel Robot: Kinematics Solutions" (Ohio University, 2016), for the kinematics; Codourey (IJRR 17(12), 1998) as used by Olsson ("Modeling and control of a Delta-3 robot", Lund 2009) for the dynamics.

Three arms at the azimuths φ_i = 0°, 120°, 240° turn about horizontal axes at the base radius R; each carries a parallelogram of two forearms down to a platform of radius r, which stays level. The tool is the platform's centre p = (x, y, z), in a frame with its origin at the centre of the shoulder plane and z up (the platform works below 0). θ_i is the arm angle, 0 horizontal and positive downwards. Because the platform never turns, its offset folds into the base: e = R − r.

### Kinematics

```text
elbow       c_i(θ) = R_z(φ_i) · (e + L_a cos θ, 0, −L_a sin θ)
constraint  |p − c_i|² = L_b²                                  (the parallelogram's centre line)
inverse     (x′, y′, z) = R_z(−φ_i) p,   A = −2 L_a (x′ − e),   B = 2 L_a z,   C = (x′ − e)² + y′² + z² + L_a² − L_b²
            A cos θ + B sin θ + C = 0  →  θ = 2 atan( (−B − sqrt(A² + B² − C²)) / (C − A) )     (elbow out)
forward     the point at L_b from all three elbows (trilateration), the lower of the two
Jacobian    J_x ṗ = J_q θ̇,   J_x rows u_i = p − c_i,   J_q = diag(u_i · ∂c_i/∂θ_i),   ṗ = J θ̇,   J = J_x⁻¹ J_q
            J_x p̈ = J_q θ̈ + w,   w_i = θ̇_i² (u_i · ∂²c_i/∂θ²) − |ṗ − ∂c_i/∂θ θ̇_i|²
```

No solution of the inverse (A² + B² < C²): out of reach. The forward kinematics fails where the elbows cannot be joined (z² < 0) and at a direct singularity (J_x singular). The condition number of J (2-norm: the square root of the largest over the smallest eigenvalue of JᵀJ, by the closed form for a symmetric 3 × 3) is the signal `kinematics.condition`, and the check `singularity` judges its highest value in the cycle against `ratings.max_condition_number`. `Machine::condition` gives it at any pose (infinite out of reach) for the app's workspace map; a machine without such a number (a gantry, the D2) gives none.

**Working range** (`Machine::unreachable`): a cylinder of `workspace.radius_m` below `workspace.top_z_m`, its bottom a sphere through the edge at `height_edge_m` and the centre at `height_centre_m` below the top (Autonox's drawing: R 1060.74 mm = (600² + 186²) / (2 · 186)). The axis ranges are the box around it. A target outside the cylinder or the sphere, out of reach, with an arm beyond `joint.min_angle_deg` / `max_angle_deg`, or with a condition number above `workspace.max_condition_number` is refused with its reason (`error-delta-outside-envelope`, `-out-of-reach`, `-joint-stop`, `-singularity`). The controller checks moves, setpoints, cycle targets and every pose of a planned path against it; a straight move between two poses in the range stays in it (the range is convex). The standard suite's round trip runs over the poses of its grid that are in the range.

### Dynamics

Lumped (`effects.forearm_inertia` off), each forearm pair's mass m_fb is split: a share s (`mass.forearm_elbow_share`, default 2/3, which matches the rod's inertia about its end, m L²/3) turns with the arm at the elbow, the rest moves with the platform. The forearms' own rotational inertia is left out. The share is the inertia's; a rod's weight acts at its middle, half at each end (exact with the rods, `effects.forearm_inertia`). The kinetic energy is the split's, ½ m_fb (s v_E² + (1 − s) v_P²) with v_E, v_P the speeds of the rod's ends, against the rod's exact (m_fb / 6)(v_E² + v_E · v_P + v_P²): no two-point split has the cross term. With s = 2/3 the difference is (m_fb / 6) v_E · (v_P − v_E), nil where the elbow stands or the rod only translates; with s = 1/2 it is −(m_fb / 12)|v_P − v_E|², the rod's turn always missed. The split is the model's, so the energy, the mass matrix and the energy balance keep it; the exact one is the rods'. The frame momentum (for a [base](#compliant-base)) takes the forearms as the rods they are in either model: a sixth at each end and two thirds at the middle, which gives a rod's momentum m_fb (v_E + v_P) / 2, its first moment at its middle, where its weight is, and its angular momentum in the arm's plane (`frame_momentum`; until 21 November the lumped model had the momentum at the split, so that the weight's potential V and the first moment c drifted apart along a cycle: V + g · c by 0.060 N s of momentum and 2.6 N of vertical reaction on the D2, 0.076 N s / 3.0 N on the D3 and 0.077 N s / 3.2 N on the D4, `testkit::weight_is_at_the_first_moment`). The planar delta and the parallel SCARA, which have only the lumped model, do the same. Then the machine is three arms about their joints and a point mass at the platform:

```text
m_nt = m_platform + m_payload + 3 (1 − s) m_fb
I_b  = I_arm + L_a² (m_elbow + s m_fb)             (I_arm about the joint; rotor and gearbox not in it)
m_LG = m_arm l_cg + L_a (m_elbow + ½ m_fb)
M(θ) θ̈ = τ_out + Q_g − m_nt Jᵀ J_x⁻¹ w + τ_joint
M = I_b · 1 + m_nt JᵀJ,   Q_g,i = g m_LG cos θ_i − (m_nt + 3 (s − ½) m_fb) g J_zi
```

This is exact for the lumped model's kinetic energy: the platform's kinetic energy ½ m_nt |J θ̇|² is what M holds, the velocity term is the platform's m_nt p̈ through Jᵀ with p̈ = J θ̈ + J_x⁻¹ w, and Q_g = −∂V/∂θ with V = (m_nt + 3 (s − ½) m_fb) g z − g m_LG Σ sin θ_i. The weight is not the share's: (s − ½) m_fb of each pair's weight moves from the elbow to the platform (`weight_shift`), so it acts half at each end, as the D2's does. τ_joint is the joint's friction (Coulomb, smoothed with tanh over `joint.friction_smoothing_rad_s`, and viscous; `effects.joint_friction`) and its stops (springs and dampers beyond the stop angles, `effects.hard_stops`).

**Elastic model** (`effects.joint_elasticity`), 15 states: θ, θ̇, rotor angles φ, rotor speeds, brake deflections. Each joint is a `RotaryJoint`: the gearbox's spring, damper, backlash and efficiency (the [gearbox](#gearbox)) pass τ_out to the arm, and

```text
J_rotor φ̈_i = ripple(τ_motor,i, φ_i) − τ_gear,rotor,i − τ_shaft(φ̇_i) − τ_brake,i
```

with J_rotor the motor's rotor and the gearbox's input inertia. **Rigid model**, 9 states (θ, θ̇, brakes): φ = i θ, and with the torque the motor puts on its arm through a loss-free gearbox with a massless rotor, d_i = i (ripple(τ_motor) − τ_shaft − τ_brake),

```text
(M + diag(λ_i i² J_rotor)) θ̈ = λ ⊙ d + Q_g − m_nt Jᵀ J_x⁻¹ w + τ_joint
```

λ_i the gearbox loss factor on what passes through it (d_i − i² J_rotor θ̈_i), taken at its fixed point (`mech::settled_loss`) as on the other machines. Feedforward: the rigid, loss-free model, τ_motor = (I_b θ̈ + m_nt Jᵀ p̈ − Q_g) / i + J_rotor i θ̈ with θ̈ = J⁻¹ (p̈ − J_x⁻¹ w) and θ̇ = J⁻¹ ṗ (`feedforward_torque_moving`, which the controller uses; `feedforward_torque` is the same at rest). The gearboxes' springs are not in it.

**Static hold, and stability.** At rest each gearbox holds −Q_g,i (with the twist τ / k plus half the backlash in the elastic model). Held by constant motor torques, as the standard suite holds it after a pulse, the D3 is unstable in its vertical mode in the upper part of its range: the stiffness of V − τ θ in the symmetric mode is −1.68 N m/rad at the middle of the default range (868 mm below the shoulders) and +2.64 N m/rad at 1000 mm (`the_vertical_mode_under_constant_torques_is_unstable_high_up`). The drives' position loops hold it; the suite's loss-free configs put the range, the start pose and the cycle 175 mm lower, where it is stable, so that the suite's 10 s energy check measures the integration and not this. Their stops keep their springs and lose their damping. The gearboxes' twist and backlash under the weight put the motors' pose (the setpoint of the machine at rest) off the tool: 0.66 mm at the rim's lower edge between two arms with the shipped 2.25 arcmin (`the_setpoint_slack_covers_the_sag_at_rest`, after 0.5 s at rest). `Machine::setpoint_slack` follows from that: the delta works it out when it is built (`rest_sag`) as the most that each gearbox's twist under its holding torque plus half its backlash either way, all eight combinations, moves the forward kinematics over a grid of the range (5 radii, 24 directions, 9 heights and the bottom, payload on and off), plus a tenth: 0.73 mm on the shipped config, by the same test's comment (0.1 mm on the belt machines, and in the rigid model). The controller lets a path or trajectory start that far from the tool and beyond the range or the envelope, and no further: a pose further from the start than the slack has to lie in the range (`near_start`).

**Forearm inertia** (`effects.forearm_inertia`, on in the shipped config). Each forearm pair is a rigid slender rod from the elbow c_i to the platform p (the two rods of a pair move alike, the platform never turning; their spin about their own axis below). Its kinetic energy (m/6)(|ċ|² + ċ·ṗ + |ṗ|²) is exactly that of m/6 at each end and 2m/3 at its middle, and so is its weight (its centre is the middle). So the model above holds with s = 1/6 and m_nt = m_platform + m_payload + 3 m_fb / 6, plus per leg a point mass m_mid = 2 m_fb / 3 at (c_i + p) / 2:

```text
J_m,i = (J + ∂c_i/∂θ_i e_iᵀ) / 2                 (the middle's Jacobian; e_i the unit vector of arm i)
M    += Σ_i m_mid J_m,iᵀ J_m,i
v    += Σ_i m_mid J_m,iᵀ (J_x⁻¹ w + ∂²c_i/∂θ² θ̇_i²) / 2
Q_g  −= Σ_i m_mid g (J_m,i)_z
```

(`Delta::load_n`, which builds every point mass's share from its Jacobian). With the arms level at the centre the rods translate and both models give the same torque for a vertical acceleration; sideways at 1 m/s the rods' kinetic energy is 0.313 J against the lumped 0.376 J. In the shipped Adept cycle (`sim-cli analyze delta-d3`) the lumped model puts 2.5 % more RMS torque on motor 1 (2.548 against 2.485 N m; peak 7.056 against 6.942 N m) and 1.9 % more on motors 2 and 3 (1.520 against 1.491 N m).

**The rods' spin** (with `effects.forearm_inertia`: the rest of the same rigid body's inertia, so no switch of its own). The parallelogram keeps the plane of a pair through the elbow's axis a_i (fixed, along the base's tangent) and the forearm u_i = p − c_i, so each rod turns about its own axis as that plane does. With σ = a_i · u_i, n = a_i · (u̇_i × u_i) and L = L_b the spin is

```text
s_i = −σ n / (L (L² − σ²)) = g_i · q̇,   g_i = −σ / (L (L² − σ²)) J_u,iᵀ (u_i × a_i)     (J_u,i = J − ∂c_i/∂q)
M += Σ_i I_s g_i g_iᵀ,   v += Σ_i I_s (ṡ_i,0 g_i + s_i J_u,iᵀ (u̇_i × u_i) / L³)
```

by Kane's equations with the rod's angular velocity e × ė + s e (e = u / L) and its angular momentum about its axis I s e; ṡ_i,0 is the spin's rate at no acceleration of the coordinates. I_s is twice `mass.forearm_rod_spin_inertia_kgm2` (the key is one rod's), the kinetic energy I_s s² / 2 (`Delta::add_spin`, `rod_spin`). Where a forearm lies square to its elbow's axis (σ = 0: at the centre, or a leg whose plane holds the platform) its rods do not spin. At (0, 0.1, −0.8) moving 1 m/s square to leg 1's forearm, leg 1's rods spin at 0.1114 rad/s. In the Adept cycle (on y = 0, so leg 1's rods never spin) the 1.3e-5 kg m² per rod change motor 1's peak torque by 3e-4 N m (7.0553 against 7.0549 N m) and the RMS torques by less than 1e-6 N m: negligible, as expected of a slender rod.

**Bending arms** (`effects.link_elasticity`, off in the shipped config), 12 more states after the brakes: the bend δ_i and its rate, then the move y_i and its rate. Each upper arm bends in the plane it turns in; the elbow's angle is θ_i + δ_i, and a spring k_b = 3 E I / L_a (a cantilever's tip deflection F L³ / (3 E I) as a turn about the shoulder) with a damper c_b (`[upper_arm]`) joins it to the arm's root. The arm's tube stays with the root, the elbow and all beyond move with the elbow angle:

```text
I_arm θ̈_i = τ_out,i + g m_arm l_cg cos θ_i + k_b δ_i + c_b δ̇_i + τ_joint,i
M_d(θ + δ, y) (θ̈ + δ̈, ÿ) = Q_d − v_d − (k_b δ + c_b δ̇, k_l y + c_l ẏ)   (of the elbows and beyond, at the elbow angles and moves)
```

and out of that plane the elbow moves by y_i along its axis a_i, on the tube's lateral stiffness k_l = 3 E I / L_a³ with a damper c_l (`upper_arm.lateral_stiffness_n_m`, `lateral_damping_n_s_m`). The elbow is then c_i + y_i a_i: the kinematics take it (the forward and inverse kinematics with the elbows moved, `Legs::forward_moved`, `inverse_moved`), and the platform's Jacobian by the moves is J_x⁻¹ diag(u_i · a_i) (`Legs::jacobians`), so a move pushes the platform only where the forearm is not square to the axis. M_d is 6 × 6: every point mass (platform, rods' middles, the elbow mass on the moves) with its Jacobian in (θ + δ, y), the rods' spin too. The kinematics (tool, condition number, scene, collision bodies) take the elbow angles and moves; the arm angle signal, the stops and the gearbox the joint's. At rest δ = Q_d / k_b and y = Q_y / k_l (three rounds from y = 0; Q_y hardly changes with y). Both dampers' loss is `power.arm_bending`, both springs' energy is elastic energy. The feedforward stays the rigid model's. In the Adept cycle the tracking error grows from 1.13 to 2.28 mm, the dwell error from 0.18 to 0.23 mm, motor 1's RMS torque from 2.508 to 2.534 N m. The moves out of the plane add little: with the lateral stiffness raised from 4e5 to 1e8 N/m the figures stay within 0.5 % (dwell error 0.228 against 0.229 mm; the cycle runs on y = 0, where leg 1's forearm is square to its axis).

**The tube's own share and the elbow's twist** (`effects.arm_tube_inertia`, with `link_elasticity`; off as shipped). The tube bends in the static shape of a cantilever under a tip load, ψ(ξ) = (3ξ² − ξ³)/2, ψ(L) = 1 at the elbow, the single mode consistent with the springs' 3 E I (Rayleigh; `beam::STATIC_SHAPE_MASS`): 33/140 of its mass (∫ψ²) moves with the elbow's bend, so 33/140 m L_a² of its inertia about the shoulder and 3/8 m L_a of its first moment (what its weight drives the mode with, ∫ψ) go from the root to the elbow. The tube is as much of the arm's mass as its inertia allows a uniform tube, m = min(m_arm, 3 I_arm / L_a²), the rest a hub on the shoulder's axis. Its kinetic energy, its sections at s θ' + ψ(s) L_a δ', is m L_a² (θ'²/3 + 2 · 11/40 θ'δ' + 33/140 δ'²) / 2: in θ and the elbow's angle e = θ + δ the root keeps I_arm − 33/140 m L_a² − 2B and is joined to the elbow by B θ' e', B = (11/40 − 33/140) m L_a², which the joints' and the elbows' equations solve together; the arm turned whole keeps both sums. (Moving only the mode's share of the inertia without B, as before, puts the gearboxes' modes some 40 % low.) Out of the plane 33/140 of its mass moves with the elbow's move y, and the elbow block turns with the tube's tip slope, 3/2 y / L_a, about the arm's normal: its twist inertia (`mass.elbow_twist_inertia_kgm2`, plus the forearms' share at the rods' ends, s m_fb (spacing/2)²) counts J (1.5 / L_a)² on y. Default arm (all of it a uniform tube, 0.9 kg): 0.03394 kg m² and 0.135 kg m to the elbow, B = 0.005657 kg m² (the root keeps 0.002743 and 0.045), the lateral mass 0.383 + 0.212 + 0.0064 = 0.602 kg, which lowers the elbows' lateral mode from sqrt(4e5 / 0.383) / 2π = 162.6 Hz to 129.7 Hz. The twist turns the rods' ends at the elbow in opposite senses along the arm; their mean, which the platform follows, stays (to first order the platform does not move). In the Adept cycle with the bending arms the tube's share raises the tracking error from 2.28 to 2.32 mm and the dwell error from 0.229 to 0.235 mm (both as with the earlier shape, to these digits).

*The shape against the exact beam.* Until 22 November the tube took the first exact mode's shape (∫φ² = 1/4, ∫φ = 0.3915, ∫ξφ = 0.2844, tip slope 1.3765) with the static stiffness 3 E I / L, an inconsistent pair. Against the exact Euler-Bernoulli cantilever with the elbow (and out of the plane its twist inertia) at its tip, root clamped (`beam::cantilever_first_frequency`, the characteristic equation; 1.247917 for a tip mass equal to the beam's, as Blevins), it read the arm's modes 0.88 % (in the plane) and 0.82 % (out of it) low on the D3 and D4, 0.98 and 0.95 % on the H4, and the arm's sag under its own weight and the elbow's 2.1 % (D3, D4) and 2.3 % (H4) high: the weight drove the mode with 0.3915 m where the static beam has 3/8. The static shape reads the modes +0.19 / +0.15 % (D3, D4) and +0.25 / +0.235 % (H4, its rods 60 mm apart since 14 December 2026) from above, as Rayleigh does, and the sag exactly (tests `the_tubes_mode_and_sag_are_the_exact_cantilevers`, D3 and H4; `the_exact_cantilever_with_a_tip_mass_has_the_textbook_frequency`). The joint kit's link bending keeps the exact mode with its own modal stiffness (βL)⁴/4 E I / L³, consistent too.

**Resonance** (`Machine::modes`, `resonance_hz`, `mode_shape`; what `effects.shaper_follows_pose` sets the input shaper to). The modes with the motors held by their position loops: per arm the gearbox's spring k_g (with `joint_elasticity`) from the held rotor to the arm's root, the bending spring k_b (with `link_elasticity`) from the root to the elbow, the lateral spring k_l on the elbow's move, the root I_arm and everything beyond the mass matrix M_d at the elbow angles (and moves). The coordinates (roots, elbow angles, moves) with the flexibility per arm K⁻¹ = [[1/k_g, 1/k_g], [1/k_g, 1/k_g + 1/k_b]] and 1/k_l (a rigid spring 0): with M = L Lᵀ (Cholesky) the eigenvalues μ = 1/ω² of the symmetric Lᵀ K⁻¹ L by Jacobi rotations, a rigid connection's μ = 0 left out (`arm_modes`). Each mode's damping ratio is vᵀCv / (2 ω vᵀMv) with C the gearboxes', the bending's and the lateral dampers (the cross terms of a damping that is not proportional left out). 3 modes with the gearboxes alone, 6 with the bending alone, 9 with both; `resonance_hz` is the lowest. Gravity's stiffness (a few N m/rad) and backlash are left out. With rigid gearboxes and arms there is none. The gearbox's k_g is K1, its stiffness for the moves that excite the mode (twists above about 1e-3 rad); with `gearbox_lost_motion` and a non-zero `hysteresis_rad` its small-amplitude stiffness is K1 + σ = 2 K1 ([gearbox](#gearbox)), so a small vibration rings about 41 % higher: on the shipped D3 (which has the hysteresis) at (0, 0, −0.75) m 51.24 / 51.24 / 84.74 Hz become 72.46 / 72.46 / 119.84 Hz (`sim-cli modes delta-d3`). `Machine::modes` reports the large-amplitude K1 (what a shaper for the move's own swing takes), `Machine::modes_small_amplitude` the same modes with K1 + σ (what a shaper for the residual ringing below about 1e-4 rad at the joint takes; the four-arm delta H4 does the same for its arms' four modes, its amplifier's mode unchanged, though it ships with no hysteresis, `the_small_amplitude_modes_stand_sqrt_two_above_the_large_ones_with_hysteresis` in its crate; the other machines return `modes`). At the centre with the arms level the lowest is the platform's sideways mode (twice): the forearms lumped, 38.76 Hz on the bending alone (vertical: 68.39 Hz), 28.14 Hz on gearboxes alone of 35 752.6 N m/rad (the stiffness the config had until 14 November 2026, which the test keeps for its hand calculation). There every forearm is square to its axis, so the elbows' moves ring on their own: lumped sqrt(k_l / (m_elbow + s m_fb)) / 2π = 126.48 Hz three times; with the rods, whose middles also move with the platform, 147.35 Hz for all three elbows moving the same way round and up to 0.3 % more for the two that couple to the sideways modes.

### Signals

`arm.<k>.angle` (rad), `gearbox.<k>.output_torque` (N m; elastic: the spring's torque on the arm, rigid: λ (d − i² J_rotor θ̈)), `kinematics.condition`. Effect views: the [torque breakdown](#torque-breakdown) per motor with inertia = ((M θ̈ + velocity term)_k + i² J_rotor θ̈_k) / i, gravity = −Q_g,k / i, friction = shaft + brake + gearbox loss at the rotor + joint friction / i; the loss powers `power.joint_<k>`, `power.shaft_<k>`, `power.gearbox_<k>`, `power.hard_stops`, `power.other` (ripple), with bending arms `power.arm_bending`; the energies. With bending arms the joint carries the tube and the spring: gravity = −(g m_arm l_cg cos θ + Q_d) / i, inertia the rest of the spring's torque. The joints are offered as rotary friction contacts `joint.<k>` (signals `joint.<k>.friction_speed` in rad/s at the arm, `_coulomb`, `_viscous`, `_stiction` in N m, `_load_scale` 1): the friction view draws their torque over the angular speed up to the motor top speed over the gearbox ratio. Each gearbox warms with `effects.part_heating` (`temperature.gearbox_<k>`) and follows its temperature with `effects.thermal_feedback`.

`Machine::scene_point` is the platform's centre: the machine's frame is the scene's. The scene: base plate, per arm a motor and a gearbox box with a bar turned by the rotor angle, the arm (to its elbow, bent or not) and the two rods of its forearm pair as segments, the platform as a box, the payload under it. The collision bodies are the platform and the payload as boxes, and each forearm rod and each upper arm as a capsule along its drawn segment, of half its drawn width (6 mm for a rod, 20 mm for an arm). An obstacle an upper arm runs into is a crash as any other.

Not modelled: the tube's share of the bending modes beyond its first cantilever mode and its static stiffness 3 E I / L (one shape for both), elasticity of rods and ball joints (no figures published for any product), friction in the ball joints (lumped into the joint friction), the ball joints' cone angles (the stops and the working range stand in), collisions between the links, a fourth axis (see the [D4](#delta-picker-d4)).

## Delta picker D2

Source: [`sim-netlist/src/linkage.rs`](../crates/sim-netlist/src/linkage.rs) (the crate reads its tables into it; a machine file's linkage node of two arms builds the same machine). The planar delta: two arms in the vertical x-z plane, their shoulder axes along y at x = ±R, each with a pair of forearms down to a plate that keeps its orientation (a five-bar whose lower links are parallelograms, as in Codian's D2 or ABB's two-axis FlexPicker). The tool is the plate's centre p = (x, z), z up from the shoulder axes. The equations are the [D3's](#delta-picker-d3) with two legs at φ = 0° and 180° and y = 0; leg i points along s_i x (s_1 = +1, s_2 = −1):

```text
elbow       c_i(θ) = (s_i (e + L_a cos θ), −L_a sin θ)
inverse     x′ = s_i x,  A = −2 L_a (x′ − e),  B = 2 L_a z,  C = (x′ − e)² + z² + L_a² − L_b²,  θ = 2 atan((−B − sqrt(A² + B² − C²)) / (C − A))
forward     the lower of the two points at L_b from both elbows (two circles)
Jacobian    2 × 2: J_x rows u_i = p − c_i, J_q = diag(u_i · ∂c_i/∂θ_i), J = J_x⁻¹ J_q; condition number from the eigenvalues of JᵀJ in closed form
dynamics    m_nt = m_plate + m_payload + 2 (1 − s) m_fb,  M = I_b · 1 + m_nt JᵀJ + m_e (EᵀJ + JᵀE)   (I_b as on the D3)
            v = (m_nt Jᵀ + m_e Eᵀ) J_x⁻¹ w + m_e Jᵀ Σ_i ∂²c_i/∂θ² θ̇_i²,   E's columns ∂c_i/∂θ_i
            rods (effects.forearm_inertia): s at the elbow and 1 − s at the plate both 1/3, m_e = m_fb/6; lumped: m_e = 0
            weight: Q_g,i = g m_LG,w cos θ_i − m_w g J_zi,  m_LG,w = m_arm l_cg + L_a (m_elbow + m_fb / 2),  m_w = m_plate + m_payload + m_fb
```

The joints, the elastic and rigid models (10 and 6 states), the feedforward, the signals (`arm.1/2.angle`, `gearbox.1/2.output_torque`, `kinematics.condition`), the effect views, part heating and the refusals (`error-delta-*`) are the D3's. **Working range**: the band |x| ≤ `workspace.half_width_m` below `top_z_m`, its bottom an arc through both edges at `height_edge_m` and the centre at `height_centre_m` below the top. **Static hold, and stability**: held by constant motor torques the plate's vertical mode is unstable in the upper part of the range, −3.778 N m/rad at the middle of the default range (638.5 mm below the shoulders), +7.428 N m/rad at 788.5 mm; the sideways mode is stable (13.714 and 19.125 N m/rad; the forearms' weight a half at each end). The standard suite's loss-free configs put range, start and cycle 150 mm lower. `Machine::setpoint_slack` is `rest_sag` over 41 columns of the range: 0.340 mm with the shipped SP+ 100 and its 2.25 arcmin backlash (at most 0.287 mm found at rest in the simulation at six poses, `the_setpoint_slack_covers_the_sag_at_rest`). The D2 reports no modes.

The model takes the plate as kept level. The 3D view draws each forearm pair as two rods apart along y, as on the D3; in the plane, a plate on two legs needs a parallelogram in the x-z plane (or a third link) to keep it from turning about y, which real D2s have. The scene: a base beam, per arm a motor and gearbox box with the rotor bar, the arm, the two rods, the plate and the payload; the collision bodies are the plate and the payload. **Forearm inertia** (`effects.forearm_inertia`, on in the shipped configs since 24 December 2026): each forearm pair is a slender rod with the kinetic energy (m_fb/6)(|ċ|² + ċ·ṗ + |ṗ|²), as on the D3; its weight is at its middle either way. Lumped, 2/3 at the elbow and 1/3 at the plate, a sideways 10 m/s² at the centre took 1.00138 N m of each motor against the rods' 0.96257 N m (`a_sideways_acceleration_at_the_centre_takes_the_rods_inertia_worked_out_by_hand`).

Not modelled: elastic links, friction in the ball joints, collisions between links.

## Linear delta

Source: [`machine-delta-linear/src/lib.rs`](../crates/machine-delta-linear/src/lib.rs), with the belt, guide, coupling and motor components of the single axis. The parallel kinematics are the D3's with the arms replaced by carriages on vertical columns (as the Festo EXPT tripod and the Kossel printers); the dynamics are at the D3's level (Codourey 1998, Olsson 2009).

Three columns stand at the azimuths φ_i = 0°, 120°, 240° at the column radius R. Each carries a carriage on a toothed-belt axis; a parallelogram of two rods of length L joins it to a plate of radius r that stays level. The columns stand upright or lean by α = `geometry.column_incline_deg`, positive with their tops towards the machine's axis (a tripod whose columns meet above it), negative away from it. The tool is the plate's centre p = (x, y, z), in a frame with its origin on the column axis at z = 0 and z up (the plate works below 0). h_i is carriage i's travel along its column from z = 0 (upright: its joint's height), x_i = h_i − h_min its place in its stroke. Because the plate never turns, e = R − r, both measured at z = 0.

### Kinematics

```text
column      d_i = (−sin α cos φ_i, −sin α sin φ_i, cos α)
joint       c_i = (e cos φ_i, e sin φ_i, 0) + h_i d_i
constraint  |p − c_i|² = L²
inverse     h_i = q_i · d_i + sqrt(L² − ρ_i²),   q_i = p − c_i(0),   ρ_i = |q_i − (q_i · d_i) d_i|   (carriage above the plate)
forward     the point at L from all three joints (trilateration), the lower of the two
Jacobian    J_x ṗ = J_q ḣ,   J_x rows u_i = p − c_i,   J_q = diag(u_i · d_i),   ṗ = J ḣ,   J = J_x⁻¹ J_q
            J_x p̈ = J_q ḧ + w,   w_i = −|ṗ − d_i ḣ_i|²
```

ρ_i is the plate's distance from column i's joint line; upright (α = 0, d_i = e_z) it is the horizontal distance sqrt((x − e cos φ_i)² + (y − e sin φ_i)²) and h_i = z + sqrt(L² − ρ_i²), the formulas of the vertical machine to the bit (a test compares them).

Upright, raising all three carriages alike lifts the plate alike: the z row of J sums to 1, the x and y rows to 0 (inclined, not: the joints then also move towards or away from the axis). The condition number of J is the signal `kinematics.condition`, judged by `singularity` as on the D3; the default range has up to 3.98 (at its bottom rim, opposite a column), the centre 3.15: a metre of carriage moves the plate further sideways than up.

**Working range** (`Machine::unreachable`): a cylinder of `workspace.radius_m` from `workspace.bottom_z_m` to `top_z_m`; the axis ranges are the box around it. A target outside it (`error-delta-outside-envelope`), out of the rods' reach (`-out-of-reach`), where a rod would stand at a larger angle to its column than `workspace.max_rod_angle_deg` (`error-delta-linear-rod-angle`: ρ_i > L sin of it; upright, the angle from the vertical), where a carriage would leave its stroke from `geometry.carriage_top_m` − `stroke_m` to `carriage_top_m` (`error-delta-linear-carriage-stop`), or with a condition number above `workspace.max_condition_number` (`-singularity`) is refused with its reason.

### Dynamics

**Rod inertia** (`effects.rod_inertia`, on in the shipped configs since 24 December 2026): each rod pair of mass m_rod is a slender rod between its carriage (velocity ḣ_i d_i) and the plate (ṗ), of the kinetic energy (m_rod/6)(ḣ_i² + ḣ_i d_i·ṗ + |ṗ|²): a third of it at each end and m_e = m_rod/6 between them. Its weight is at its middle, half at each end. With D the columns' directions d_i as columns,

```text
m_c  = m_carriage + m_rod/3,   m_nt = m_plate + m_payload + m_rod,   m_e = m_rod/6
m_cw = m_carriage + m_rod/2,   m_w  = m_plate + m_payload + 3 m_rod/2          (what weighs)
M(h) ḧ = F_belt + Q_g − (m_nt Jᵀ + m_e Dᵀ) J_x⁻¹ w − F_guide + F_stop
M = m_c · 1 + m_nt JᵀJ + m_e (DᵀJ + JᵀD),   Q_g,i = −g m_cw cos α − m_w g J_zi
```

Off, the lumped model: a share s (`mass.rod_carriage_share`, default 1/2) of m_rod moves with its carriage and the rest with the plate, m_c = m_carriage + s m_rod, m_nt = m_plate + m_payload + 3 (1 − s) m_rod, m_e = 0. Raised level both give the same; sideways from rest at the centre a 10 m/s² takes 38.322 N of carriage 1 against 41.186 N lumped (`a_sideways_acceleration_takes_the_rods_inertia_worked_out_by_hand`).

V = g (m_w z + m_cw cos α Σ h_i): the carriage's weight acts on its belt with m_cw g cos α, the rest, m_cw g sin α, on its guide. Each column is a belt axis as on the [single axis](#single-axis), upright with its motor at the top: section 1 runs from the motor pulley straight down to the carriage (length span + stroke − x), section 2 from the motor pulley down round an idler and up to the carriage (3 span + stroke + x); the belt pulls the carriage up with T₁ − T₂ and turns the pulley with r (m₂ − m₁), the material forces of the [belt sections](#belt-sections). The guide of each carriage is a [LuGre contact](#guide-friction-lugre). Its load across the rail is what the rods' pull and the carriage's weight have at right angles to the column:

```text
plate        m_nt p̈ + m_e D ḧ = −m_w g e_z − J_xᵀ λ        (force of rod pair i on its carriage: λ_i u_i − m_e p̈)
guide load   G_i = |f_i − (f_i · d_i) d_i|,   f_i = λ_i u_i − m_e p̈ − m_cw g e_z
```

with p̈ = J ḧ + J_x⁻¹ w from the carriages' acceleration in the state (`carriage.<i>.guide_load`, so that the verdicts judge the cycle's highest load). The carriage moves along its column only: its own acceleration loads the belt, not the guide. Upright at rest G_i = |λ_i| ρ_i.

**Moments on the guide.** Where the rod pair's joints stand off the guide's centre by o = a d_i + b e_r + c e_t (`geometry.rod_joint_along_m`, `rod_joint_outward_m`, `rod_joint_tangent_m`; e_t the column's tangent, e_r = e_t × d_i), the pull has the moment M = o × λ_i u_i about it, Mx = M · d_i, My = M · e_t, Mz = M · e_r (Festo's axes; signals `carriage.<k>.guide_moment_x/y/z`, offered only with an offset). Friction on a carriage changes the rods' pull, and with it the load and the friction: by a factor up to 0.08 as shipped (joints in the centre). Where the joints stand so far off that the factor reaches 1 (at a tangential offset of about 0.12 m with the shipped ratings) the carriage jams on its guide like a drawer pulled at its corner, and the config is refused by the offset's key (`LinearDelta::friction_gain`). The catalogue's combination F/F_max + Σ M_j/M_j,max ≤ 1 makes the equivalent load

```text
P_i = G_i + F_max Σ_j |M_j| / M_j,max          F_max = ratings.guide_max_load_n, M_j,max = ratings.guide_moment_x/y/z_nm
```

over the moments that have a rating. P_i is the guide load and the friction's load. The shipped offsets are 0 (an [estimate]: the pull through the centre).

**Friction with the load.** With `effects.load_dependent_friction` the factor x_i of each guide's LuGre force follows P_i while the plate accelerates. That load holds the acceleration the friction itself changes, so x is taken at its fixed point x = G(x) (`scales_at`, `mech::settled_loss`, from the factors at rest): the factors give the friction, the friction the carriages' acceleration (elastic: the carriages' balance with the belts' forces as they are; rigid: the rigid model solved anew, gearbox losses and all), that the plate's p̈ and the guides' load, the load the factors. The factor scales the bristles' force, F = x (σ₀ s + σ₁ ṡ) + b v with ṡ of the levels without load, the viscous b v unscaled; steady that slides at x g(v) + b v. The levels hold for the guide under its preload alone. The stops are springs and dampers beyond the stroke.

**Elastic model** (`effects.belt_stretch`), 25 states: h, pulley angles, rotor angles, their speeds, the guides' friction states, the brakes and the time a belt section has spent without tension (`belt.slack_time`, as on the single axis). The pulley: J_pulley ä = τ_gear,out + r (m₂ − m₁); the rotor as on the single axis, behind the coupling (or gearbox). **Rigid model**, 12 states (h, ḣ, friction, brakes): x = r a, rotor = i a, and

```text
(M + diag(J_pulley / r² + λ_i i² J_rotor / r²)) ḧ = λ ⊙ d + Q_g − (m_nt Jᵀ + m_e Dᵀ) J_x⁻¹ w − F_guide + F_stop,   d_i = i (ripple(τ_i) − τ_shaft − τ_brake) / r
```

λ_i the gearbox loss factor, taken at its fixed point (`mech::settled_loss`) as on the other machines. Feedforward: the rigid, loss-free model, τ_k = (F_k + J_pulley / r² ḧ_k) r / i + J_rotor i ḧ_k / r with F = M ḧ + (m_nt Jᵀ + m_e Dᵀ) J_x⁻¹ w − Q_g and ḧ = J⁻¹ (p̈ − J_x⁻¹ w) (`feedforward_torque_moving`). `rigid_tensions` shares each carriage's force F_k between its two sections so that the belt keeps its length: T₁ = P + F L₂ / (L₁ + L₂), T₂ = P − F L₁ / (L₁ + L₂).

**Static hold.** At rest each belt holds −Q_g,i: at the centre the carriage's weight and a third of the plate's, 22.07 N with the default masses (`the_belts_hold_the_carriages_and_the_plates_weight_through_the_jacobian`). Held by constant motor torques the hanging plate is stable sideways (it rises to second order when two carriages move apart) and neutral in the vertical mode, so the standard suite's loss-free configs keep the default range. The belts' stretch and the couplings' twist put the motors' pose 0.01 to 0.02 mm off the tool at rest; `setpoint_slack` is worked out over a grid of the range as on the D3 (`rest_sag`) and stays at the default 0.1 mm.

**Guide ratings** (`Machine::rating_checks`): `guide-load` per carriage, the highest `carriage.<i>.guide_load` against `ratings.guide_max_load_n`, and `guide-life`, from the damage rate `carriage.<i>.guide_damage_rate` = 3600 |ḣ_i| (G_i / C)³ / 50 km per hour (the catalogue life L10 = (C / G)³ 50 km used up at the carriage's speed, C `ratings.guide_dynamic_load_rating_n`), the life 1 / its mean over the pass, against `ratings.required_life_h`. The generic guide checks follow a tool axis (`axis.<id>.guide_load`), which a carriage is not. The pulley shaft's bearing (`pulley-bearing-life`) and the belt's teeth (`belt-tooth-load`) are judged by the generic checks from `pulley.<i>.radial_load` and the coupling's output torque.

**Part heating** (effects.part_heating): each guide warms with its friction loss `power.guide_<i>`, each belt with its damping loss `power.belt_<i>`, and each gearbox, where a config has one in place of the couplings, with `power.gearbox_<i>` (`thermal_parts`); the 3D view colours the carriage, the belt (and the gearbox) by its rise. A belt is one node: resistance to the air R = 1 / (h · 2 w L) over both sides (h `belt.convection_w_m2_k`, w `ratings.belt_width_mm`, L the loop's length less the teeth in mesh), capacity C = ρ L c_p (`belt.specific_heat_j_kg_k`), time constant R C. With effects.thermal_feedback each guide's viscous friction follows its own temperature, each gearbox's efficiency its own (one `Lugre` and one `Gearbox` per column); the belts' warming changes nothing. With effects.belt_pulley_conduction (on as shipped) the belt also gives heat to its two pulleys through the half wrap π r it lies on each, from its middle through half its thickness: G = 2π r w k / (t/2) in parallel with the air, R = 1 / (h · 2 w L + G) (`belt.thickness_m`, `belt.thermal_conductivity_w_m_k`); shipped, 0.2316 W/K beside the air's 1.0422 W/K (22 %), R = 0.785 instead of 0.960 K/W and τ = 148 instead of 181 s, so the belt settles 18 % cooler under the same loss (test `a_belt_gives_heat_to_its_pulleys_through_the_wrap`). The heat path is quasi-steady: the belt's own conduction time through half its thickness, (t/2)² ρ c_p / k ≈ 20 s, is long against a loop's turn, so each section's face keeps the belt's mean gradient. Pulleys do not warm: they sit in the axis's end housings at the air's temperature; the contact's own resistance (PU on aluminium, some kW/(m² K) against 133 W/(m² K) through the half thickness) is left out.

### Signals

Per column k: `carriage.<k>.height` (m), `belt.<2k−1>.tension` and `belt.<2k>.tension` (N; rigid: the pretension), `pulley.<k>.radial_load` (T₁ + T₂, judged by `gearbox-radial-load`), `carriage.<k>.guide_load` (N), `gearbox.<k>.output_torque` (N m, judged by `pulley-torque`); `kinematics.condition`; `belt.slack_time` (s, elastic model). Effect views: the [torque breakdown](#torque-breakdown) per motor with inertia = r / i ((M ḧ + velocity term)_k + (J_pulley + i² J_rotor) / r² ḧ_k), gravity = −r / i Q_g,k, friction = shaft + brake + gearbox loss at the rotor + r / i guide friction; the loss powers `power.guide_<k>`, `power.shaft_<k>`, `power.gearbox_<k>`, `power.belt_<k>`, `power.hard_stops`, `power.other`; the energies; the friction contacts `carriage.<k>` with their `friction_*` signals; `belt.<i>.stretch`. The six belt sections are offered to the belt view.

`Machine::scene_point` is the plate's centre. The scene: a frame plate, per column a column, its belt loop with motor, pulley and idler (drawn in the plane parallel to x–z through the column), the carriage and the two rods of its pair, the plate and the payload under it. An inclined column's belt loop is drawn upright in its x-z plane with z the travel along the column, then sheared onto the column, (x, y, z) → (x, y, 0) + z d_i: pulleys, belt, carriage and label follow the column, the pulleys' axes stay along y; the column is a strip from its foot to its head. The collision bodies (plate, payload) follow the plate.

Not modelled: elasticity of frame, columns, rods and ball joints; friction in the ball joints; collisions between the links; a fourth axis; the warming of pulleys and the heat from belt to pulley; tooth meshing, tooth jump and belt-span vibration.

## Delta picker D4

Source: [`machine-delta-d4/src/lib.rs`](../crates/machine-delta-d4/src/lib.rs). The [D3](#delta-picker-d3) with a fourth axis that turns the tool about the vertical, as on ABB's IRB 360 with its fourth axis: a fourth motor with its gearbox in the centre of the base drives a telescopic shaft through a cardan (universal) joint, and the shaft drives the tool's shaft in a bearing of the platform through a second cardan joint. The tool pose is (x, y, z, c), c the tool's turn about +z from +x (rad). The arms are the D3's `Delta`, built from the D4's config with the shaft's share of mass added to `mass.platform_kg`: its kinematics, Jacobian, dynamics, forearm rods and their spin, bending arms (in and out of their planes), modes, rest sag, refusals and collision bodies of rods and arms are the D3's, unchanged. The D3 gained one public hook for it, `PlatformDrag` (`Delta::set_platform_drag`): a force on the platform along the line from a fixed point, against its lengthening, added as Jᵀ F to the velocity term of `load_at` (so to the dynamics and the bending arms'; the feedforward, the rigid loss-free model, leaves it out, so that its speed terms stay quadratic in the speed as the time-optimal planner reads them) and moved to the friction part of the torque breakdown; the D3 has none.

```text
shaft       d = p + (0, 0, h) − (0, 0, z_u)     upper joint on the base's axis at z_u = shaft.upper_joint_z_m, lower one h = lower_joint_offset_m above the platform
            L = |d|,  β = angle(d, −z),  ψ = atan2(d_y, d_x)            length, the bend of both joints, the bending plane's azimuth
cardan      tan χ = tan φ / cos β,  χ′/φ′ = cos β / (1 − sin²β cos²φ)   one joint, φ and χ from the bending plane (the input yoke's pin in it at φ = 0)
pair        tan φ_out = cos β tan χ = tan φ                            the second joint, yokes of the intermediate shaft in phase: undoes the first
tool        J_c c̈ = τ_gear + τ_bearing,  J_c = J_tool + J_payload + J_s
arms        the D3's, with m_platform + r_s m_s at the platform, and Jᵀ F, F = −f(L̇) u, u = d / L, L̇ = u · ṗ (the telescope's friction)
```

**Why the pair cancels.** A single cardan joint bent by β turns its output unevenly, between cos β and 1/cos β of the input's speed, twice per turn. The D4's motor shaft and the tool's shaft are both vertical (the parallelograms keep the platform level), so the two joints are bent by the same β in the same plane: the Z arrangement. With the yokes of the intermediate shaft in phase the second joint undoes the first, and the tool turns exactly as the gearbox's output, c = θ_out, at any pose and while the platform moves. Only the shaft between the joints turns unevenly: the signal `shaft.speed` is the tool's speed times cos β / (1 − sin²β cos²(c − ψ)) (the platform's own motion adds a part to it that is left out). Its spin inertia J_s counts at the tool's speed: its mean over a turn would be J_s (1 + cos²β) / (2 cos β), 1 % more at 30° and of a part that is 1 % of J_c. Yokes out of phase (by 90°) would double the unevenness at the tool; that is a fault of assembly, not modelled.

**The tool's joint** is a `RotaryJoint` ([`joint.rs`](../crates/sim-components/src/joint.rs)): motor 4's own `[motor.4]` and `[gearbox.4]` over the shared tables (`catalog::motor_config`, as its drive and verdicts read them: a 1FK2104-4AF on an NRB060-04-8), brake and ripple as on the arms, the tool bearing's friction (`[tool]`, effects.joint_friction), no stops (the turn is endless; `axis.c.min_angle_deg`/`max_angle_deg` are the controller's range). Rigid (effects.joint_elasticity off) the rotor turns with the tool times the ratio, with the gearbox's efficiency as on the arms; elastic, rotor and tool are two bodies behind the gearbox's spring, and with effects.shaft_torsion the shaft's torsional stiffness is in series with it, 1 / (1/k_gear + 1/k_shaft), damped by the shaft's `torsional_damping_nm_s_rad` (the shaft is the softer by far: 500 against 8251 N m/rad), in series with the whole gear as a lever-1 converter (`transmission::Converter`): with effects.gearbox_lost_motion it stretches over the band too, and the hysteresis is the series spring's. **The gearbox's output as a body** (effects.tool_gearbox_body, off as shipped; it needs `joint_elasticity` and `shaft_torsion`): the planet carrier and output flange J_o (`tool.gearbox_output_inertia_kgm2`, 1e-4 kg m², an [estimate]) sit between the gearbox's spring and the shaft's. The catalogue's inertia at the input holds it as J_o / i², so that much leaves the rotor (a J_o / i² not below `gearbox.inertia_at_input_kgm2` is refused) and the chain's inertia is the same with the body as without it:

```text
J_o θ̈_o = τ_gear(rotor, θ_o) − τ_s          τ_s = k_s (θ_o − c) + c_s (θ̇_o − ċ)     the shaft's torque
J_c c̈   = τ_s + τ_bearing                    the gearbox keeps its own stiffness, damping, band and hysteresis
rotor held: J_o J_c λ² − (J_c (k_g + k_s) + J_o k_s) λ + k_g k_s = 0
```

Two modes: the tool's (the series spring's as J_o → 0) and the gearbox's against the shaft's spring. As shipped with the switch on (`sim-cli modes delta-d4`): 40.93 Hz at 2.26 % damping, and 1488.8 Hz with a damping ratio of 2.71, overdamped. The shaft's spring and J_o's kinetic energy are stored, the shaft's damping is booked with the gearbox's loss.

The tool's torsional mode with the motor held, √(k/J_c), is among `Machine::modes`: by hand 41.07 Hz with the payload (2.1 % damping) and 75.77 Hz without (3.8 %), as shipped 40.93 Hz (2.0 %) and 74.89 Hz (3.7 %). `resonance_hz` and `mode_shape` stay the arms' (what an input shaper on the path is for). States: the D3's, then c, ċ, (rotor angle and speed, elastic), brake: 3 or 5 more, and the body's angle and speed with effects.tool_gearbox_body.

**Each arm's own drive.** Each arm reads its own `[motor.<id>]`, `[gearbox.<id>]` and `[parts.<id>]` (ids 1 to 3) over the shared tables (`catalog::motor_config`); without them the three share `[motor]` and `[gearbox]`. Each arm's modes take its own gearbox.

**Coupling to the arms.** Nothing turns the parallelograms, so the shaft acts on the arms only through its weight (effects.shaft_mass: `shaft.platform_share` of `shaft.mass_kg` at the platform, the inner shaft and the lower joint; the outer tube hangs from the upper joint) and through the telescope's sliding friction (effects.telescope_friction, `shaft.slide_friction_n` Coulomb, smoothed over `slide_friction_smoothing_m_s`, and a viscous part), a force along the shaft against its lengthening which the arms take through Jᵀ. The torque the shaft passes and the joints' bending moments on the platform do no work on the arms: the platform cannot tilt or turn. The shaft's own swing about the upper joint is not counted (as the D3's lumped model leaves out the forearms' turning).

**Signals** beyond the D3's: `tool.angle`, `gearbox.4.output_torque` (judged by the common `gearbox-*` checks of motor 4 against `[ratings.4]`), `shaft.length`, `shaft.cardan_angle`, `shaft.speed`, and in the effect views `motor.4.torque_*`, `power.joint_4` (tool bearing), `power.shaft_4`, `power.gearbox_4`, `power.telescope`, `power.other_4`; the energies include the tool's. The tool's gearbox warms as a fourth `gearbox_4`. **Refusals** beyond the D3's: `error-delta-shaft-stroke` (the telescope shorter than `min_length_m` or longer than `max_length_m`), `error-delta-cardan-angle` (a joint bent beyond `max_cardan_angle_deg`); with the defaults every pose the arms reach the shaft reaches too (0.625 m at the top of the centre, 1.020 m at the edge's bottom, at most 43.8° at the top of the edge). **Scene**: the D3's, then the fourth motor, gearbox and rotor bar in the base's centre, the telescope as an outer tube from the upper joint and an inner shaft from the lower one, the two joints, and a bar under the platform turned with the tool. **Collision bodies**: the D3's and the tube and the inner shaft as capsules along them, of half their drawn widths (15 and 8 mm).

**Paths with a turn**: `line,x,y,z,c` (lines work on any number of axes); arcs and splines are on two and three axes only, so they are refused on the D4. Not modelled: yokes out of phase, the cardan joints' friction and play, the shaft's bending and swing. The swing's inertia is what lumping leaves out: against a shaft of two bodies between the joints the arms' torques are at most 0.458 N m off, 5.8 % of the state's largest ([independent reference](validation.md#independent-reference)).

## Arms in tool space (SCARA, six-axis arm)

Source: [`machine-joint-kit/src/tool.rs`](../crates/machine-joint-kit/src/tool.rs), wired in `arm.rs`; the joint machine's side in [`chain.rs`](../crates/sim-components/src/chain.rs). With `kinematics.tool_space` the axes of `scara` and `urdf-arm` are the flange's pose; the joints' dynamics (Newton-Euler on the URDF chain), drives, losses and signals are unchanged, in joint coordinates. Details, refusals and the branch kept by the six-axis inverse: [mechanisms](mechanisms.md#tool-space).

```text
SCARA       x = x1 + L1 cos(q1 + φ1) + L2 cos(q1 + q2 + φ2),  y likewise with sin,  z = z0 + s q3,  c = c0 + q1 + q2 + q4
            cos β = (r² − L1² − L2²) / (2 L1 L2),  β = ±acos (elbow),  q1 = atan2(y, x) − atan2(L2 sin β, L1 + L2 cos β) − φ1,  q2 = β − φ2 + φ1
six joints  (x, y, z) = p_tip(q),  r = (rx, ry, rz) = log(R_tip(q) R_0ᵀ);  Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e,  e = (p* − p, ℓ (r* − r)), J = ∂(p, ℓ r)/∂q,  λ = 1 mm,  ℓ = |p_tip − p_joint2| at the home
speeds      q̇ = J⁻¹ v,  q̈ = J⁻¹ (a − J̇ q̇),  J̇ q̇ = [f(q + h q̇) − 2 f(q) + f(q − h q̇)] / h²,  h |q̇| = 1e-4,  J = ∂f/∂q by central differences
feedforward τ = (M q̈ + h(q, q̇)) / i + J_rotor i q̈   per motor (in joint space the speed terms are left out, as before)
condition   κ = √(λ_max / λ_min) of Jᵀ J (Jacobi rotations): SCARA of ∂(x, y)/∂(q1, q2), six joints of the geometric 6 × 6 (turn rows the angular velocity, × ℓ, not the rotation vector's rate)
```

A redundant arm (fewer axes than joints) takes q̇ and q̈ from central differences of its inverse over 1e-3 of the tool's units, the null space settled by Newton steps to 1e-13 rad (to the rounding of J where that is not reached), so that the feed-forward does not depend on the call before.

The limits of `rx`, `ry`, `rz` (`max_velocity_rad_s` and the rest) act on the rates of the rotation vector, not on the angular velocity: they differ by (θ/2) / sin(θ/2) about the vector's own axis and more across it, so at the home (θ = π/2) a limit of 1.5 rad/s on `rz` allows a spin of 1.91 rad/s. The machine's own checks `tool-angular-speed` and `tool-angular-acceleration` therefore hold the flange's angular speed |ω| and acceleration |dω/dt| (from the geometric Jacobian, `Pose::angular_motion`; signals `tool.angular_speed`, `tool.angular_acceleration`) to the smallest of the picked `rx`, `ry`, `rz` velocity and acceleration limits in the time-optimal plan, which fits them as c·a + b·v + d·v² of the rigid model (exact on a line, whose slerp turns about one axis: |ω| = |J_ω p′| v, |dω/dt| = |J_ω p′| |a|); the checks name the signals `plan.tool.angular_speed` and `plan.tool.angular_acceleration`, and the verdicts judge them on the setpoint's rigid motion (the plan's pose, speed and acceleration through `rigid_checks` once per millisecond), not on the simulated pass (there the gears' ringing alone gave 22 rad/s² on the arm's tool cycle, whose plan holds the orientation): a cycle planned within them passes, one planned faster fails (`the_flanges_angular_limits_are_judged_on_the_planned_motion`). The signals show the simulated values. A cycle timed by `axis_limits` keeps them too (`MotionLaw::spin`, `profile::spin_rates`): a move straight in the rotation vector bounds its speed by |ω| ≤ g₁ ṡ and its acceleration by |dω/dt| ≤ g₁ |s̈| + g₂ ṡ² (g₁, g₂ the most |J ṙ| and |d(J ṙ)/ds| along it, sampled at 65 places; half the acceleration limit at most for g₂ ṡ²), then the acceleration raised while the move's own |dω/dt| = |J ṙ s̈ + d(J ṙ)/ds ṡ²| (the two as vectors, at 1024 times of the profile) stays within the limit, a slerp of `path::plan_within` (also on the arm on a track, whose rotation vector follows its track axis) by the angle over its length. At the home a pure 0.5 rad turn on rz spins at 1.351 rad/s: the rz limit binds there, as the flange turns at |J e_z| = 2√2/π = 0.900 of the rate across its rotation vector; 0.5 rad on rx and rz at once spun at 1.91 rad/s without the flange's limits and keeps 1.499 rad/s and 7.99 rad/s² with them (`the_flanges_spin_on_a_move_uses_its_limits`); moves of the place alone are timed as before (`a_reorientation_timed_by_the_axis_limits_keeps_the_flanges_angular_limits`).

**Link bending** (`effects.link_bending`, the arms only; off as shipped). Each link with a section in `[link_bending]` bends as a cantilever from its joint to the next (the flange after the last) in a first mode close to the Euler-Bernoulli one (the simplest form, to read the equations by; the shapes the model takes are below), in the plane its joint turns it in (across = axis × along), one state d (its tip's deflection) and its rate per link, after the joint machine's states (`chain::Mechanism::flex_modes`, `beam::cantilever_mode`):

```text
E I = E π (D⁴ − d⁴) / 64,   L the link's length,   m its URDF mass (spread evenly)
k_mod = 1.875104⁴ / 4 · E I / L³ = 3.0906 E I / L³,   c = 2 ζ sqrt(k_mod m_mod)
m_mod d̈ + c ḋ + k_mod d = Q_g − ṗ                   (one-way; m_mod, Q_g and p below)
```

turn = along × across. The bodies beyond the link ride on its tip whole, with their turning inertia (`field`; below; those a parallelogram's bar holds move with the tip without turning, see "Bending links with bars"), and m_mod is the diagonal of M_d at zero joints (m / 4 and everything beyond, a swinging payload as if fixed where it hangs). So a link alone rings at the Euler-Bernoulli frequency 1.875104² / 2π · sqrt(E I / (m L³)) (a 60 × 4 mm steel tube of 0.8 m and 4.5 kg: 88.96 Hz), and a tip load F bends it F L³ / (3.09 E I), the static cantilever's within 3 %. The bodies' accelerations come from the joints' (central differences over ±1 µs along q̇ and q̈ of `Chain::body_states`). One-way, as the [compliant base](#compliant-base): the joints do not feel the links' bending (two-way with `effects.link_bending_reaction`, below). In tool space the flange moves with each link's tip and turns with its slope, d · across + 1.3765 d / L · turn × (flange − tip), its turn added to the rotation vector through exp and log; in joint space the tool pose is the joints, which the bending does not move (its signals `link.<n>.bend` show it). A link along its joint's axis (the base column) has no bend (shortcut in `arm.rs`). Link bending and parallelogram bars that are bodies of their own (`arm.bars_turns_with`) are refused together: a bar closes a loop the links' cantilever modes do not have. Against the exact beam the one-mode method stands 1.2 to 2.6 % high with a tip mass and up to 15.7 % with a tip inertia (the 4.5 kg tube with J = 0.3 m L² at its tip), which is why it is no longer used, one-way since 22 November and two-way since 23 December: each bend has two shapes (below).

**One-way: a Ritz pair per bend** (since 22 November). One-way (without `effects.link_bending_reaction`) each bend has two modes, w = a ξ² + b ξ³ (ξ = x / L): a Ritz pair over the cantilever's static shapes under a tip force and under a tip moment. Its K = E I / L³ [[4, 6], [6, 12]] (∫ w″ v″) and M from `modal` at zero joints in the raw shapes (the own body m ∫ w v: [[1/5, 1/6], [1/6, 1/7]]; the tip moves by a + b and turns by (2a + 3b) / L; the own body's share ∫ w = a/3 + b/4) give det(K − ω² M) = 0, and the two eigenvectors become the modes (`Arm::ritz`), uncoupled at zero joints in mass and stiffness, so each runs one-way on its own: the lower scaled to a tip deflection of 1 (`link.<n>.bend`), the higher to ∫ w² = 33/140 (`link.<n>.bend_2`; across the plane `bend_across`, `bend_across_2`). The pair spans the static shapes, so a tip force, a tip moment or the link's own weight bend its tip as the exact beam (the 60 × 4 mm tube under its weight: 48.506 µm, the sum of both modes' tips; the exact mode alone gave 49.16 µm), and the lowest frequency is the exact beam's with what the link carries within 0.48 %: +0.475 % bare (89.381 Hz against 88.958 Hz; the Ritz bound for x², x³), at most +0.11 % with anything at the tip, over tip masses 0 to 3 m and tip inertias 0 to 0.3 m L² (`the_bend_modes_lowest_is_the_exact_beams_over_tip_masses_and_inertias`). The second is an upper bound, not the beam's second mode (880.6 Hz for the bare tube, whose second mode is at 557.5 Hz). The exact first mode with the static shape (the pair first considered) would stand 1.4 % high at a tip inertia of 0.1 m L² and 3.9 % at 1 m L². `link.<n>.bend` is now the first mode's coordinate, its tip's share of the deflection; the tip's deflection is the two coordinates weighted by their tips. Two-way the pair is not left free: beside its joint two shapes let the joint turn without moving what the link carries, and on that small inertia the gearbox's efficiency (its smoothed switch between driving and driven under load) acts as a damper too stiff for the integrator: on the six-axis arm with gravity, elastic gears and the links two-way in their planes the largest eigenvalue of the state's rates grew from 5.0e4 to 3.4e5 1/s (RK4 holds to some 1.8e5 at the 15.6 µs step; 2.1e4 with `gearbox_efficiency` off), and the arm drifted 5.9e-6 rad in a second at rest. So two-way the second shape follows the first (below).

**Directions** (`link_bending.directions`, shipped `["in_plane"]`, the model above). `out_of_plane` adds the bend across that plane (across' = along × across, turning about along × across' = −across), `torsion` the twist about the link's length: one more first mode each per link, states after the others in the order of the list. The twist is a shaft from the joint, its tip turning by d (rad) about the link's line, stiffness k = G I_p / L, I_p = 2 I = π (D⁴ − d⁴) / 32 (`link_bending.shear_modulus_pa`), its shape growing evenly along the link. Signals `link.<n>.bend_across` (m) and `link.<n>.twist` (rad).

Every mode, the one-way bend in the joint's plane too, takes the bodies beyond its link whole: each rides on the tip, its centre moving by t_k = u + r × (c_k − tip) and turning by r per unit of d (a bend: u = across, r = 1.3765 / L · turn; a twist: u = 0, r = along), its turning inertia counted. The link's own body takes its share: a bend moves its centre by ∫ w = a/3 + b/4 and turns it by 12/L ∫ (ξ − ½) w = (a + 0.9 b) / L, with which its turning inertia has the momentum about its centre that the bend's motion has along a uniform bar (left out until 23 December: a bare link on a soft gearbox then felt a third too little of the joint's turn), a twist half of r and of r × (c − origin). Per mode

```text
p_i   = Σ_k m_k t_ik · v_k + r_ik · I_k ω_k            the mode's momentum (B q̇: B's column j is p at unit speed of joint j)
Q_g,i = Σ_k m_k t_ik · g                               its load by gravity
M_d   = Σ_k m_k t_i · t_j + r_i · I_k r_j  + own       own: a bend m (∫ w² − (∫ w)² − ((a + 0.9 b)² / 12)), a twist J_line / 12 (J_line about the link's line)
```

so that the own body's modal mass is the shape's (m ∫ w², J_line / 3; what a link's URDF inertia has over the uniform bar's m L² / 12 turns with it) and M_d stays positive definite with the joints'. One-way the load is Q_g − ṗ (ṗ by central differences along q̇ and q̈) and the modal mass M_d's diagonal at zero joints. A tube with a tip inertia J twists at sqrt(G I_p / (L (J + J_own / 3))) / 2π: 60 × 4 mm steel (G 8.1e10 Pa), 0.8 m, J = 0.5 kg m², J_own = 3.546e-3 kg m²: 53.2699 Hz, 53.3328 Hz without the tube's share, the exact root of β tan β = J_own / J 53.26988 Hz; a round tube bends alike in both planes.

**Two-way** (`effects.link_bending_reaction`; off as shipped, then all of the above is unchanged to the bit). The modes are coordinates of their own beside the joints, one mass matrix for both (`chain::FlexCoupling`, `Mechanism::flex_coupling`):

```text
T = ½ q̇ᵀ M q̇ + ḋᵀ B q̇ + ½ ḋᵀ M_d ḋ,   V = V(q) − dᵀ Q_g(q) + ½ dᵀ K d
M q̈ + Bᵀ d̈ = τ − h + G                 G_j = ∂(dᵀ Q_g) / ∂q_j = Σ_i d_i Σ_k m_k g · ∂t_ik/∂q_j   (the bent links' weight shift)
B q̈ + M_d d̈ = Q_g − Ḃ q̇ − ½ Ṁ_d ḋ − K d − C ḋ
```

solved together (in the rigid model with the rotors' reflected inertia, in the elastic one behind the gearboxes' springs). Ḃ q̇ and Ṁ_d by central differences over ±1 µs along q̇; ∂t/∂q_j from the bodies' speeds at unit speed of joint j. With those terms T + V changes by the joints' work less the links' damping C ḋ² alone, which the machine reports as `power.link_bending`; T, V and ½ dᵀ K d are in `energy.*`. (Lagrange's terms of second order in the small d, ḋ — the centrifugal stiffening and the gyroscopic terms in ḋ q̇ — are left out; dropping the ½ Ṁ_d ḋ and G as well would leave a drift.) At rest the gears hold the weight less G. The joints feel the bending: the bending link's spring force reaches the joint through B, the motors see it in their following error and excite it through the loop.

**Two-way: the second shape follows** (`Arm::lean`, since 23 December; before, the exact first mode alone with a static coordinate beside it). Each bend has the two shapes w₁ = (3ξ² − ξ³) / 2, the static one under a tip force, and w₂ = (ξ³ − ξ²) / 2, the rest of its span with the one under a tip moment, which leaves the tip where it is and turns it by 1 / (2L); ∫ w₁″ w₂″ = 0, K = E I / L³ · diag(3, 1). Only the amplitudes d of the first shapes (and the twists) are states. The second ones follow as the links' slow modes have them: with M the masses of all shapes at the joints' q (`modal`) and x = D d, K₂ x₂ = ω² (M x)₂ with ω² = (Dᵀ M D)⁻¹ Dᵀ K D, taken twice from D with no second shape (an improved reduced system: O'Callahan, *A procedure for an improved reduced system (IRS) model*, IMAC 1989). `flex_coupling` is then DᵀMD, DᵀKD, DᵀB, DᵀQ_g at that D, whose change with q is in Ḃ, Ṁ_d and in G_j = −∂V/∂q_j (central differences of the bending's potential), so that the energy closes. The part of the weights' load that D's span does not take has no inertia: r = K⁻¹Q − D (DᵀKD)⁻¹ DᵀQ, a static shift of the shapes that moves the tool (`Mechanism::static_shift`, its rate left out) and adds −½ r · Q to the potential, so the links sag as the exact beam under a tip force, a tip moment and their own weight: the 60 × 4 mm tube lying level 48.506 µm (`a_level_link_sags_under_its_weight_as_a_cantilever_does_two_way`). `link.<n>.bend` is d, the tip's deflection, `link.<n>.bend_static` what the weight adds beside it (across the joint's plane `link.<n>.bend_across_static`). The limits: the lowest frequency stands within 0.5 % of the exact beams' over everything the machines carry: one link clamped with tip masses 0 to 3 m and tip inertias 0 to 0.3 m L² at most +0.475 % (bare; `the_bend_modes_lowest_is_the_exact_beams_over_tip_masses_and_inertias`), two tubes on two elastic gearboxes at elbows from −2.6 to 2.6 rad with 0, 5 and 15 kg and tip inertias against the exact boundary conditions of both beams (`two_bending_links_ring_as_the_exact_beams_at_every_elbow`). The higher coupled modes are less exact: over 3000 random pairs of links the second stood within 0.9 % in 95 of 100 cases, more where it lies close to one of the modes left out. The integrator's reach is kept, since the shapes without a state of their own bring no fast mode: the fastest rate of the six-axis arm at rest is 8.0e4 1/s against the 1.78e5 1/s a 15.6 µs step holds (`two_way_bending_leaves_the_arm_within_the_integrators_reach`).

`modes` lists, two-way, the modes of joints and links together with the motors held: K x = ω² M x over the joints (on their gearboxes' stiffness where elastic; held where rigid; passive joints held) and the modes, M of the load (`chain::generalized_modes`: Cholesky, Jacobi rotations), each with its damping ratio from the damped problem (C the gearboxes' and the links' dampers): the eigenvalue λ of M λ² + C λ + K that belongs to the mode (that of the companion matrix [[0, I], [−M⁻¹K, −M⁻¹C]] nearest −ζ₀ω + iω√(1 − ζ₀²), ζ₀ = xᵀ C x / 2ω on the undamped shape, `shapes::eigen_near`), C(ω) of a Maxwell arm taken anew at |λ| until it holds, ζ = −Re λ / |λ| (`chain::matrix_modes_at`; the crane's and the cable robot's `matrix_modes` too). A mode's `hz` stays the undamped ω / 2π of K x = ω² M x, the frequency a shaper that follows the mode takes; |λ| differs from it where C couples modes that lie close (the SCARA's link pair with the links bending two-way: 680.11 and 737.46 Hz undamped, |λ| 687.36 and 729.68 Hz). Taken on the undamped shape that pair was damped 0.0756 and 0.0844 against 0.0741 and 0.0860 of the linearised machine; from the damped problem 0.074087 and 0.085952, the linearised machine's to 3e-7 (`the_modes_are_damped_as_the_linearised_machine_at_the_nut`, every mode; `coupled_modes_are_damped_as_the_damped_problems_roots`: two joints with C not proportional, against the roots of det(M λ² + C λ + K) by Newton's method, 0.10338 where the shape's estimate gave 0.10636). An overdamped mode (ζ₀ ≥ 1), or one whose eigenvalue lies nearer another mode's start than its own, keeps the estimate. `resonance_hz` takes the frequencies alone. A tube of 0.45 kg with 20 kg at its tip on a gearbox of k_g = 2e5 N m/rad, its motor held: joint and link are two springs in series for the tip, L² / k_g + L³ / (3 E I), k_s = 163102 N/m, sqrt(k_s / 20 kg) / 2π = 14.37 Hz; with the tube's own mass the coupled mode is 14.32636 Hz, the exact beam's on that root spring within 0.1 % (one-way the joint rings alone at 19.82 Hz and the tube clamped at 20.73 Hz); let go from straight the tip rings about its static sag, L τ / k_g and the cantilever's M g L³ / (3 E I) + m g L³ / (8 E I), 1.21443 mm, at that frequency.

Without the links two-way an arm (more than one joint, elastic) lists its joints' modes the same way with the motors held, K x = ω² M x over the joints alone on their gearboxes' stiffnesses with the gearboxes' dampers (`JointMachine::held_modes`), beside its links' own bending modes; `resonance_hz`, what `effects.shaper_follows_pose` sets the input shaper to, is the lowest (with the links two-way, the lowest of the coupled modes). Before 15 November 2026 an arm reported no resonance: the two-mass formula, motor and load on the gear with the motor free, is one joint's and stays so. Checks: two joints on 100 and 50 N m/rad with M = [[2, 0.5], [0.5, 1]] kg m² ring at 0.967314 and 1.399712 Hz, uncoupled each at √(k / J) / 2π (`held_joint_modes_are_the_hand_solved_eigenvalues`). On gearboxes of 2e5 N m/rad the palletiser's turret at its arm's full reach reports 5.95 Hz (8.30 Hz at the long move's start; on the shipped ones of 2.5e5 N m/rad `sim-cli modes palletiser` gives 9.17 Hz at the start pose); after the move it rings at 5.30 Hz. The motor is not held rigidly: its cascade holds the rotor with Z = Kp (1 + 1 / (jω Tn)) (Kv + jω) − ω² J, i² Z at the joint in series with the gear's k, which lowers the mode to 5.36 Hz, 1.0 % from the ring (`the_palletisers_turret_rings_at_its_held_mode_softened_by_the_velocity_loop`): the reported mode is the upper bound a stiff loop approaches. The rotor's Coulomb friction T(ω) = T_c tanh(ω / ω_s) adds its describing function, N(V) = 2 / (π V) ∫₀^π T(V cos u) cos u du, as a damper jωN(V) to Z: it grows as the ring dies, holds the rotor ever stiffer, and the amplitude falls by Im k_s / (2 ω M) per second (Krylov and Bogoliubov's averaging): 5.635 Hz by hand over the 3 s after the move against a ring of 5.638 Hz at the shipped gains, 5.330 against 5.344 Hz at Kp 0.4 and Kv 50, checked to 0.5 %. With the gears' mesh friction the ring rises again as it dies away (5.60 Hz over its first 3 s), the turret stuck to its housing for more of each cycle.

One joint (`JointMachine::single_joint_modes`) lists the gearbox's twist x = q − r between the free rotor (J i² at the joint) and the joint beside each passive joint on its own spring (an indexer's table twist), coupled through the load's mass with the joint's rigid motion taken out (the Schur complement M_ss − M_sq M_qs / M_qq over s = (x, p)); a passive joint with no spring of its own (the disc cam's follower gap) is held. Without passive joints this is the two-mass mode, ζ = c / (2 √(k μ)), μ = M J i² / (M + J i²) (before 21 November 2026 its damping was reported 0, and the table twist was missing). With `effects.table_twist` the cam indexer in its dwell lists 98.704 Hz, ζ 0.030 (√(2e5 / 0.52) / 2π, `the_table_twist_is_among_the_modes_with_its_damping`), and `resonance_hz` is that lowest one. `sim-cli modes --shapes` shows beside it the nearest mode of the model linearised with the motors free; at standstill that model holds the smoothed Coulomb friction's slope, μ F / v_s, as a damper, which on the disc cam gives 247 Hz at ζ 0.40 for the reported 364.24 Hz (ζ 0.16 from the gearbox's damper): with the joint's friction off 362.50 Hz at ζ 0.033, with the motor's and the gearbox's efficiency off as well 364.21 Hz. Mid-index the cam indexer's twist couples to the driver: 102.76 Hz at θ = 0, against the 98.70 Hz of the dwell, where the table rings after an index.


The six-axis arm's cycle in tool space (`arm-tool.toml`, the shipped `[link_bending]` estimates, `sim-cli analyze`), m and rad:

| Bending | Path error peak | Path error RMS | Tracking peak | Dwell peak (settling) | Dwell angle peak |
| --- | --- | --- | --- | --- | --- |
| off (shipped) | 2.173e-3 | 1.250e-3 | 2.260e-3 | 1.734e-3 | 2.443e-3 |
| one-way, in_plane | 2.333e-3 | 1.331e-3 | 2.424e-3 | 1.846e-3 | 2.612e-3 |
| two-way, in_plane | 2.330e-3 | 1.331e-3 | 2.432e-3 | 1.854e-3 | 2.625e-3 |
| two-way, all three directions | 2.330e-3 | 1.333e-3 | 2.432e-3 | 1.854e-3 | 2.625e-3 |

The links' own modes (45.2, 78.7, 210.3, 426.6, 993.8 and 3626 Hz at 2 % damping, two to a link, `sim-cli modes` with the bending on one-way) lie above the arm's lowest modes (8 to 27 Hz) and the position loops, so the bending adds 6 to 8 % to the tool's errors and the reaction changes them against one-way by less than 1 % (re-run 27 December 2026, with the friction feedforward shipped since), the other directions by less again: the shipped default stays as it was (bending off, one-way when switched on); two-way is for links soft enough to come near the gears' or the loops' frequencies, and where the bending's energy or its load on the motors matters.

The joints' units are their own (`JointSpec::unit`), no longer the axes': a joint's position signal, its force's unit and whether it has a gearbox output torque follow the joint. The time-optimal planner reads the motors' limits through `feedforward_torque_moving`, so along a line of the tool it slows where a motor reaches its rated speed. Before timing a path as fast as the motors allow, `Controller::plan_path` checks the path as planned within the axis limits: a pose on it the machine cannot go to (a singularity, where the motors would have to turn infinitely fast) is refused with `error-path-range` at once, where the time-optimal timing would slow to a standstill there.

## Tripod

Source: [`machine-tripod/src/lib.rs`](../crates/machine-tripod/src/lib.rs). A 3-RPS platform: three electric cylinders,
each a revolute joint at the base (about the tangent of the base's circle, radius rb), a ball screw leg of length
L_i = L_closed + q_i, and a spherical joint at the platform (radius rp), the joints at t_i = 0, 120, 240 degrees. Each
leg is a joint of `chain::JointMachine` (screw, coupling, friction, stops, motor; rigid and elastic as there). The tool
pose is x = (z, rx, ry); the platform's place follows in closed form:

```text
pose        R = Rx(rx) Ry(ry) Rz(g),  p = (p_x, p_y, z)
constraints e_i . (p + R a_i) = 0   (e_i = (−sin t_i, cos t_i, 0), each platform joint in its leg's plane)
            ⇔ R12 = R21,  p_x = rp (R11 − R22) / 2,  p_y = −rp R21
closed form tan g = −sin rx sin ry / (cos rx + cos ry),  p_x = rp (cos ry cos g + sin rx sin ry sin g − cos rx cos g) / 2,
            p_y = rp cos ry sin g      (second order: p_x ≈ rp (rx² − ry²)/4,  p_y ≈ −rp rx ry / 2,  g ≈ −rx ry / 2)
inverse     d_i = p + R a_i − B_i,  L_i = |d_i|,  u_i = d_i / L_i,  b_i = R a_i
twist       G xi = (q', 0),  G = [u_i, b_i × u_i ; e_i, b_i × e_i],  A = G⁻¹[:, 0..3],  xi = A q'
rates       z' = v_z,  rx' = w_x + tan ry (sin rx w_y − cos rx w_z),  ry' = cos rx w_y + sin rx w_z;  K⁻¹ = S A
forward     chord x += K(home)⁻¹ (q − q(x)), then K(x1)⁻¹ while each step halves the miss; to 1e-13 m
accelerat.  G xi' = (q'' − a0, −c0),  a0_i = (|w_i|² − (u_i · w_i)²) / L_i + u_i · (w × (w × b_i)),  w_i = v + w × b_i,
            c0_i = e_i · (w × (w × b_i));  xi' = A q'' + β,  β = G⁻¹ (−a0, −c0)
platform    M_xi = [[m 1, −[s]×], [[s]×, I_p]],  s = R s_b,  I_p = R I_b Rᵀ   (about the platform centre)
            c = (w × (w × s), w × I_p w),  g = (0, 0, m g, g s_y, −g s_x, 0)
joints      M_q = Aᵀ M_xi A,  h = Aᵀ (M_xi β + c + g),  M_q q'' + h = f      (Aᵀ Cᵀ = 0, Aᵀ Jᵀ = 1)
potential   V = g (m p_z + s_z)
momentum    L = m v + w × s,  H_O = s × v + I_p w + p × L,  first moment m p + s
```

m, s_b and I_b (platform frame, about the centre) sum the platform (`mass.platform_kg`, `platform_inertia_kgm2`)
and, attached, the payload (`mass.payload_kg` at `payload_offset_m` with its own `payload_inertia_kgm2`, by the
parallel axis theorem). Each leg is two more bodies swinging with its direction u, added to M_xi and c + g by d'Alembert:
the rod part (`leg.platform_share` of `leg.mass_kg`, centre `leg.platform_part_centre_m` from the platform joint) at
X = P − c u and the body part (the rest, centre `leg.base_part_centre_m` from the base joint) at X = B + c u, each with
its inertia I_t about its centre across the leg (`leg.*_part_inertia_kgm2`, 0 a point mass; u' = (1 − u uᵀ) d' / L, d' the
platform joint's velocity): m A_pᵀ A_p + I_t A_uᵀ A_u on M_xi and m A_pᵀ (a0 + g e_z) + I_t A_uᵀ u'' on c + g, with
A_u = (1 − u uᵀ) [1, −[b]×] / L, A_p = c A_u (body part) or [1, −[b]×] − c A_u (rod part), a0 the part's acceleration
at ξ' = 0. A `leg.platform_share` outside 0 to 1 is refused. Each part's spin about the leg's own axis is free between
the two joints and nothing excites it. The
constraint forces at the base joints (along e_i) do no work along the platform's admissible motions, so projecting the
Newton-Euler equations with Aᵀ removes them; at rest f = Aᵀ g. Level with the load centred each leg carries m g / (3
u_z); off centre by c the vertical shares are m g (1/3 + 2 c · â_i / (3 rp)).

**Signals**: the screws' per leg; `leg.<i>.from_middle` (q_i − stroke/2), `leg.<i>.swing` (atan2(u_i · r̂_i, u_iz), the
revolute joint's angle from the base's normal), `leg.<i>.cone` (acos(u_i · R e_z)); `platform.condition` (of diag(1,
rp, rp) K⁻¹, which K shares), `platform.x`, `platform.y`, `platform.turn` (p_x, p_y, g) and `platform.pose_error`, the
largest distance of a point of the joint circle from the pure tilt's place, sqrt(|d|² + c² + 2 c |(R0ᵀ d)_xy|), d = (p_x,
p_y, 0), c = 2 rp |sin(g/2)|. **Verdicts**: `tripod-leg-force`, `tripod-leg-stroke`, `tripod-revolute-angle`,
`tripod-cone-angle` per leg and `tripod-parasitic` (with `ratings.parasitic_tolerance_m`). **Refusals**:
`error-tripod-revolute-angle`, `error-tripod-cone-angle`, `error-tripod-singularity`, and the joint machine's
`error-joint-beyond-stop`. **Base**: `frame_momentum` as above with the rotors' spin along u_i (against it as the leg grows), for `base::mount`.

The rotors' gyroscopic moment h u' needs no term: a leg swings in its plane, so u' and the moment lie square to the
trunnion's axis e_i, which its bearing carries (passed to the platform it would be a force along e_i, a constraint
force, A^T of it 0: `the_rotors_turning_with_their_legs_do_not_push_the_platform`); it is in the frame's momentum.
Not modelled: the rods' faces against platform and base (no plates or housings in the config; the revolute and cone
angle verdicts bound the legs' slant), friction and play in the revolute and spherical joints, the joints' and the platform's
elasticity (the legs' screws are the only springs).

## Wafer handler

Source: [`machine-wafer-handler/src/lib.rs`](../crates/machine-wafer-handler/src/lib.rs). The R-θ-Z arm of semiconductor and flat-panel handling: a column lifts (z, motor 3, a ball screw behind a coupling) and turns (θ, motor 1) an arm of two links of equal length L in the horizontal plane. Motor 2 rides on the column and turns the upper arm; a band in the upper arm from a pulley fixed to the column (radius 2 r₁) to one on the forearm (r₁) turns the forearm against the upper arm at 2:1, a band in the forearm from a pulley fixed to the upper arm (r₂ / 2) to one on the effector (r₂) turns the effector against the forearm at 1:2. One motor runs the wrist along the radial line and the effector keeps pointing outwards. The tool pose is (r, θ, z): r the wafer centre's distance from the column's axis along the effector, θ the effector's direction, z the stroke.

```text
coordinates  q = [θ, φ, β, γ]: θ the column, φ the upper arm from the radial line, β and γ the bands' stretch (0 when rigid)
angles       a₁ = θ + φ,  a₂ = θ − φ + β,  a₃ = θ + γ                    upper arm, forearm, effector
wafer        C = L u(a₁) + L u(a₂) + e u(a₃) = (2 L cos φ + e) u(θ)       β = γ = 0; e the effector's length to the wafer centre
reach        r = 2 L cos φ + e,  dr/dφ = −2 L sin φ,  condition 1 / sin φ  (1 with the wrist over the column, ∞ at full extension)
inverse      φ = acos((r − e) / 2 L),  motors i₁ θ, i₂ φ, i₃ z
dynamics     M(q) q̈ + h(q, q̇) = Q,  M = J_c e₀e₀ᵀ + Σ m J_vᵀ J_v + I a_k a_kᵀ,  h = Σ m J_vᵀ (J̇_v q̇)
             J_v = Σ over the segments to a body's centre l n(a_j) a_jᵀ,  J̇_v q̇ = −Σ l (a_j · q̇)² u(a_j)
bands        s₁ = −r₁ β,  s₂ = r₂ (β / 2 − γ);  span tensions T₀ ± k s + c ṡ (0 once a span is slack)
             Q_β = r₁ ΔT₁ − r₂ ΔT₂ / 2,  Q_γ = r₂ ΔT₂;  stored ∫ T over both spans: k s² while both are taut
```

The bodies are the upper arm, the forearm, the effector and the wafer while it is held (each with its mass, its inertia about its centre and its centre on its link's line, `[mass]`), and the column's inertia J_c (`mass.column_inertia_kgm2`: the column's head, motor 2, the shoulder pulley) on θ. h carries the coupling of the two motors: turning at θ̇ pulls the arm outwards, h_φ = −½ ∂M_θθ/∂φ θ̇² (M_θφ is the same at every pose, so no other term at rest), which motor 2 holds; extending during a turn gives the wafer the Coriolis acceleration 2 ṙ θ̇ across its line, which motor 1 takes. M_θθ grows with r² (the wafer's m r², the effector's m (2 L cos φ + c₃)²); M_φφ seen along r, M_φφ / (dr/dφ)², grows without bound towards the full extension. Gravity acts along −z, on the joints' bearings: the plane's motors hold nothing at rest, the Z motor everything it lifts (column, motors 1 and 2, links, effector and wafer: m g lead / 2π).

Motors 1 and 2 drive θ and φ through `RotaryJoint`s (`[joint]`, and `[joint.2]` for the upper arm's stops over it), elastic with `effects.joint_elasticity` (rotor and link two bodies on the gearbox's spring) or rigid (the rotor at i q, its inertia i² J_rotor on the diagonal of M), with friction, efficiency, brake and ripple as on every joint. With `effects.band_elasticity` β and γ are states on the bands' springs (`[elbow_band]`, `[wrist_band]`: the distal pulley's radius, a span's stiffness and damping, the pretension); off, the bands are rigid and the arm has θ and φ alone. The stroke is a `RotaryJoint` on the shared `BallScrew` (`[slide]`, `[screw]`, motor 3's `[gearbox.3]` coupling), elastic or rigid by the same `effects.joint_elasticity`: elastic, the coupling's and the screw's stiffness in series, K = 1 / (1/K_coupling + 1/K_screw) in N/m, is a spring between the rotor (J_rotor, a body of its own) and the column (m, what it lifts): m z̈ = F_gear + stops and friction + weight, J_rotor ω̇ = τ_motor − τ_gear. The screw's stiffness is taken at its softest place in the stroke (`BallScrew::softest_position`, the nut at the far end), or with `effects.screw_stiffness_with_position` at the nut's place ([screw stiffness along the stroke](#screw-stiffness-along-the-stroke)); a `screw.length_m` shorter than the stroke is refused. States: θ, φ (β, γ) and their rates; with elastic gearboxes the two rotors' angles and speeds; the two brakes; then z, ż and the Z brake, and with elastic gearboxes the Z rotor's angle and speed.

**Signals**: `arm.1.angle` (θ), `arm.2.angle` (φ), `gearbox.1.output_torque`, `gearbox.2.output_torque`, `kinematics.condition`, `effector.direction_error` (the effector's angle a₃ less the wafer centre's polar angle: its turn out of the radial line through its wafer, from the bands' stretch; 0 with rigid bands), `effector.direction_error_at_station` (the same while the cycle dwells, else 0), `wafer.acceleration` (the wafer's in-plane acceleration from the arm's accelerations, as the in-plane acceleration that asks the same share of the hold at rest: |a_xy| (g + F/m) / (g + a_z + F/m) on pads and vacuum, |a_xy| on an edge grip), `band.elbow.pretension_share` and `band.wrist.pretension_share` (k s / T₀ of a span from the stretch; with rigid bands ΔT / 2T₀ from the forces G = M q̈ + h the rigid model asks on β and γ: ΔT₂ = G_γ / r₂, ΔT₁ = (G_β + G_γ / 2) / r₁), `joint.z.force` and the screw's; in the effect views the torque parts, losses (`power.band_elbow`, `power.band_wrist`: the spans' dampers) and energies.

**Verdicts** beyond the common ones and the screw's: `wafer-slip` (the highest `wafer.acceleration` against the hold at rest over `ratings.wafer_slip_safety_factor`: μ g on friction pads, μ (g + A p / m) on vacuum pads, `wafer.edge_grip_acceleration_m_s2` on an edge grip; `[wafer]`), `effector-direction` (`effector.direction_error_at_station` against `ratings.direction_tolerance_rad`), `elbow-band-slack` and `wrist-band-slack` (the tension swing against `ratings.band_max_pretension_share` of the pretension). The settling verdicts judge the wafer centre's r and z (`settling`) and θ (`settling-angle`). The `gripper-hold` verdict of `gripper.rs` judges a cup above its part, which gravity pulls off; a wafer lies on its pads, which gravity presses on, so the hold is the machine's own (it takes `gripper::gravity` and the wafer's mass from `mass.payload_kg`). `rigid_checks` gives the time-optimal plan the screw's rows and the bands' swings (linear in the acceleration); `wafer-slip` is no row of it: the wafer's acceleration is a vector's length, and the plan's rows are linear in the acceleration and the speed squared along the path. The shipped cycle is timed within axis limits sized for the hold, and `sim-cli optimise` judges it with every verdict.

**Modes**: with the motors held, the generalised eigenvalues of K and M over the coordinates that move (Cholesky, Jacobi rotations): the bands' K = [[K₁ + K₂/4, −K₂/2], [−K₂/2, K₂]] on β, γ (K = 2 k r²), the gearboxes' stiffness on θ and φ when they are elastic; and the column on its screw, sqrt(K / m) / 2π with the Z rotor held. Shipped (`sim-cli modes wafer-handler`): 16.3, 41.0, 66.3, 144.2 Hz at r = 0.114 m, 15.4, 31.2, 82.9, 133.3 Hz at r = 0.743 m, and the column's 315.2 Hz at every r (at the start pose's lift; it follows the nut with `effects.screw_stiffness_with_position`, on as shipped; 259.4 Hz with the far end's stiffness).

**Shortcuts**: motor 2's rotor counts at its speed against the column (its own spin with the column, J_rotor θ̈, 1.1e-3 N m at the turn's 36 rad/s², is left out); the fit's twist (`Machine::twist_at`, `identify::fit_joints`) takes the gearboxes' spring under the motor's torque, the lift's where its nut is (`Machine::twist`: the screw's far end; the planner's train, `Machine::trains`, takes the pose's, per motor the other joints held and the bands rigid; the dynamics and the modes follow the nut with `effects.screw_stiffness_with_position`, on in the shipped config: the column rings at 305 Hz with the nut 0.1 m from the bearing against 259 Hz at the far end); the wafer is fixed to the effector (its slip is judged, not simulated); the links' centres lie on their lines; the bands' own mass is in the links'.

## Toggle press

Source: [`toggle.rs`](../crates/machine-crank-cam/src/toggle.rs); the mechanism in
[mechanisms](mechanisms.md#crank-and-cam-mechanisms-machine-crank-cam). One motor-driven joint (`chain::JointMachine`,
as every machine of the crate): the crank angle q from the links' dead centre is the joint and the tool axis, so the
motor, gearbox (twist and backlash in the elastic model), drive and checks are the common ones, and the friction
feedforward (`steady_friction`), the time-optimal plan's friction and checks (`rigid_friction`, `rigid_checks`), the
two-mass mode (`resonance_hz`, `modes`) come from the joint machine. No condition number: the tool is the joint.

**Kinematics.** Top pivot O at the origin, x across, z up. Pin P(q) = C + r (cos t, sin t), t = t0 + q; knee
K = (a sin φ, −a cos φ) with φ = atan2(P_z, P_x) − acos((a² + |P|² − c²) / (2 a |P|)) + π/2 (the branch below O-P);
ram x = a cos φ + √(b² − a² sin² φ) below O. Rates from |K − P| = c: φ' = D·P_q / D·K_φ,
φ'' = −(E·E + D·(K_φφ φ'² − P_qq)) / D·K_φ, D = K − P, E = K_φ φ' − P_q; x' = x_φ φ', x'' = x_φφ φ'² + x_φ φ''. The
build refuses a geometry whose four-bar does not close over the joint's range or comes near its own dead point
(|φ'| ≥ 50). The inverse from the ram's distance d above the bottom dead centre: cos φ = (a² + x² − b²) / (2 a x),
φ = ±acos (before, after the dead centre), then the crank on the circle of radius c about K, its assembly the one that
puts it at t0 with the links stretched.

**Dynamics.** Lumped masses: the rod's crank end m_pin at P, the upper link a uniform bar (J = m_up a² / 3 about O,
first moment at a / 2), the knee m_knee (the rod's other end and `toggle.lower_link_knee_share` of the lower link), the
ram m_x (ram, die, the rest of the lower link). M(q) = J_crank + m_pin r² + (m_up / 3 + m_knee) a² φ'² + m_x x'²,
h = ((m_up / 3 + m_knee) a² φ' φ'' + m_x x' x'') q'² + g (m_pin r cos t + (m_knee + m_up / 2) a sin φ φ' − m_x x').
`frame_momentum` gives the same bodies (pin, knee, the bar's centre and its spin about −y, ram, crank, rotor) and the
press force on the ram, so the machine stands on the compliant base as the others of the crate.

**Process force and frame.** d = a + b − x. Without `effects.frame_stretch` F = table(d); with it the frame (stiffness
k) is a massless spring in series and F the root of F = table(d + F / k): on the table's segment i (from d_i, F_i, slope
s_i), F = (F_i + s_i (d − d_i)) / (1 − s_i / k), the first segment on which d + F / k falls. The force acts while the
ram moves down or stands, times clamp(1 + v / v_s, 0, 1) with v = x' q' the ram's speed down and v_s =
`process.smoothing_m_s`: a dwell holds it, and it is gone once the ram rises at v_s (the part springs back). Its torque
at the crank −F x' (`process_torque`, outside the feedforward); the frame's stretch F / k is the signal
`frame.deflection`, and the ram's height above the bottom dead centre `ram.height` = d + F / k; `ram.speed` and `ram.acceleration` are its first and second derivatives, the stretch's included (by differences of F / k over the crank's angle and speed; where the force fades as the ram rises the stretch also follows the crank's speed, so the ram's acceleration takes the crank's jerk, s_w q⃛, which the machine reads with a process force and the frame on, `reads_jerk`). The energy the frame
takes on the way down is lost when the force fades on the way up (no rebound into the drive).

**Loads.** Ram along z: C_b w / b = m_x (ẍ − g) + F, w = x − a cos φ, C_b the lower link's compression. Upper link about
O: across it at the knee T = (−m_up g a sin φ / 2 − J φ̈) / a. Knee: m_knee K̈ = C_a u_a + T n_a − C_b u_b + C_rod u_rod +
m_knee g, u_a = K / a, n_a = K_φ / a, u_b = (R − K) / b, u_rod = (K − P) / c, solved for C_a and C_rod. The links and the
rod are two-force members, so their pins carry the same. Capacity at q: min(F_rated, τ_max / |x'|), τ_max = peak torque ·
ratio · efficiency, at most the gearbox's maximum torque.

**Screw-driven form** (`toggle-press-screw`, `Knee::Screw`). The joint is the nut's travel q (m); the trunnion T = (e, −a)
stands still and the nut is l = e − q_d + q from it, so |K − T| = l(q) gives, with D = K − T,
φ' = l / D·K_φ and φ'' = −(φ'² K_φ·K_φ + D·K_φφ φ'² − 1) / D·K_φ (at the dead centre
φ' = −1/a, x'' = −(1/a + 1/b)). The housing with motor and screw swings by α = atan2(D_z, D_x):
α' = (D × K') / l², α'' = (D × K'') / l² − 2 α' / l. M(q) = J_s α'² + (m_up / 3 + m_knee) a² φ'² + m_x x'²,
h = (J_s α' α'' + (m_up / 3 + m_knee) a² φ' φ'' + m_x x' x'') q'² + g (m_s l_s cos α α' + (m_knee + m_up / 2) a sin φ φ'
− m_x x'), J_s, m_s, l_s = `toggle.screw_swing_inertia_kgm2`, `_mass_kg`, `_centre_m`, m_knee with the nut
(`toggle.nut_mass_kg`). The knee's balance gains −S n, S = (J_s α̈ + m_s g l_s cos α) / l the side force that carries the
housing, n across the screw; its thrust `screw.1.thrust` is solved from the forces and equals the joint's force from the
work, M q̈ + h + F x'. The screw is the [screw axis](#axes-of-the-joint-kit-screw-rack-linear-motor-rotary-table)'s, behind the coupling: i = 2π / lead rad/m, rotor-side
inertia, axial spring with `effects.screw_stiffness_with_position`, preload drag in the joint's Coulomb friction, checks
`screw-*`. Capacity: τ_max i η_s, at most C0a / f_s and the buckling load over its factor, for τ_max of the crank. The
rotor's spin acts on the frame along the screw, against the nut's travel.

**Limits.** The links, the pins and the crank are rigid (only the gearbox or the screw and the frame give); the frame's
stretch is quasi-static (no frame mode); the part's springback is a fade over a speed, not a stiffness; the
side force S on the nut (some 20 N as shipped) is in the forces but not in the nut's life, and buckling and critical
speed are judged with the free end the mounting names, not with the nut as a support (the safe side).

## Arm on a track

Source: [`machine-joint-kit/src/arm.rs`](../crates/machine-joint-kit/src/arm.rs) (`Arm::guide_load`, the rack in `build`), the tool axis in [`tool.rs`](../crates/machine-joint-kit/src/tool.rs); the machine `arm-on-track`, [`urdf/arm-on-track.urdf`](../crates/machine-joint-kit/urdf/arm-on-track.urdf), [`config/arm-on-track.toml`](../crates/machine-joint-kit/config/arm-on-track.toml). The six-axis arm on a carriage whose prismatic joint along x comes first in the URDF chain: the track is a joint of the Newton-Euler model like the arm's, so M(q) couples them both ways (the arm's swing in the track's force, the track's acceleration in every arm joint's torque) with nothing added. The track's joint runs on a pinion and rack behind its gearbox (`[rack]`, the rack axis's `transmission::RackPinion` as a converter), its tooth force `rack.1.feed_force` and the pinion's radial load on the gearbox shaft `rack.1.radial_load` = |F| √(1 + (tan 20° / cos β)²) (`RackPinion::radial_load`, as the machine files' racks).

**Guide blocks** (`[track]`: `block_spacing_m` l, `rail_spacing_m` w; four blocks at (±l/2, ±w/2) of the first joint's frame, its origin between them):

```text
F   = dP/dt + Σ_k m_k g ẑ                    the base's force on the chain (P its momentum; payload with the last body)
M_O = dH_O/dt + Σ_k c_k × m_k g ẑ            its moment about the base's origin (H_O the angular momentum about it)
M   = M_O − o × F,   (F, M) into the carriage's frame (o, R its origin and rotation)
F_y += s F_sep,  M_z += s λ F_x               s = `rack_side` (±1), λ = `rack_lever_m`, F_sep the helical pinion's separating force
R_i = F_z/4 + s_y M_x/(2w) − s_x M_y/(2l)     on the rail, block at (s_x l/2, s_y w/2)
T_i = F_y/4 + s_x M_z/(2l)                    across it
P_i = |R_i| + |T_i|,   axis.j1.guide_load = 4 max_i P_i
```

dP/dt and dH/dt by central differences over ±1 µs along q̇ and q̈ (as the link bending's loads); F_x is the rack's. The motors' rotors are part of what the carriage carries: each spins at its ratio times its joint's speed about its axis, its angular momentum J i q̇ along that axis is in H_O, so dH_O/dt holds the gyroscopic moment (the axis turning with its body) and the reaction of the rotor's own acceleration. The rack on the side s at the lever λ: the helical pinion's separating force F_x tan α / cos β pushes the carriage off the rack, so the blocks' F_y is the chain's plus s of it, and the rack's push at y = s λ turns the carriage by −s λ F_x about z, which the blocks carry. Four times the most loaded block, because the guide verdicts share a load equally among a set of `catalog::GUIDE_CARRIAGES` = 4 and rate the set (`guide-load` against `ratings.guide_max_load_n`, `guide-life` (C/P)³ 50 km over the track's mean speed). Shortcuts: the rack's push along x through the carriage's origin but for its lever λ, the blocks rigid and statically shared; `rigid_guide_loads` is not given, so the time-optimal plan does not keep the guide rating.

**Tool space with the track** (`kinematics.tool_axes = ["j1", "x", …, "rz"]`, `tool::FIRST_JOINT`): the first joint's position is a tool axis of its own ahead of the pose's, its row of the Jacobian (1, 0, …, 0) unweighted, so seven axes for seven joints: not redundant, the track given and the arm solved by the damped least squares above with it where it is. A line moves the track and the flange straight together.

## Winder with dancer

Source: [`machine-winder/src/lib.rs`](../crates/machine-winder/src/lib.rs). A web runs from an unwind roll down over a
dancer roller and up to a rewind roll; both rolls are centre-driven by a servo motor through a gearbox of ratio i; the
dancer is a roller on a vertical slide pushed down by a pneumatic cylinder. The tool axis is the line position L (m), the
web wound onto the rewind since it was empty, which is the web the unwind has paid out since it was full when the dancer
stands in the middle: 0 has the unwind full and the rewind on its core, the roll's capacity π (r_f² − r_c²) / h the other
way round. The axis runs over a stretch of the roll (`roll.run_from_m`, `run_m`; shipped its first 6 m). Of a state the
line position is the mean of the two rolls', ½ (s_u − trim + s_r) (the dancer's trim below); in the rigid model the web's
travel at the dancer roller.

**Rolls.** A roll of web of thickness h gains h per turn, an Archimedean spiral: r = r_c + h φ / 2π (rewind, wound from the
core), r = r_f − h φ / 2π (unwind, paid out from full), and r² = r_c² + h s / π with s the web on it, s(φ) = φ (r_0 + r) / 2.
Its inertia is the web's as a thick-walled cylinder plus core and shaft, J(r) = ½ ρ w π (r⁴ − r_c⁴) + J_core; the motor's
rotor and gearbox input add i² J_m. A roll that gains or loses web where the web moves with its surface gets no torque from
the mass flow, so

```text
unwind   (J_u + λ_u i² J_m) ω_u' = λ_u i (τ_u − τ_f) + T1 r_u        (ω_u in the paying-out sense)
rewind   (J_r + λ_r i² J_m) ω_r' = λ_r i (τ_r − τ_f) − T2 r_r
```

not d(J ω)/dt: the kinetic energy ½ λ v³ per second the web carries from roll to roll (λ = ρ w h) is booked with the
web's transport below. λ_k is the gearbox's factor, η^tanh(P / 0.5 W) on the power P it passes (`effects.gearbox_efficiency`,
as every machine's gearbox; with `effects.thermal_feedback` η and the drag at the gearbox's temperature), τ_f the shaft's
friction, the gearbox's no-load drag (`effects.gearbox_drag`, booked as the gearbox's loss) and, while the drives are
off, the holding brake (`mech::HoldingBrake`, a deflection state per motor). The torque each gearbox passes on,
λ i τ_in, is the signal `gearbox.<motor>.output_torque`.

**Web** (`effects.web_stretch`). Two spans, unwind to dancer and dancer to rewind, each vertical, of length L_k0 + y (y the
dancer's travel down from the middle), each holding M_k of web unstretched; T = EA (L / M − 1) + EA τ_d ε̇ while L > M, 0
while slack (`web.slack_time` counts the seconds). The web carries its strain: what crosses a boundary crosses it at the
strain of the side it comes from,

```text
dM1/dt = v_u / (1 + ε_0) − v_d / (1 + ε_1),     dM2/dt = v_d / (1 + ε_1) − v_r / (1 + ε_2)
```

ε_0 = `roll.wound_tension_n` / EA the strain the unwind roll was wound at, v_d the roller's surface speed; backwards the
upstream side is the other one (the rewind giving off web at the tension setpoint's strain). To first order this is the
span equation L dT2/dt = EA (v2 − v1) + v1 T1 − v2 T2 (+ EA dL/dt); the form in M keeps the web's length exactly. The span
lengths do not change with the rolls' radii (the web leaves each roll over a fixed idler, not modelled), and the web's own
mass in the spans is left out.

**Dancer.** The roller turns with the web, J_d ω_d' = R (T2 − T1) − drag; the slide carries it, m y'' = F_cyl − k_air y + m g
− T1 − T2 − friction + stops, m the slide and roller (`mass.dancer_kg`) and a weight a cycle segment's `payload` hangs on
it (`mass.payload_kg`). The cylinder's force is set to hold the tension setpoint, F_cyl = 2 T_set − m g, the dancer's
weight (with the weight on it) taken off, with the taper T_set = T0 (1 − k (1 − r_c / r_rewind))
(`effects.tension_taper`). Its potential is −(F_cyl + m g) y + ½ k_air y²; while the taper changes F_cyl the loss row
`power.cylinder` = dF_cyl/dt · y books the energy that puts in.

**Rigid model** (`effects.web_stretch` off): the web does not stretch, the dancer stands at y = (s_u − s_r) / 2 and the
roller turns at (v_u + v_r) / 2R. With a_k = b_k ± k_k T_k the surfaces' accelerations (b from the drive, k = r² / J), y'' =
(a_u − a_r) / 2 and R ω_d' = (a_u + a_r) / 2 into the dancer's and the roller's balance give two linear equations in T1 and
T2, solved loss-free and again with the gearboxes' factors.

**Energy.** `energy.*`: the rolls with their rotors, the dancer and its roller; the dancer's weight and the cylinder; the
spans' EA (L − M)² / 2M and the stops. The loss rows: each shaft, each gearbox, the dancer (slide and roller), the web's
damping, the stops, `power.web_transport` (the balance of what the tensions do on the bodies, what the spans store and
what their damping takes, plus the kinetic energy the web carries from roll to roll: ½ λ (v_u³ − v_r³) and the strain
energy the web brings into and out of the spans, T v (ε_in − ε) to first order) and `power.cylinder`.

**Control.** Both motors follow the line position by electronic gearing: `inverse` gives each roll's angle at the radius
of its wound length (2 s / (r_0 + r)), so the speed setpoint is i v / r and the position loop holds the roll on the line.
The torque feedforward (`feedforward_torque_moving`) is the tension's torque and the inertia compensation at that radius,

```text
τ = (J(r) ω' ∓ T r) / i,   ω' = (a ± h ω² / 2π) / r      (unwind −T r and +; rewind +T r and −)
T1, T2 = T_set ∓ J_d a / (2 R²)                            (the roller's inertia between the spans)
```

The dancer's position loop (`dancer.position_loop`), a PI as a winder's technology controller runs it, trims the
unwind: trim = −(Kp y + Kp / Tn ∫ y dt), within ± `trim_max_m_s`, every base step while the drives are on (`after_step`).
The trim's integral, the web it has had the unwind pay out beyond the line, goes into the unwind's wound length in
`inverse`: the unwind runs on the line speed over its radius plus the trim, and its radius follows the web it gave.
Without the loop a roll wound at another tension than the web runs at drifts the dancer at v (ε − ε_0) / 2 (the draw).

**Signals.** The spans' tensions `web.span.<k>.tension`, the highest `web.tension_peak`, `web.slack_ratio` (the minimum
tension over the lower span's), `web.tension_setpoint`, `web.slack_time`; `dancer.position`, `speed`, `load_force`,
`trim_speed`; `rewind.radius_from_speeds` (r_u ω_u / ω_r, as a drive works the radius out); per roll its radius, inertia
ratio now and at the full roll, and the figures of the sizing at both ends of the roll.

**Own verdicts.** `web-tension` (highest span tension, `ratings.web_max_tension_n`), `web-slack` (the minimum over the
lowest, at most 1), `dancer-travel` (`ratings.dancer_max_travel_m`), and per motor: `inertia-ratio` (the full roll's
J / (i² J_m), `ratings.max_inertia_ratio`), `torque-at-full-roll` and `torque-at-core` (the torque of the formula above at
the full roll and at the core, at the line's speed and acceleration of the moment and the tension the span would have
there: the setpoint at that end of the roll plus what the span is off its setpoint now; against `drive.peak_torque_nm`),
`speed-at-core` (i v / r_c, `drive.max_speed_rad_s`) and `tension-torque-at-full-roll` (T r_f / i, `drive.rated_torque_nm`).
A run takes metres of a roll of hundreds; these carry the cycle's line speed, acceleration and tension to both ends, where
the speed is highest at the core and the torque at the full roll. `rigid_checks` gives them for the time-optimal plan
(the dancer's travel: none in the rigid model).

**Modes.** The dancer on the spans with the rolls held, k = EA / L1 + EA / L2 + k_air on the dancer and what it carries;
the roller turning on the spans, R² (EA / L1 + EA / L2) on J_d.

**Stops.** A category 2 stop brakes the line along its path and keeps the web's tension at every radius. A category 1 stop
brakes each motor on its own OFF3 ramp, the same angular deceleration: the surfaces slow in proportion to their radii, so
where the radii differ the rolls part and the web is overloaded or goes slack (tests
`an_emergency_stop_along_the_line_keeps_the_web_within_its_limits`,
`a_stop_on_each_drives_own_ramp_overloads_the_web_where_the_radii_differ`). A category 0 stop takes the torque off and the holding brakes take the rolls within some 50 ms, while the dancer's roller runs on and the web loses its tension: in the middle of the roll down to 0.068 N of its 30 N at least (the same test; it asserts below 0.1 N). What keeps the web from going slack there is the coasting rotors' drag from the stator's iron loss (`effects.iron_loss`, on as shipped: 0.0057 N m per motor at the rated speed, from the shipped motor's printed rated point; the [drive](#drive-and-motor) has the law); with it left out the web went slack for a while, so slack or not is no robust outcome of that stop. Once the drives are off, the holding brakes
keep the rolls and with them the tension; meanwhile the trim takes up what the unwind paid out more than the rewind took
(the dancer's travel), so that enabled again each motor holds where it stands and the dancer's loop brings the dancer
back.

**Drives.** The shipped config has the two Motor Modules of an S120 line-up with a Braking Module (`drive.braking_module`),
each with its own 110 µF of DC link; with `effects.shared_dc_link` (off as shipped, as on every machine) the two share
one link and what the unwind brakes, the rewind takes. On S210 converters of 66 µF the unwind's DC link tripped on
overvoltage under a stream of setpoints at the speed limit, its roll's inertia braked in steps.

## Hexapod with rotary actuators (6-RSS)

`machine-hexapod-rotary` (id `hexapod-rotary`): six cranks on the base, each turned by its motor through a gearbox
(`joint::RotaryJoint` in `chain::JointMachine`, as the arms), each crank's tip joined to the platform by a rod with a
ball joint at both ends. The joints are the crank angles θ_i; the tool pose is the platform centre p and its rotation
vector.

### Kinematics

Crank i turns about the horizontal axis k_i = d_i × z through B_i, d_i its zero direction (horizontal, in its plane):

```text
tip      C_i = B_i + r (cos θ d_i + sin θ z),  t_i = dC/dθ,  t2_i = d²C/dθ²
rod      |P_i − C_i| = L,  P_i = p + b_i,  b_i = R a_i,  u_i = (P_i − C_i) / L
inverse  e = P_i − B_i:  a cos θ + b sin θ = c,  a = e · d_i,  b = e_z,  c = (|e|² + r² − L²) / 2r
         θ = atan2(b, a) ∓ acos(c / √(a² + b²))   ("out" −, "in" +; refused where |c| > √(a² + b²))
rates    A ξ = diag(m) θ',  A row i = (u_i, b_i × u_i),  m_i = u_i · t_i  (the torque arm),  ξ = K θ',  K = A⁻¹ diag(m)
         A ξ' = diag(m) θ'' + s,  s_i = u_i · t2_i θ_i'² − |v + w × b_i − t_i θ_i'|² / L − u_i · (w × (w × b_i))
forward  Newton on the twist from the centre of the tool's box: ξ = A⁻¹ (L − |P_i − C_i|), p += v, R = exp(w) R
```

The torque arm is m_i = e · t_i / L = r √(a² + b²) sin δ / L, δ the closed form's acos: zero at the dead centres δ = 0
and π, where the rod lies in the plane of the crank and its axis. `condition` is the condition number of diag(m)⁻¹ A
with the turns' columns over the platform radius.

### Dynamics

By virtual work in θ (M θ'' + h = τ at the cranks):

- the platform with the payload, one rigid body: mass m, first moment S = R s and inertia I = R I_p R^T about p, s and
  I_p from both bodies' centres of mass (`mass.platform_cg_m`, `payload_cg_m`) and inertias; M_ξ = [m 1, −[S]×; [S]×,
  I], c = (w × (w × S), w × I w), G = (m g, S × g): M += K^T M_ξ K, h += K^T (M_ξ A⁻¹ s + c − G);
- each rod a uniform slender rod as three points, m/6 at C_i and at P_i and 2m/3 at the middle (exact in mass, centre
  and the inertia across; the spin about its own axis, free between two ball joints, is left out), each with its
  Jacobian P in θ and its acceleration a0 at θ'' = 0: M += m P^T P, h += m P^T (a0 − g);
- each crank its inertia about its axis and its weight at `crank.cg_m`: h_i += m_c g r_cg cos θ_i.

The rods' forces (signal `rod.<i>.force`, compression positive): A^T f = W, W the body's required wrench plus each rod's
upper sixth and half its middle at P_i; the test `the_virtual_work_agrees_with_the_forces_along_the_rods` checks that
each crank's torque from M and h equals its own Newton-Euler balance with f_i m_i (to 1e-9).

### Signals and verdicts

Per leg `crank.<i>.dead_centre_angle` (acos(|m_i| / r), 90° at the dead centre), `rod.<i>.force`, `rod.<i>.compression`
(its positive part), `crank.<i>.ball_joint_angle` (asin |u_i · k_i|) and `platform.<i>.ball_joint_angle` (acos(u_i ·
R z)); `kinematics.condition`. The verdicts `crank-dead-centre`, `rod-buckling` (π² E I / L² of the tube over
`ratings.rod_buckling_safety_factor`), `crank-ball-joint` and `platform-ball-joint` judge their peaks; the gearboxes'
output torque (`gearbox.<i>.output_torque`) is judged by the common gearbox verdicts.

## Four-arm delta H4

Source: [`machine-delta-h4/src/lib.rs`](../crates/machine-delta-h4/src/lib.rs) (id `delta-h4`); the plate and its
amplifier in [mechanisms](mechanisms.md#two-part-plate-with-a-rack-and-pinion-amplifier-delta-h4). Four arms at 90°,
arms 1 and 2 carrying plate part A, arms 3 and 4 part B. The parts slide against each other along d = (1, −1, 0)/√2 by
the half slide h each, A at p − h d and B at p + h d; a pinion between racks on the parts turns the tool through a gear
stage, c = κ h, κ = i_p / r_p. The tool is (x, y, z, c).

```text
kinematics  per leg the D3's at q_k = p + σ_k h d (σ = −1 on A, +1 on B);  J_x row k = (u_k, σ_k u_k · d)
dynamics    M(θ) θ̈ = τ_gear + Q_g − v + τ_joint      every body a point with its Jacobian P in θ: m Pᵀ P, m Pᵀ a0, −m g P_z
            the parts m_part + 2 (1 − s) m_fb each (P = J_p ∓ d J_h), carriage and payload at p, the tool I_t κ² ḣ² / 2
```

With `effects.forearm_inertia` the forearms are rods as on the D3 (a sixth at each end, two thirds at the middle, and
their spin). Lumped (off), the split s is the inertia's only, as on the D3: a rod's weight acts at its middle, so the
weight takes (s − ½) m_fb of each pair from the elbow to its plate end (in Q_g and the potential), and the frame
momentum takes the forearms as rods (a sixth at each end, two thirds at the middle); the kinetic energy stays the
split's. Until 21 November the lumped H4 had weight and momentum both at the split, 2/3 at the elbow (test
`the_holding_torque_at_the_centre_is_a_quarter_of_the_plates_weight_and_the_arms_own`: −18.58980 N m at each gearbox
at the centre 850 mm down, −18.60312 before; `the_forearms_weight_is_at_their_middles`: V + g · c along the default
cycle within 1e-6 J). `effects.amplifier_compliance`: the tool is a body of its own on the amplifier's spring, τ_a = k (κ h − φ) +
c (κ ḣ − φ̇), I_t φ̈ = τ_a, the arms feeling −κ J_hᵀ τ_a; with `effects.amplifier_backlash` a dead band in it.

**Arm bending** (`effects.arm_bending`, off as shipped): each upper arm bends as the [D3's](#delta-picker-d3) do with
`link_elasticity`, in its plane on k_b = 3 E I / L_a with a damper and out of it on k_l = 3 E I / L_a³ with a damper, E I
from the arm tube's own dimensions (`[upper_arm]` `tube_outer_diameter_m` D, `tube_wall_m` s, `youngs_modulus_pa`;
I = π (D⁴ − (D − 2s)⁴) / 64). The tube stays with the root at θ; the elbow block, the forearms' share and all beyond move
with the elbow angle e = θ + δ and the moves y along the elbows' axes a_k:

```text
|q_k − c_k − y_k a_k|² = L_b²,   J_x ẋ = J_q ė + J_y ẏ,   J_y = diag(u_k · a_k)
M_d (ë, ÿ) = Q_d − v_d − (k_b δ + c_b δ̇, k_l y + c_l ẏ) − κ P_hᵀ τ_a            (8 coordinates beyond the tubes)
I_arm θ̈ = τ_gear + g m_arm l_cg cos θ + k_b δ + c_b δ̇
```

The springs' energy (k_b δ² + k_l y²)/2 is elastic energy, the dampers' power the loss `arm_bending`. With
`effects.arm_tube_inertia` as well the tube takes its share of the bending in the cantilever's static shape, with the
coupling B and the elbow block's twist, exactly as on the [D3](#delta-picker-d3) (`joint_load_at`, `bend_rates`).

The modes (`Machine::modes`): the arms on their gearboxes, bending springs and lateral springs with the motors held, as
on the D3, plus the amplifier's; `modes_small_amplitude` with the hysteresis's stiffness for the arms. The rods' spin is
in the frame's momentum.

## Five-bar in the horizontal plane (parallel SCARA)

Source: [`machine-parallel-scara/src/lib.rs`](../crates/machine-parallel-scara/src/lib.rs) (id `parallel-scara`). The
[D2](#delta-picker-d2)'s five-bar laid flat in the x-y plane: two arms about vertical axes, each with a forearm pair to
a plate that keeps its orientation; the same kinematics with y for z, the forward solution the point further from the
shoulders. Optional at the plate: a Z stroke on a ball screw (`[z_axis]`, motor 3) and the tool's turn (`[tool_turn]`,
motor 4); tool (x, y[, z][, c]).

```text
M(θ) θ̈ = τ_gear − m_nt Jᵀ J_x⁻¹ w + τ_joint,   M = I_b 1 + m_nt JᵀJ,   I_b = I_arm + L_a² (m_elbow + s m_fb)
m_nt = plate + payload + 2 (1 − s) m_fb + what the plate carries (Z and C units, carriage)
```

With `effects.forearm_inertia` (on as shipped) each pair is the slender rod it is, T = m_fb (v_e² + v_e·v_p + v_p²) / 6 with
the speeds of its elbow and its plate end: s and 1 − s are both 1/3, and with E's columns the elbows' c_i′ the ends'
coupling adds m_fb/6 (EᵀJ + JᵀE) to M and m_fb/6 (EᵀJ̇θ̇ + Jᵀ Σ c_i″θ̇_i²) to the speed's term.

Gravity acts along −z on the joints' bearings and gives the arms no torque; the stroke lifts its carriage, m_z q̈ = F −
m_z g, the turn spins the tool, J_c c̈ = T, both felt by the plane's motors only through their masses in m_nt. With
`effects.joint_elasticity` the stroke and the turn are elastic like the arms' joints: the rotor a body of its own and the
gearbox's spring between rotor and carriage (for the stroke the screw's and the coupling's stiffness in series, N/m) or
tool. The arm's first moment is m c from `mass.upper_arm_kg` and `upper_arm_cg_m`.

**Modes** (with elastic gearboxes): the plane's two, the arms on K = diag(k_1, k_2) against the load's mass matrix at the
pose, det M λ² − (k_1 M_22 + k_2 M_11) λ + k_1 k_2 = 0, damping vᵀCv / (2 ω vᵀMv); the stroke's carriage and the tool on
their gearboxes with their rotors held, √(K / m) / 2π, damping c / (2 √(K m)); lowest first. `resonance_hz` is the
plane's lowest (what a shaper on the path is for). Shipped, at x = −0.04 m on the start pose's line: 46.58 and 48.75 Hz in the plane, 142.24 Hz
and 441.59 Hz (the stroke's screw at the start pose's height, `effects.screw_stiffness_with_position`) (`sim-cli modes parallel-scara`).

## Hexapod (six electric cylinders)

Source: [`machine-hexapod/src/lib.rs`](../crates/machine-hexapod/src/lib.rs) (id `hexapod`); the geometry in
[mechanisms](mechanisms.md#hexapod). A Stewart-Gough platform on six ball-screw cylinders, each a joint of
`chain::JointMachine` (`RotaryJoint` with a `BallScrew`). Tool (x, y, z, rx, ry, rz), the orientation a rotation vector.

```text
inverse   P_i = p + R a_i,  d_i = P_i − B_i,  L_i = |d_i|,  q_i = L_i − L_closed
twist     q̇_i = u_i · v + (b_i × u_i) · w   (rows of J),   forward: Newton on the twist from the home pose to 1e-13 m
dynamics  M_ξ ξ̇ + c + g = Jᵀ f,   q̈ = J ξ̇ + a0,   M_q = J⁻ᵀ M_ξ J⁻¹,   h = J⁻ᵀ (c + g − M_ξ J⁻¹ a0),   M_q q̈ + h = f
```

Each leg is two bodies, as on the [tripod](#tripod): the rod part (`leg.platform_share` of `leg.mass_kg`, centre
`leg.platform_part_centre_m` from the platform joint) and the body part (the rest, centre `leg.base_part_centre_m` from
the base joint), each with its inertia across the leg, turning with u = d / L; each adds m Aᵀ A + I_t A_uᵀ A_u to M_ξ and
m Aᵀ (a0 + g e_z) + I_t A_uᵀ ü to c + g. The payload is a point mass at the platform centre with its own inertia
(`mass.payload_inertia_kgm2`, turning with the platform). The rotors spin along their legs (in the frame's momentum) and turn with them (`effects.rotor_gyroscopic`, off as shipped): a rotor's angular momentum h = J i q' along u turns as u does, so its leg must give it the moment h u'; the base's universal joint carries no moment square to the leg, so the leg passes it to the platform as a couple across its joints, F = h (u × u') / L at the platform joint with its moment b × F (`rotor_gyroscopic`). F is square to the joint's velocity: it does no work. h takes the rotor's speed as i q' (the elastic model's rotor differs by the screw's stretch rate). Checked against the rate of the rotors' momentum in `frame_momentum` to 1e-7 (`the_rotors_turning_with_their_legs_push_the_platform_as_their_momentum_turns`: J i = −0.242132 N m s per m/s, the rotor's 3.8537e-4 kg m² being the motor's with the screw's and the coupling's, the chain's own h; at home moving along x at 0.1 m/s leg 1 gives its rotor 1.840e-3 N m and the platform (0, 3.344e-3, 3.461e-4) N; some 0.04 N and 1.7e-3 N m at the test's twist; the energy holds with it on); on, the default cycle's peak torques move by up to 0.014 % (motor 1), so it is off as shipped.
**Refusals**: `error-hexapod-joint-angle`, a leg steeper than `workspace.max_joint_angle_deg` against the base's or
the platform's normal (the rods checked against both), and `error-hexapod-singularity`. Verdicts: the screws'.
Not modelled: friction and play in the joints. The rods' bodies against the platform's and the base's faces: the config has no plate or joint housing, so no contact; the joint-angle refusal (`workspace.max_joint_angle_deg`, 40°) keeps every accepted pose's legs at least 50° from either face (over the shipped box, 5⁶ poses, the steepest leg stands 41.4° from the base's normal and 47.0° from the platform's, the corners beyond 40° refused).

## Cable robots

Source: [`machine-cable-robot/src/lib.rs`](../crates/machine-cable-robot/src/lib.rs): `cable-planar` (a point-mass
carriage in a vertical plane on 4 cables, tool x, z) and `cable-spatial` (a platform on 8 cables, tool x, y, z, rx, ry,
rz); geometry and statics in [mechanisms](mechanisms.md#cable-robots). Each cable leaves its winch over a swivelling
pulley of radius r and runs straight to its anchor: L = r β + l_f, dL/dP = −u.

**Tensions.** The structure matrix A (columns (u, b × u)) holds a wrench w with A t = w; the tensions are the ones
nearest `cable.reference_tension_n` within `cable.min_tension_n` to `cable.breaking_load_n` / `cable.safety_factor`
(a small QP, `distribute`). A pose whose weight no tensions in the band hold is refused. The time-optimal plan keeps
the tensions of each pose, speed and acceleration in that band (`rigid_tensions_moving`, `tension_band`), with the share
`profile.tension_reserve` of the room kept back.

**Dynamics.** M ξ̇ + c + g = A t. Each winch is a `RotaryJoint` in metres of cable (the drum's radius the lever, its
inertia J / r² at the cable, bearing friction `winch.friction_*`, stops at its capacity). Elastic (`effects.cable_stretch`)
a cable of free length l pulls with t = EA (L − l) / l while taut, the drum with t (1 + (L − l) / (2l)); with
`effects.cable_damping` a damper c / l (`cable.specific_damping_n_s`). Rigid, l = L(pose) and the winches' inertia joins
the platform's through G = −Aᵀ.

**Cable weight and sag** (`cable.mass_per_m_kg` ρ, always in when the key is set; 0 where it is left out). The free span
hangs from both ends: V = ρ g L (z_P − z_E) / 2, at the anchor the force ρ g / 2 (L e_z − (z_P − z_E) u) and its moment.
The sag is the shallow parabola: with w = ρ g, l_h the span's horizontal part and t0 = EA (L − l) / l,

```text
T³ − t0 T² − c / 2 = 0,   c = (w l_h)² EA l_f / (12 L)         the chord tension T, its one positive root (`sagged`)
dT/dt0 = 1 / (1 + c / T³)                                       Ernst's equivalent modulus
W = T² / 2 − c / T,   energy (l / EA) W                          the platform takes T, the drum T L / l − W / EA
```

so a cable is taut at any t0 (slack, it hangs at T = √(c / (2|t0|))). Rigid cables have no sag. W changes with the pose
through c too (since 22 November): at a fixed t0, dW/dc = −1/(2T) (from dT/dc = T / (2 (T³ + c))), so the anchor takes
F = l / (2 EA T) ∇_P c beside T u, with its moment (`sag_pull`). ∇_P c in closed form (`sag_gradient`):
c (2 ∇l_h / l_h + ∇l_f / l_f + u / L), ∇l_f = q / l_f (q from the pulley's centre to the anchor; the swivelling pulley's
centre moves across its plane only), and the cable's direction turning by ∇u = −n nᵀ / l_f + (e_z × u) e_vᵀ / P_u (n its
normal in the pulley's plane, e_v the plane's normal, P_u the anchor's distance from the swivel's axis), l_h = l_f |u_h|;
within 1.2e-14 N of central differences over 202 spatial poses (`the_sags_gradient_is_its_differences`) and within
1e-9 N along the whole spatial cycle (checked once by a run). 1.9e-5 N on the
planar robot at 0.01 kg/m and 100 N, 3.6e-3 N on a spatial cable hanging nearly slack at 0.4 N, against the at-rest
tensions' 1e-11 N. The dynamics, the state at rest and the elastic `forward` take it, so the cables' force is the
gradient of their energy (`the_sagging_cables_pull_is_the_gradient_of_their_energy`: 1.2e-9 N, 1.9e-5 N without it).
The spatial cycle's run takes 6.5 s against 5.0 s without the pull (9.4 s with forward differences). Its figures: the
RMS torques and errors unchanged to their digits; motor 1's peak torque 2.454134 N m without the pull, 2.454051 with
it (2.454135 with the differences, whose force differs by about 1e-11 N: the peak sits on a moment that small forces
shift), the other motors' within 4e-6 N m.

**The run from drum to pulley** (with `effects.cable_inertia`; `frame.run_lengths_m` r, one per cable, [estimate]
0.15 m): each drum sits at D = E + r a, a the winch's direction from the pulley's swivel point E. The run's cable, ρ r,
runs at the drum's speed (a mass at the cable beside the drum's), and the cable paid out is lifted from the drum's
height to the pulley's, h = z_E − z_D = −r a_z: its potential ρ g h l, the drum pulled back by ρ g h (0.049 N at 10 g/m
and 0.5 m; the top drums, over their pulleys, pulled on) and, rigid, the platform by ρ g h u. Until 22 November that
lift was `winch.drop_m` (0 as shipped), apart from the run. In the energy (`the_cables_run_along_with_the_drums`).
With the switch the cable is in the frame's mass, first moment and momentum too (`cable_momentum`): all ρ (capacity +
r) of it, the wound cable at D, the run from D to E moving along it at l', the free length l from E to the anchor P
(the pulley's wrap taken straight) with its points at the share f moving at (1 − f) a + f P', a = l' (P − E) / l, as
the kinetic energy has them: first moment ρ ((capacity − l) D + r (D + E) / 2 + l (E + P) / 2), momentum
ρ (l' (E − D) + l (a + P') / 2), its rate exactly, angular momentum ρ (l' D × E + l (E × (a + P') / 2 + (P − E) ×
(a / 6 + P' / 3))); against 4000 points of each span summed by hand to 1e-9, the first moment moving at the momentum
and the weight at the first moment (testkit), rigid and elastic. The weight's V and the first moment take the same mass
for the span, ρ l (elastic, l the free length, a state; rigid, l = L): V + g · c is the same at any two states to
rounding (1e-12, `the_cables_run_along_with_the_drums`).

**The cables' own inertia** (`effects.cable_inertia`, off as shipped, with ρ). The cable runs along itself at the
drum's speed l': the turns on the drum with it (at the drum's radius, so at l'), the paid-out cable along its run and
span. All of it, the drum's `winch.capacity_m` from its end on the drum to the anchor, is a constant mass ρ · capacity
at the cable beside the drum's J / r² (0.05 kg beside 0.444 kg on the spatial robot, 0.015 kg beside 0.32 kg on the
planar), in the equations of either model, the feedforward and the kinetic energy. In the frame's momentum the cable
on the drum, ρ (capacity − l), also turns with it about h, beside the mass and the momentum of all of it above, so a
base under the robot feels the cables. Since 22 November the switch also
takes the span's swing across itself: the straight span pivots at its exit point, its sections at s / l_f of the
anchor's speed across the cable, so T = μ |v_⊥|² / 2 with μ = ρ l_f / 3: a mass M = μ (1 − u uᵀ) at the anchor that
changes with its place, in the platform's mass matrix (`platform_mass_at`, the feedforward's and the modes' too) and
the kinetic energy. Its velocity terms by Lagrange on the anchor as a particle (`swing_bias`):
F = M (w × (w × b)) + μ' v_⊥ − μ (u' (u · v) + u (u' · v)) − ρ/6 ∇l_f |v_⊥|² + μ (u · v) ∇uᵀ v, μ' = ρ/3 ∇l_f · v,
u' = ∇u v (the gradients of `span_gradients`), with its moment b × F. Tests: the planar robot's mass at the centre
by hand, the swing's power along a motion of the spatial one against its energy's rate to 4.5e-7
(`the_cables_swing_with_their_anchors`), the energy budget closed rigid and elastic. Switched on (along-motion and swing), the spatial cycle's peak
torque goes from 2.4541 to 2.4562 N m (+0.09 %), its tracking error from 0.2045 to 0.2055 mm, its dwell error from
0.0357 to 0.0344 mm; the planar's tracking error from 0.6499 to 0.6502 mm. The run takes 14.7 s against 6.5 s off.
A drum 0.5 m below its pulley moves the spatial peak torque by −0.01 %.
The winches' spin is in the frame's momentum about
`frame.winch_spin_axes`.

The motor angles of a pose (`inverse`) are those of the free lengths that hold the platform at rest there with the
distribution's tensions, l = L / (1 + t / EA), so position setpoints and torque feedforward ask the same pretension.

## Overhead crane

Source: [`machine-overhead-crane/src/lib.rs`](../crates/machine-overhead-crane/src/lib.rs), with the extended model in
[`full.rs`](../crates/machine-overhead-crane/src/full.rs); the machine in [mechanisms](mechanisms.md#overhead-crane-machine-overhead-crane).
A bridge on a runway (x), a trolley on its girder (y) and a hoist winding the rope on its drum; each drive a motor behind
a gearbox with its wheel or drum as the lever (`RotaryJoint` with a `Converter`). The tool is the hook as the drives
place it: x, y and the height the drum's rope gives the empty hook. The rope runs straight from the sheave T = (x_b, y_t,
H) (`crane.rope_exit_height_m`) to the load P:

```text
L = |P − T|,  u = (P − T) / L,  e = L − l                  l the free rope the drum has paid out
t = EA e / l + c / l (L̇ − l̇)  while e > 0, never below 0   (effects.rope_stretch; c with effects.rope_damping)
(m_b + m_t) ẍ = drive_x + t u_x − F_roll,x + stops         m_t ÿ = drive_y + t u_y − F_roll,y + stops
J_drum / r² l̈ = drive_l + t (1 + e / (2l)) + stops         m P̈ = −t u − m g e_z
F_roll = w N tanh(v / v_s),  N = (wheels' mass) g + t (−u_z)   (effects.guide_friction, `crane.rolling_*`)
```

The drives are rigid with the rotors at the axis (i² J_rotor) and the gearbox's loss factor on the power it passes.
`resonance_hz` is the pendulum's 1 / (2π) √(g / L) at the rope's length where the plan stands. At rest the load hangs on
a rope stretched by its weight, l = L / (1 + m g / EA); the motor angles count on the empty hook's weight alone, so the
drum stands still when the payload goes on or off. With `effects.rope_stretch` off the rope is rigid, L = l, its tension
the constraint force.

Five further effects, each its own switch (off as shipped; off, the model above exactly), solved together by one mass
matrix over q = (x_c, y, l, P1 (3) [, d (3)] [, ψ]), M(q) q̈ = f(q, q̇), each point mass adding m Jᵀ J to M and Jᵀ (F − m
J̇ q̇) to f:

- `effects.rope_mass` (`rope.mass_per_m_kg_m` μ): the free rope's material runs off the sheave at the drum's speed, its
  velocity linear from v_A = v_S + l̇ u to v_P, K = μ l / 6 (|v_A|² + v_A · v_P + |v_P|²); the wound rope moves with the
  trolley and the drum's surface, K_w = μ (capacity − l) (|v_S|² + l̇²) / 2; V = μ g [l (H + z_P) / 2 + (capacity − l)
  H]. Lagrange's equations with the growing mass μ l; nothing is booked as loss. `rope.tension` is the drum's end, (m +
  μ l) g at rest, `rope.shortfall` the hook's.
- `effects.hook_block`: the hook block (`crane.hook_mass_kg`) at P1 on the rope, the load at P2 = P1 + d on a sling of
  `crane.sling_length_m` l_s: a spherical double pendulum. The sling is a rope of the main rope's EA and specific
  damping, t_s = EA e_s / l_s + c ė_s / l_s with e_s = |d| − l_s, never below 0 and 0 while e_s ≤ 0: it goes slack when
  the load stands on the floor and the hook block is lowered further, or in a bounce, and takes the jerk when it comes
  taut again in its stretch (its damper, with `effects.rope_damping`, books what that loses as the rope's). At rest it is
  stretched to l_s (1 + m g / EA); a pick hangs the payload plumb under the hook block at that length, or, where that
  is under the floor, stands it on the floor with the sling slack. The load's
  signals are P2's. Lowered further than that, the hook block lands on the payload: its box (0.16 m tall) on the
  payload's (0.4 m), the scene's, its point h = 0.28 m over the payload's, over the payload's box. A one-sided contact on
  the sling's span, d_z ≥ −h: at rest against it a constraint d̈_z = 0 whose push (hook block up, payload down) is
  never negative, solved with the floor's; one coming down lands at the step's end, plastic, the two at one vertical
  speed (the payload's where it stands on the floor, else their common momentum's), booked with `power.other` as the
  floor's landing. Since 21 November 2026 (it passed through before): lowered 1.2 m past the payload's touchdown, the
  hook block rests 0.28 m over it, the rope slack and the floor carrying both, (15 + 250) g = 2598.762 N; the fall's
  114.37 J booked at the landing, no step made energy, and a taut rope lifts it off again
  (`a_hook_block_lowered_beyond_the_sling_lands_on_the_payload`; on the rigid rope the same, and the rope taken in
  lifts the hook block alone, the payload standing where it was: `a_hook_block_on_the_rigid_rope_lands_on_the_payload_and_lifts_off_alone`,
  2 mm of the payload's lift before 22 November). Since 22 November its sides too (`Crane::faces`): with the boxes
  overlapping in height and along a side, h = 0.36 m along x and 0.34 m along y, the same one-sided contact on the
  span's d_x or d_y, resting and landing (plastic, at the common momentum's speed; the top first where both qualify);
  0.5 m/s into a standing payload's side leaves both at 15 x 0.5 / 265 m/s and books 1.769 J
  (`the_hook_block_meets_the_payloads_sides`). Along the faces it rubs with Coulomb friction mu_f N (`crane.hook_block_friction_coefficient`, N the face's push, its power in the floor's row: `the_hook_block_rubs_along_the_payloads_top`); the payload's bottom face too (a payload over the hook block's box, 0 < d_z <= 0.28 m, resting on it or let fall onto it: plastic, the payload put back up on the box's top, `a_payload_let_fall_onto_the_hook_block_lands_on_its_top`). A payload let go (`free`, with the hook block and the floor) stays in the machine as a free body: its span's coordinates are its own, the sling gives no force, its weight and the contacts (the floor, the faces, the floor's and the faces' friction) are the only ones, and its kinetic and potential energy are in the machine's energy, so that letting go books only the sling's elastic energy with the grip (some 2 J for the 250 kg on the 1 m sling at EA 1.44e6 N) and a pick in place nothing. It falls from the grip's place and speed (exact for a constant g), lands on the floor (plastic, the fall's m g h booked with `power.other`: `a_payload_let_go_in_the_air_falls_to_the_floor`) and stands there, a box the hook block meets (drawn as `payload-set-down`); a hook block resting on it stays (it dropped through before, `a_hook_block_on_the_payload_stays_on_it_when_the_payload_is_let_go`), and one lowered onto it from above lands on its top as before. The next pick takes it where it lies when the sling reaches it (the span at most the sling's length: the sling slack, nothing booked). Where it lies within the sling's length along the floor but the sling ends short of it, the pick is refused (`error-pick-out-of-sling-reach`, `a_pick_out_of_the_slings_reach_is_refused_at_the_grip`); one lying further off was set down elsewhere: it is gone, and the load of the pick stands on the floor under the hook block (the cycle's pick station). A cycle whose pick would hold the hook block higher over the floor than the sling is long is refused as it is read, with the segment. The books close through pick, release in the air, fall, rest, a hook block lowered onto it and the re-pick (`the_energy_closes_through_pick_release_fall_rest_hook_block_on_top_and_re_pick`). Without the floor or the hook block the payload leaves with the grip as before. A pick at the grip with the hook block inside the payload is refused in the simulation as the segment is at load (`Sim::pick_refused`); a refusal at the grip is told by `sim-cli run`, the app and Python's `run` (a warning), and an analysis of the cycle ends with it. A set-down
  on a slack rope no longer puts the hook block at the rope's end (28 J made before). A hook block already deeper
  than the payload's top at a pick (hanging under 0.28 m over the payload's point) is neither pushed out, which would
  make energy, nor held in (`a_hook_block_inside_the_payload_at_a_pick_is_neither_pushed_out_nor_held`).
- `effects.joint_elasticity`: each drive the elastic joint of the other machines, the gearbox's stiffness, damping and
  backlash between the rotor (a state) and the wheel or drum. With it on the shipped loops are stable (`sim-cli margins
  overhead-crane --set effects.joint_elasticity=true`): bridge 177.4 Hz, 51.7°, 9.68 dB; trolley 182.8 Hz, 51.0°,
  9.86 dB; hoist 49.5 Hz, 78.2°, 20.68 dB.
- `effects.bridge_skew`: the bridge a rigid girder on two end carriages at x_A,B = x_c ∓ ψ g / 2 (g =
  `crane.bridge_gauge_m`), each with a drive of the bridge's config sharing its command, Q_x = F_A + F_B, Q_ψ = (F_B −
  F_A) g / 2; the wheels' lateral stiffness (`crane.bridge_wheel_lateral_stiffness_n_m`, over
  `crane.bridge_wheelbase_m`) holds the yaw with k_ψ ψ, damped at `crane.bridge_skew_damping_ratio`. The trolley sits at
  x_c + ψ (y − y_c) and its place shares the wheels' load between the two sides.
- `effects.floor_contact`: the standing body (the load's point, or the hook block's) is a one-sided constraint a_z = 0 at
  `crane.floor_height_m` with N ≥ 0, N = −a_z,free / (J_z M⁻¹ J_zᵀ), and Coulomb friction μ_f N
  (`crane.floor_friction_coefficient`, smoothed over `crane.rolling_smoothing_m_s`) iterated with N; the rigid rope
  respects the floor too, and a rope that comes taut lifts the load. A body falling onto the floor runs on through the
  step, which puts it back on the floor at rest (plastic, booked with `power.other`); the constraint holds a body that
  stands still only, so the floor's push does no work.

**Modes** (`Machine::modes`, lowest first): the swing (and with the hook block the double pendulum's upper root), the
modes along the rope with the motors held, and the girder's yaw. Along the rope, down positive: the drum with
`effects.joint_elasticity` (J / r² and the wound rope on the hoist gearbox's k_g), the hook on the elastic rope, the
payload on the sling. The rope linearised at its rest stretch, K = EA / l [L² / l², −L / l; −L / l, 1] on (l, L) and
its damper c / l on L̇ − l̇, its own mass μ l / 6 [2, 1; 1, 2]; the rigid rope ties the hook to the drum. Held rigid
drives hold the drum: the bounce is √(EA / (l m)), 6.77 Hz for the 265 kg at z = 2 m. With elastic drives the travels on
their gearboxes too (the bridge on both carriages' with the skew), the load on its pendulum left behind: as shipped at
z = 2 m the bridge 20.39 Hz, the trolley 79.00 Hz, the hoist and the bounce 197.5 and 6.64 Hz; with the hand
calculations' values (gearboxes of 2e4 N m/rad) 10.49, 41.09, 108.2 and 6.30 Hz. With those values the model linearised with its motors free has
the rotors in and higher figures (the drives at 65.7, 88.0 and 111.0 Hz, the bounce at 11.4 Hz; on rigid drives 12.14 Hz
with drum and rotor free). The held bridge mode is what the config calls the drive's anti-resonance: the shipped
velocity loop (some 4.5 Hz on the rigid drive) does not hold the rotor there.

Left out: the rope's bending at the sheave and the load's own turning (a point mass).

## Crank and cam machines

Source: [`machine-crank-cam`](../crates/machine-crank-cam/src/lib.rs); the mechanisms in
[mechanisms](mechanisms.md#crank-and-cam-mechanisms-machine-crank-cam). Each is one motor-driven joint
(`chain::JointMachine`), so motor, gearbox, drive, friction feedforward, `rigid_checks` and the two-mass mode are the
joint machine's; each can run its electronic cam (`cam.run`, off as shipped: then the config's cycle segments run).
The [toggle presses](#toggle-press), crank-driven and screw-driven, are two more.

**Slider-crank** (`slider-crank`, [`crank.rs`](../crates/machine-crank-cam/src/crank.rs)): x(θ) = r cos θ + √(l² − r²
sin² θ) from the crank's centre, θ = 0 at the outer dead centre. The rod's mass is split at `rod.crank_end_share`:

```text
J(θ) = J_crank + m_pin r² + m_x x'²,   speed term m_x x' x'' θ̇²,   V = g (m_x x sin β + m_pin r sin(θ + β))
```

β = `slider.incline_deg`. The process force (`effects.process_force`, a table over the slider's distance from the outer
dead centre) pushes back while the slider moves outwards, not on the way back: torque −F x'. Rod force, guide load and
crank bearing load are judged (`ratings.rod_max_force_n`, `slider_guide_max_load_n`, `crank_bearing_max_load_n`).

**Rotary knife** (`rotary-knife`, [`knife.rs`](../crates/machine-crank-cam/src/knife.rs)): a roll of radius R with n
blades; in the synchronous zone ±α about each cut the blade runs with the web (slope 1/R), between cuts a VDI 2143 law
takes the rest of the pitch 2π/n − 2α over L − 2Rα of web. The cut brakes the roll with a table over the angle while it
turns forwards.

**Flying saw** (`flying-saw`, [`saw.rs`](../crates/machine-crank-cam/src/saw.rs)): a carriage on a rack; per cut length
it synchronises (speed blended as 3u² − 2u³, v²/(2a) of travel), runs with the material over the cut window W, leaves
it, and returns by `saw.return_law` over the rest, L − 2v²/a − W of material. The cut pushes along the material with a
table over the way into the window.

**Disc cam** (`disc-cam`, [`disc.rs`](../crates/machine-crank-cam/src/disc.rs)): a roller follower on a slide, offset e,
on a disc of base radius r_b; lift s(θ) from VDI 2143 segments, s0 = √((r_b + r_r)² − e²), tan φ = (s' − e) / (s0 + s).
On the disc, N = (m s̈ + F0 + k s + m g) / cos φ, J(θ) = J_disc + m s'², spring and weight torque (F0 + k s + m g) s'.

`effects.follower_lift_off` (off as shipped) lets the follower leave the disc: its lift is s + g with the gap g a passive
joint, and with the guide's Coulomb friction F_f = F_g tanh(v / 1 mm/s) (F_g = `follower.guide_friction_n`), which the model
without lift-off does not have:

```text
(J_disc + m s'²) θ̈ + m s' g̈ + m s' s'' θ̇² + (F0 + k s_f + m g + F_f) s' = τ
m s' θ̈ + m g̈ + m s'' θ̇² + F0 + k s_f + m g + F_f = F_c
F_c = max(0, Q(d) + c_d ḋ),  d = −g,  d = 3.84e-5 Q^0.9 / l^0.8 (mm, N, mm)     Palmgren's roller line contact
c_d = 2 ζ √(Q / (0.9 d) m)   (`follower.contact_damping_ratio`),   energy 9/19 d Q
```

The damper's power and the guide's friction are booked as losses, so the energy budget closes through an impact. Signals
`follower.gap`, `follower.off_disc`; the feedforward takes the follower on the disc.

## Indexing tables (Geneva drive, cam indexer)

Source: [`indexer.rs`](../crates/machine-crank-cam/src/indexer.rs) (`geneva-drive`, `cam-indexer`). A driver steps a
table of n stations on by one per turn and holds it in the dwell. θ = 0 at mid-index; the index runs over |θ − 2πk| < h.

```text
Geneva   λ = sin(π/n),  tan φ = λ sin x / (1 − λ cos x),  φ' = λ (cos x − λ) / (1 − 2λ cos x + λ²),  h = π/2 − π/n
cam      φ = (2π/n) s(u),  u = (x + h) / (2h),  s the modified sine (peak acceleration 5.528, speed 1.760)
load     J(θ) = J_driver + J_t φ'²,  J_t = J_wheel + J_table + m r_s²,  speed term J_t φ' φ'' θ̇²
```

The Geneva's acceleration jumps by tan(π/n) θ̇² at the pin's entry (the driver does not feel it, φ' = 0 there); the pin
pushes the slot with F = T / r. The cam's rollers on the pitch radius r_p take F = T / r_p; with `indexer.cam_radius_m`
R_c the contact leans by the cam's pressure angle, tan α = r_p φ' / R_c, N = F / cos α (signal `indexer.pressure_angle`
only with the key; without it α = 0). In the dwell the locking disc (dwell ridge) holds the wheel within
`indexer.locking_play_rad`. The ring's ω_n² = k / J_s takes the table side's own inertia, the wheel held by the cam.

The table rings on its shaft (`table.stiffness_nm_rad` k, `table.damping_ratio` ζ). By default that ring is worked out
beside the dynamics, x'' + 2ζω_n x' + ω_n² x = −φ'' θ̇², ω_n² = k / J_s, its amplitude A at the index's end settling as
exp(−ζ ω_n t) to `ratings.index_settling_tolerance_m` at the station radius, without acting back. The amplitude and the
settling time are the free decay's own after the index, at every ζ: its largest twist and its last time beyond the
tolerance (the exact solution read off densely, `decay`), so they run on continuously through ζ = 1, where the
envelope's A grows without bound (ω_d → 0). The settling time steps by up to half a period where one more peak of the
ring crosses the band (at the Geneva's 60 a minute and ζ = 0.03: 5.68 ms; the envelope's ln(A / tolerance) / (ζ ω_n)
gives 9.26 ms). With
`effects.table_twist` (off as shipped) the twist x is a passive joint (J_s = J_table + m r_s²):

```text
(J_d + J_t φ'²) θ̈ + J_s φ' ẍ + J_t φ' φ'' θ̇² = τ
J_s φ' θ̈ + J_s ẍ + J_s φ'' θ̇² = −k x − c ẋ,   c = 2ζ √(k J_s)
```

so the ring acts back on the driver and its loop; signal `table.twist`, loss `power.table_twist`; the index error in the
dwell adds |x| at the station radius. The feedforward knows the rigid table.

**Frame momentum** (for a [compliant base](#compliant-base); since 21 November 2026, before none): in the scene's frame
the wheel turns about +y at φ' θ̇ and the table with its twist's rate on top, the parts a point each at the station
radius (n of them evenly round the table: no momentum, their first moment at its centre), the driver and the rotor on
the driver's shaft, the Geneva's crank about −y beside the wheel, the cam's shaft square to the turret's, along z. In
the middle of the index at θ̇ = 2 rad/s with the rotor's 0.01 N m s: Geneva of six 1.1 − 0.02 − 0.01 = 1.07 N m s about
y (1.33 with the twist turning at 0.5 rad/s), cam indexer 0.950186 about y and 0.034 about z
(`the_frame_momentum_is_the_hand_calculated_one`). The table is level as the potential has it (0): its weight does no
work and `testkit::weight_is_at_the_first_moment` has nothing to judge (it asks the first moment to move vertically).

## Axes of the joint kit (screw, rack, linear motor, rotary table)

Source: [`slide.rs`](../crates/machine-joint-kit/src/slide.rs), [`table.rs`](../crates/machine-joint-kit/src/table.rs);
the transmissions in [mechanisms](mechanisms.md#ball-screw). One `chain::JointMachine` joint each.

- `screw-axis`, `rack-axis`, `linear-motor-axis`: M = m (carriage and payload), h = m g sin(`slide.incline_deg`). Screw
  and rack are `transmission::Converter`s behind the gearbox; the linear motor drives the carriage directly, its
  `[motor]` read in N and m (the forcer's mass as the rotor's inertia), its attraction pressing on the guides
  (`axis.x.guide_load`) and adding friction. The slides' presliding is [above](#slide-presliding-friction).
- `rotary-table`: an inertia about z, no gravity torque, behind `table.gear` = "planetary", "strain-wave" or "worm". A
  worm drives with tan γ / tan(γ + ρ') and is driven back with tan(γ − ρ') / tan γ (`WormGear`, the gearbox's back-drive
  ratio); a worm whose back efficiency is not positive locks itself and the table refuses it (`worm.lead_angle_deg`).
  The worm's motor spins about the worm's own axis (`worm.motor_axis`, across z), a planetary gear's rotor about z with
  the table, a strain wave gear's against it.

## Stacker crane, belt conveyor, planar motor, two SCARA arms (joint kit)

One `chain::JointMachine` each; what the machines are: [mechanisms](mechanisms.md#two-scara-arms-on-one-base-dual-scara).

**Stacker crane** ([`crane.rs`](../crates/machine-joint-kit/src/crane.rs)). Joints x, z, y and the passive deflection u of
the mast's top. A body at the height h goes with x + φ(h/H) u, φ(s) = (3 s² − s³)/2, the cantilever's shape under a force at
its top; m_c the chassis, μ the mast's mass per metre, m_t its top, m_l the lift carriage and all on it at s_l:

```text
T = m_c ẋ²/2 + μ/2 ∫(ẋ + φ u̇)² dh + m_t (ẋ + u̇)²/2 + m_l (ẋ + d/dt(φ u))²/2 + m_l ż²/2 + (m_1/4 + m_2) ẏ²/2
V = m_l g z + k u²/2 − u² g/(2H) (m_t 6/5 + μ H 3/8 + m_l G(s_l)),   k = 3 E I/H³,   G(s) = ∫φ'² ds
```

The last term of V is the weights' sinking as the mast leans; a mast that it would topple is refused. Modal mass
33/140 μH + m_t + φ² m_l. With `effects.mast_flex` off the mast is rigid. Signals: `mast.deflection`, `mast.sway` (φ u while the
fork is out, else 0), `mast.stress` = 3 E u e/H² (e half the mast's depth), `travel.adhesion` = F over the driven wheel's
load, its share of the weight less the moment of the inertia forces over the wheelbase. Not modelled: bending across the
aisle, the mast's second shape, the belts' pull on the mast's top, the top guide's play, the shuttle of the wheels.

**Belt conveyor** ([`conveyor.rs`](../crates/machine-joint-kit/src/conveyor.rs)). Joint s, the drum's surface travel, and two
passive slips: b of the belt on the drum, l of the goods on the belt. The belt runs at ṡ + ḃ, the goods at ṡ + ḃ + l̇.

```text
W = C f g (m_R + (m_belt + m_l) cos δ) + μ_h m_h g cos δ         against the belt's motion (DIN 22101; m_h held at the stop)
T1 + T2 = 2 T0,   F = T1 − T2 ≤ F_max = 2 T0 (e^(μα) − 1)/(e^(μα) + 1)            (Euler, Eytelwein)
Ḟ = K (Δv − |v| F_max/EA · artanh(F/F_max)),   K = EA/(R α)      creep F/EA of the drum's speed v, slip at F_max
goods:  F_l = σ l_el, l_el the elastic part of l (Dahl), at most μ m_l g cos δ,   sag between two rollers  q g a/(8 T2)
```

The belt grips the drum elastically over the arc of contact R α (at a steady speed F = F_max tanh(EA Δv/(v F_max)); damping
`drum.grip_damping_ratio`), and the goods stick to the belt with `load.presliding_stiffness_n_m` σ. So on a braked drum a loaded
incline stands still, and slides only where its slope is steeper than the friction. Not modelled: waves along the belt (a short one), its tracking, its flexing beyond C.

**Planar motor** ([`planar.rs`](../crates/machine-joint-kit/src/planar.rs)). Joints x, y, z, rx, ry, rz at the middle p of the
magnets' underside, each a direct drive. Four arrays in a pinwheel at (±d, ±d), d = a/4, each with a force upwards and one along the
floor; the least copper loss for a wrench is Σ F_i² = F_z²/4 + (F_x² + F_y²)/2 + (M_x² + M_y² + M_z²)/(4 d²), without
cross terms, so six drives with k_x = k_y = k_z/√2 and k_z d for the moments lose what the coils lose (the
shipped constants do). `coils.power` = Σ R I² e^(4π(z − z_ref)/λ). The load's mass centre h above p: T with the speed ṗ + h (ṙy, −ṙx, 0),
V = g (m z − m h (rx² + ry²)/2), for small tilts; tilted until its edge lands on the tiles, it meets a stop. Not modelled: the
force ripple over the tiles' seams, the drives' voltage falling with the height, single coils' currents, several movers.

**Two SCARA arms** ([`dual.rs`](../crates/machine-joint-kit/src/dual.rs)). Two `arm::Arm` of the [SCARA](#arms-in-tool-space-scara-six-axis-arm)'s
closed form, M block diagonal. The parts of the two arms are held against each other by `Mechanism::collision_arms`. Refused:
`link_bending`, `link_bending_reaction`.

## Palletiser

Source: [`arm.rs`](../crates/machine-joint-kit/src/arm.rs), [`config/palletiser.toml`](../crates/machine-joint-kit/config/palletiser.toml)
(`palletiser`): a four-axis arm from `builtin:palletiser`, its URDF joints sums of the motors' joints (`arm.joint_coupling`)
so that a parallelogram keeps the flange level; Newton-Euler on the chain as the [arms](#arms-in-tool-space-scara-six-axis-arm).
The parallelogram's bars the URDF leaves out can be bodies of their own (`arm.bars_on`, `bars_turns_with`, `bars_pin_m`,
`bars_mass_kg`, `bars_com_m`, `bars_inertia_kgm2`): bar i pinned at a point of one link, staying parallel to another and
turning with it, its points moving at v_pin + ω_turns × (r − pin). The palletiser ships its forearm's drive
parallelogram so since 22 November (estimates): the crank, 6 kg, on motor 3's shaft at the upper arm's pivot, turning
with the forearm, its centre 0.15 m behind the pivot; the rod, 8 kg, from the crank's end to the forearm's rear lever
(0.3 m behind the elbow), parallel to the upper arm. With the arm upright and the forearm level their weights take
(8 × 0.3 + 6 × 0.15) g = 32.36 N m off the forearm's joint, 0.2023 N m at motor 3, nothing at motor 2
(`the_palletisers_rod_and_crank_hold_by_hand`); the turret's held mode at the start pose is 9.17 Hz (9.27 without
them). The MuJoCo reference compares the URDF's chain alone.

**The rod's stretch** (`effects.bar_elasticity`, off as shipped; `arm.bars_axial_stiffness_n_m`, `bars_carries`). The
forearm is pinned at the upper arm's tip and turned by the rod alone, so the rod's axial stiffness k does not lie in
series with the arm's bend (the bend moves the rod's end across it, a change of its length of second order) but with
the gearbox of the joint whose turn it carries, on the lever c of its pin's distance from its link's joint:
K = 1 / (1 / k_g + 1 / (k c²)). The palletiser's rod, a 1 m steel tube of its 8 kg, E A / L = 2.14e8 N/m on 0.3 m:
1.926e7 N m/rad beside a gearbox of 2e5 (the shipped one has 2.5e5), K = 197944.6 N m/rad, its train 0.9948 times as high
(`the_parallelogram_rod_stretches_in_series_with_motor_threes_gearbox`). The gearbox's damper stays in parallel with K.

**The forearm rocking on the rod** (`effects.bar_rocking`, off as shipped, since 22 November; with it on the series
spring above is off). The forearm rocks on the rod's spring as a joint of its own, r, passive, after the motors' joints
(before a swinging payload's): k c² holds it, `arm.bars_axial_damping_n_s_m` c_a damps it with c_a c² (its loss
`power.bar_rocking`, its angle `bar.rocking`). If r only added to the elbow, the crank would turn with the forearm and
the columns of the motor joint and of r in the mass matrix would be equal: singular. So r turns the URDF joints as the
carried motor joint does (its column of `arm.joint_coupling`: the forearm, and the wrist back, the flange's own levelling
being rigid), and the crank, pinned before the first body r moves, turns with the motor joint alone (`Arm::bodies` takes
it from the bodies at r = 0); its inertia is all that tells the two apart, and a config without such a crank is refused.
On a one-motor rocker (crank 0.18 kg m², forearm and rod 6.72 kg m² about the pivot) with the motor held the modes are
the two masses' by hand, det(diag(k_g, k c²) − ω² [[I_c + I_f, I_f], [I_f, I_f]]) = 0: 26.96 Hz and 1676 Hz (the crank
between the springs), to 1e-6 (`the_rocking_forearm_rings_as_the_two_masses_by_hand`). At rest the forearm sags on the
rod by −h_r / (k c²) (`passive_rest`, by fixed point): on the palletiser upright, forearm level, carton on, g (20 × 0.55 +
33 × 1.2 − 8 × 0.3) / 1.926e7 = 2.4542e-5 rad, to 1e-6 (`the_palletisers_forearm_sags_on_its_rod_by_hand`); the energy
holds rigid and elastic (1.0e-8 J of 2.8 mJ, 6.1e-9 J of 10.2 mJ) and the loss budget closes
(`the_rocking_forearm_keeps_the_energy`). The rocking is in the tool pose in tool space (`Mechanism::passive_shift`: the
flange with r less that without; it stands 1.2 m × 2.45e-5 rad ≈ 29 µm lower at rest, which `equilibrium` takes out of
the joints it inverts to, so the pose reads as commanded, `the_rocking_forearm_moves_the_tool_pose`). The planner's
trains and the held modes of an arm of several motors take it free as a coordinate of its own (the train of the
carrying motor is the low two-mass mode's, 26.96 Hz and not the 27.10 Hz of the forearm held), and the rod's damper
c_a c² is in the modes' damping figures, φᵀCφ / (2 ω φᵀMφ) by hand
(`an_arms_held_modes_and_trains_take_the_rocking_forearm_free`). Not in: the two-way link bending's coupled modes,
which still hold the passive joints.

**A four-bar of unequal links** (`arm.four_bar_*`, since 22 November). A loop the URDF leaves out whose bars do not
stay parallel to a link: a crank point C on one link drives a coupler of length l_c to the point T, which a follower of
length l_f holds from its pivot F on another, in the plane square to n. T from the loop's closure: d the in-plane part
of C − F, e = d / |d|, cos a = (l_f² + |d|² − l_c²) / (2 l_f |d|), T = F + l_f (cos a e ± sin a n × e). The rates from
the loop's Jacobian in the pivot's link's frame (turning at ω_g): C moves at c' there, the follower turns at λ n with
λ = (T − C) · c' / ((T − C) · (n × (T − F))), the coupler at μ n with μ = (T'_rel − c') · (n × (T − C)) / l_c². Each bar a
uniform rod; their mass matrix and bias by Kane's equations as the parallel bars' (`bar_dynamics`), their weight in the
potential. On the SCARA (follower 0.12 m and 0.3 kg on link 1, coupler 0.2 m and 0.5 kg from 0.08 m out on link 2) the
mass matrix over joints 1 and 2 matches the closed form's to 1e-7 at two poses, and the energy holds
(`a_four_bar_of_unequal_links_closes_and_carries_its_bars_mass_by_hand`). On bending links (since 22 November, refused
before): the two pins move with a mode as their bodies' points do (on the bent link at its shape), and the bars turn as
the loop's Jacobian has them at those deflected pins (`bar_field`; the ground's turn drops out). Its limit, a
parallelogram with the pivot on joint 1's axis, gives the two parallel bars' modes to 1e-9; the energy holds with the
bend acting back (`a_four_bar_on_a_bending_link_has_the_parallelograms_modes_in_its_limit`). The modes' masses are taken
at zero joints, so a four-bar at a dead point there (flat, or open) is refused with bending.

**Bending links with bars** (since 22 November; refused before). A bar pinned on a body before a bent link that turns
with a body beyond it (the crank: pinned on the turret, turning with the forearm, across the upper arm) drives that
body's turn from before the link: the link's bend in its joints' plane (the plane the pins turn in) moves that body and
all beyond it with the tip but does not turn them (`BentLink::held_from`; `field` gives them the tip's move only, as
`field_rate` and the flange's shift do), so they count with their mass and not their turning inertia, as on a
cantilever with a tip mass and no tip inertia. The bars have fields of their own (`bar_field`): the pin moves as the
points of its body (on the bent link itself at the mode's shape where it sits, `BentLink::shape_at`, nothing behind
the joint), the bar turns as the body it turns with; a bar turning with the bent link while pinned beyond it (the rod)
is the parallelogram's side across from the link and turns with its chord, w(1) d / L, so it swings about its other
end. Out of the joints' plane and in twist the pins do not hold, and the bodies take the tip's slope as before. The
palletiser's upper arm (steel tube 150 × 10 mm, 25 kg) in its plane, one-way: by hand the Ritz pair of 25 kg with
53 + 8/3 = 55.67 kg at its tip and the URDF's 2.2 kg m² (0.117 over the uniform bar's), 52.9269 Hz, which the machine's modes give; the exact Euler-Bernoulli
cantilever, a uniform bar, with that tip mass and no tip inertia rings at 52.9800 Hz (the exact mode alone 53.626 Hz,
+1.2 %); without the bars, the forearm turning with the tip's slope, 29.78 Hz (35.17 Hz with the exact mode alone). Two-way the energy holds with gravity to the integrator's level, 1.8e-8 J of the 2.8 mJ a pulse puts in over 10 s (6.9e-9 J without the bars), the joints' stops off. With the stops on the swinging upper arm reaches its stop at 0.9 rad, whose damper takes hold within a step: the steps that meet a stop are cut 16 times finer (`mech::STOP_SUBSTEPS`, `HardStop::met_within`: in a stop, or nearer than two steps at the speed), 5.3e-9 J (`the_parallelogram_holds_the_forearm_against_the_upper_arms_bend`; 1.3e-5 J before 22 November, in a step at each contact). No default cycle meets a stop, so none is cut.
Left out: the loop's own stiffness beyond holding the turn (the rod and crank rigid), and a loop's general geometry: the
rule is the parallelogram's (the rod parallel to the link's chord). With `effects.payload_swing` the payload hangs on a pivot about two axes, two passive
joints on `arm.payload_swing_stiffness_nm_rad` and `_damping_nm_s_rad`.

## Mover track

Source: [`machine-mover-track/src/lib.rs`](../crates/machine-mover-track/src/lib.rs) (`mover-track`); the track in
[mechanisms](mechanisms.md#movers-on-a-closed-track-machine-mover-track). Independent movers on a closed loop of two
straights and two 180° curves (constant radius or with clothoids), each a joint of `chain::JointMachine` along the
centre line s (m), driven by the coils under it in N and m as the linear motor axis. The track is level: M = m per
mover, no bias.

```text
k(s) = (θ(s + w/2) − θ(s − w/2)) / w                 the curvature over the wheelbase w
guide load = √((F_a − m v² k)² + (m g)²)              attraction less centrifugal force, and the weight
mass centre e outside: radius R + e, lateral acceleration v² k (1 + e k), mass m (1 + e k)²
```

Above m v² k = F_a the mover lifts off (`mover.<k>.liftoff_ratio`). A mover's current is that of its force, I = F / k_t
less what saturation takes towards the maximum current (`DriveParams::current_for`), shared among the segments under its
magnet plate by the plate's length on each; each segment's copper loss R I² warms it through one thermal resistance and
time constant (`segment.temperature_rise`). The cycle is a cam (`track.cycle` "index" or "flying"), or with `cam.run =
false` the config's segments.

**Modes** (`Machine::modes`, `resonance_hz`, what the input shaper follows): with the motors held, each mover's body and
payload on its coupling (`joint_elasticity`, the gearbox's stiffness k = 2e7 N/m as shipped) to the held plate,
sqrt(k / m (1 + e k̄)²) / 2π: 694.28 Hz on the shipped mover (1.051 kg), its damping ratio c ω / 2k; the planner's
train (`Machine::trains`) is the same, the load's share 1.051 / 1.251. With the plate free the two-mass mode is
sqrt(k (1/m + 1/m_plate)) / 2π = 1736.39 Hz; until 21 November a track of one mover reported that one (the chain's
single-joint mode) while its train was the held one (`the_movers_modes_are_the_held_two_mass_mode`).

**Frame momentum** (for a [compliant base](#compliant-base); since 21 November 2026, before none), in the track's plane
(x along the first straight, y across, z up): each mover's body and payload at its mass centre p(s) + e n(θ̄), θ̄ the
heading averaged over the wheelbase (`Track::mean_heading`), whose rate along s is the curvature k̄ the dynamics take,
so it runs at v t + e k̄ v along θ̄ (v (1 + e k) on a constant radius, as its mass m (1 + e k)² has it); the magnet plate,
the rotor, on the centre line at the rotor's speed, as the joint kit's forcer. t is the heading's direction and p(s) in a
curve the cubic through its table's points along it, so the first moment moves at the momentum and the base feels a
curve's m v² / R evenly: 38.4037 N for 1.251 kg at 2 m/s and R = 0.1303 m (`a_mover_pulls_the_base_evenly_through_a_curve`;
until 24 December 2026 p(s) ran along the chords and the base got the pull in pulses at the table's points, hit or missed
by an evaluation as it fell). A mover on the second straight at 1.5 m/s:
−1.8765 N s along x and d · 1.8765 N m s about z (d the track's width); in a constant-radius arc with e = 35 mm, about
its centre 1.051 · 1.5 (R + e)² / R + 0.2 · 1.5 R = 0.36968 N m s (`the_frame_momentum_is_the_hand_calculated_one`).
The track is level: the weight does no work, the first moment keeps its height, and
`testkit::weight_is_at_the_first_moment` has nothing to judge.

## Worm stage (machine files)

Source: [`sim-netlist/src/worm.rs`](../crates/sim-netlist/src/worm.rs) (`machine.worm` of a [machine file](machine-files.md)).
A worm that turns back (back efficiency above 0) passes its spring's torque t on as a gearbox does: t η forward, t
η_back⁻¹ while the load drives it back, η fading in from rest over 0.5 W. A worm whose back efficiency is 0 or less locks
itself and follows Coulomb's law at its mesh, without the fade, in both models. Of what the wheel takes, o, the mesh puts
in a drag D = into − o of

```text
(1/η − 1) s o            on the driving flank (s o > 0),     η = tan g / tan(g + p)
(1 − η_back) (−s o)       on the overhauling one (s o < 0),   η_back = tan(g − p) / tan g   (below 0 where g < p)
```

s the sign of its speed, so the mesh only ever takes power. At rest the friction holds anything between the two flanks'
levels; a locking worm holds its load with no motor torque. Elastic (`worm_drag`): o is the gear spring's torque, the
rotor gets the drag besides, and below 1e-3 rad/s of the wheel (`STICK_SPEED`, Karnopp's band) it sticks, the drag taking out the speed
over 1 ms (`STICK_TIME_S`) inside the levels. Rigid (`rigid_locking`): o is solved beside the accelerations; on
the overhauling flank, which has no unique rigid solution with a heavy wheel (Painlevé's paradox), the drag takes its
load from the torque the wheel holds at rest, o_rest, the larger of the two flanks' drags joining them so that the
solve has one answer; a worm moving under an overhauling load with no motor torque brakes by (1 − η_back) o_rest and
stops, and sticks below the stick speed.

## Compliant base

Source: [`sim-components/src/base.rs`](../crates/sim-components/src/base.rs). With `effects.base_compliance` every machine and machine file stands on a base that gives way: a rigid body on springs in up to six directions, translation along x, y, z and a small tilt about x, y, z through `base.pivot_m`, in the frame of the tool pose (x, y, z of the tool; the slides' x along their axis). Each direction with a stiffness above 0 is a state d and its rate after the machine's own:

```text
M d'' + 2 ζ sqrt(k M) d' + k d = L                          (per direction; M = base.mass_kg, or base.inertia_*_kgm2 for a tilt)
F = −dp/dt + m g + F_ext,   T = −dL/dt + c × g + r_ext × F_ext   (about the origin; about the pivot T − P × F)
L = (F, T) − (F, T) at rest at the start pose
```

p and L are the momentum and the angular momentum of everything that moves on the base (`Machine::frame_momentum`: bodies, arms, rotors and pulleys spinning), m and c its mass and first moment, F_ext a process force from a workpiece on the floor; the motors push on their stators as they push the load, so the base takes dp/dt back. dp/dt is taken along the machine's own state rates, by central differences over ±1 µs. What stays put cancels against the start pose's load, at which the base was set up: a machine's weight does not sag it, its weight moving out does. M is everything that sways with the base, the machine on it included, so a direction's frequency is sqrt(k / M) / 2π (the modes list them, and `resonance_hz` takes the lowest that moves the tool along its first axis, for the input shaper).

The tool rides on the base and the workpiece stands on the floor: the tool pose is the machine's plus the base's move at the tool, u + θ × (r − P) for the axes x, y, z and θ for the turns (rx, ry, rz, c about z; `Machine::base_shift`); the motors' angles are measured on the base and do not see it. At rest the machine stands off by the base's deflection under its load so that the tool is at its pose. The scene moves as a whole by the base's move at the tool, exaggerated. Signals `base.<x|y|z|rx|ry|rz>`.

One frame holds all of it: the tool stands at its pose's own x, y and z (`Machine::tool_place`; an axis the machine lacks at 0), and masses, wheels, belts, the outside force and the pivot where they are as seen from there. So on the T-gantry, the tip at height z, the Z axis's centre of mass is at z + `geometry.z_tool_drop_m` − `geometry.z_com_drop_m` (z + 0.4 m) and the carriage, level with the belt's pulleys, at `z_tool_drop_m` (0.7 m); the flying saw's carriage at 0; the parallel SCARA's arms 0.12 m over the tool's highest place (0.32 m; as drawn, an estimate). An axis up a slope has x along it and z across it. Where a table of the machine carries the workpiece (`machine.tcp` with `table`) the base takes tool and workpiece along alike: its move is not in the tool pose, and a process force between the two is none from outside. Machine files whose straight x, y and z are not square to each other have no such frame and are refused a base. No balance of energy or momentum shows a part in another frame, so `crates/sim-machines/tests/base_frame.rs` compares, for every machine and file, the tool's move by a tilt with θ × (r − P), r where the machine has the force on the tool and what the tool carries. Until 24 December 2026 the T-gantry had the force 0.4 m under the tip, the Z axis's mass 0.4 m too low, the carriage at 0.3 m and its belt at 0; the saw's mass was 0.35 m over its tool, the parallel SCARA's arms at 0, a vertical axis of a machine file pushed its base along z while the base moved the tool along x, and the knife's cut had no lever about the roll. A linear motor's forcer rides at its slide's place (13 kg at 0.2 m are 0.52 kg m² about z on the linear motor axis; before without the forcer, and a machine file's forcer was not in the base's momentum at all). The 3D view draws the tool point and its path on the moved base as it does the parts.

Checks: a force held at rest moves the base and the tool by F / k (single axis, 50 N on 2.5e6 N/m: 20 µm); after a move an undamped base rings at sqrt(k / M) / 2π (100 kg on 2.5e6 N/m: 25.165 Hz, half period 19.869 ms, in the tool's position); every machine's momentum is the rate of its first moment (`testkit::frame_momentum_moves_its_first_moment`). Two-way: a slider (4 kg) on a spring (2e5 N/m) to a base of 200 kg on 8e5 N/m swings in the two-mass system's closed-form modes, 10.057 Hz and 35.981 Hz, each in its shape (to 1e-6 of the amplitude; one-way the base rings at 10.066 Hz whatever the slider does); a free base and an arm swung on it keep their momentum (to 1e-9); the arm in gravity on a base along x, z and in tilt keeps its energy (`testkit::energy_conservation`; without the tilt's turn of gravity it drifts by 0.32 %) and closes the loss budget, and so does the H4 (one-way it drifts by 4.5 %); on the T-gantry a two-way base along X of the frame's mass plus what rides on it (30 + 11 kg and the belt's 0.42 kg), its stiffness and damping, gives the frame mode's motion (`effects.frame_compliance`) to 5e-15 m against a sway of 0.149 mm.

**Two-way** (`effects.base_reaction`, with `base_compliance`; off in every shipped config). Without it the coupling is one-way: the machine's own dynamics do not feel the base's acceleration, the motors neither see the sway in their following error nor hold against it, and the base's energy is not in the budget; exact where the base is much heavier than what moves on it or the servo holds the axes stiffly to it. With it base and machine are one free-floating system. The base's deflection x is its pivot's move u and its turn by the rotation vector θ, R = exp θ; its rates in its own axes are ν = (V, W) = (Rᵀ u̇, J_r(θ) θ̇) = B ẋ. The machine's momentum is linear in its speeds v (the states its momentum moves with and whose change moves more than speeds: a frame mode or a tool flex switched off, held at zero, is none; found at the start pose), P = A(q) v, linear and angular about the pivot, by `Machine::frame_momentum` at unit speeds. Its mass matrix over its speeds is the Hessian of its kinetic energy, M = ∂²E/∂v², from `Machine::energy` at unit speeds (by polarisation: exact, E being quadratic in v). Most machines give M, and many A and c below, from one evaluation of their own dynamics instead (`Machine::speed_mass`, `Machine::speed_momenta`): the same numbers to 1e-9, and a two-way run 10 to 30 times faster. With I(q) the machine's mass, first moment and inertia about the pivot (`FrameMomentum::inertia`) as a 6 × 6 matrix, q₀ the start pose and M_B what sways there: `base.mass_kg` and `base.inertia_*_kgm2` about the axes, with the machine's own products of inertia at q₀:

```text
T   = ½ νᵀ M_L ν + νᵀ A v + ½ vᵀ M v,      M_L(q) = M_B + I(q) − I(q₀),      (p, L) = M_L ν + A v
(ṗ + W × p,  L̇ + W × L + V × p) = the wrench on the base                       (Newton and Euler in the turning axes)
v̇   = v₀̇ + M⁻¹ (Aᵀ (w − ν̇) − c)            (v₀̇: the machine's own accelerations)
w   = (Rᵀ g − g, 0)                         (the base's turn turns gravity in the machine's frame)
c_k = ν · (dA_k/dt − ∂(A v)/∂q_k) − ½ ∂(νᵀ M_L ν)/∂q_k          (Coriolis and centrifugal, on the machine's speed k)
Bᵀ N B ẍ = Bᵀ (L_m − Ṁ_L ν − (W × p, W × L + V × p) + A M⁻¹ (c − Aᵀ w) − N Ḃ ẋ) − K x − C ẋ,     N = M_L − A M⁻¹ Aᵀ
E_B = ½ νᵀ M_L ν + ν · P + ½ xᵀ K x − (m − m₀) g · u − g · (R − 1)(S − S₀)
```

L_m is the one-way wrench along the machine's own rates, its weight turned by Rᵀ; d/dt goes along the machine's motion and ∂/∂q_k along the way a unit of speed k takes it, both by central differences (a machine that gives c itself takes the inertia forces of the turning axes on each body, m (W × (V + W × c) + 2 W × ċ) and I (W × ω) + W × I ω + ω × I W + W × I W, along what a unit of speed k does to it). Both are solved together at every evaluation of the derivatives, no lag. E_B is in `Machine::energy` and in the signals `energy.kinetic`, `energy.elastic` and `energy.potential`; the damping ẋᵀ C ẋ is the signal `power.base`, less the work an outside force (a process force) does on the moving base, so the loss budget closes with the base on. `base.mass_kg` and `base.inertia_*_kgm2` hold the machine at its start pose too: what is left of them for the base itself must be a body (M_B − I(q₀) positive definite), else the config is refused with the key named; until 23 December the shipped arms' 60 and 10 kg m² were less than the arm's own 79 and 7 (the palletiser's 241 and 72), and they are now 100 and 12 (260 and 80), their stiffnesses with them for the same 25 and 40 Hz. Where an obstacle can push (`effects.crash` with obstacles) the base is two-way whatever `effects.base_reaction` says: one-way the push would shift the base without the machine giving the work, energy from nowhere (the T-gantry with its lean sprang back off a slab so).

Checks: a free base of 17 kg and the arm on it, no gravity, thrown into a turn of 0.6 rad about all axes, keep their linear and angular momentum over ground, worked out from the two bodies' own places, to 1e-8 (without the turning base's terms 15 % was gone; `a_free_base_and_the_machine_on_it_keep_their_momentum`); a slider let go on a turning base is flung out and slows it as a skater's arms do, ω = 20 / I(x) and v by the energy (`a_slider_flung_out_slows_the_turning_base_as_a_skaters_arms_do`). Every machine's and machine file's own M, A and c against its energy and its momentum, with each of its effects switched (`a_machine_says_the_mass_matrix_its_energy_has`, `a_machine_says_what_a_turning_base_puts_on_its_speeds`), and one body's c against the change of its momentum (`a_turning_base_takes_the_change_of_a_bodys_momentum`). A platform on cables has turns in space among its speeds, no coordinates' rates: until 24 December 2026 its c lacked the part W × p of its own momentum.

The springs of `[base]` pull along x's own components, which for a small tilt is exact enough (a real base's stiffness is known to some ten per cent). The frame of the T-gantry and the machine files (`frame_compliance`) is the two-way base along one axis, in series with this one. The machine files' belt drives count their pulleys', rotors' and idlers' spin about the normal of the belt's plane (a screw's rotor about its axis, against the way the axis goes: see below); the table's worm motor spins about the worm's own axis (`worm.motor_axis`), the T-gantry counts its idlers' spin and its belt runs' angular momentum (`idler_angular`, `belt_angular`); the parallel SCARA's arm has its first moment m c from `mass.upper_arm_cg_m` (its weight being out of the plane), the crank-cam machines' rotors turn about −y with their crank, roll or disc (the saw's pinion about y), and the knife's cut acts at the cut point.

A screw turns against the way its nut goes. All screws are taken as right-handed: the thread runs through (P φ / 2π, r cos φ, r sin φ), the nut, held from turning, meets it at one angle, and with the shaft turned by θ about +x the point there is the one that was at φ₀ − θ, so the nut is at −P θ / 2π. A nut that turns on a held shaft (the SCARA's Z) has the same sense. The angular momentum about the axis is −(J_r + J_s / i) ω_m, the motor's rotor at its own speed and the screw behind the gear i at 1 / i of it (`RotaryJoint::spin`; a rack's pinion alike, + (J_r + J_p / i) ω_m about its own axis), on the screw axis, the arms' and the SCARAs' Z, the wafer handler's lift, the hexapod's and the tripod's legs, the screw-driven toggle press and the screws of machine files. Until 24 December 2026 it was counted along the travel, which turned the sign of the reaction moment about the screw's axis (and of `effects.rotor_gyroscopic`). By hand at 0.2 m/s and P = 0.02 m: −0.03651 N m s, behind a gear of 3 −0.07169 N m s (`a_right_hand_screw_turns_against_its_carriage`).

The T-gantry's belt runs stand where their lengths have them: the clamp `geometry.span_min_m` above the Z axis's place, the bottom idler `span_min_m` and the Z stroke, 0.65 m, under it; X at 2 m/s with Z at 0 gives the belt −0.0620 N m s about y, taken about the carriage's level (`the_belt_hangs_as_deep_as_its_runs_are_long`). In the first moment and the inertia each run is at its middle too.

The cycles of the default configs with the shipped estimates (`[base]` of each config): base off → on one-way → on two-way (`base_reaction`), tracking error peak and dwell error peak (what the settling verdict judges), m (rad where the tool is a turn or the joints). Every row measured on 27 December 2026, with the parts the machines ship with (nearly all motors with their holding brakes); before, on 25 December, with the gearboxes' drag and lost motion, the motors' stiction and the rods of the D2 and the linear delta as rods, and with the turning base's terms, on 24 December, and before that on 15 November 2026, re-run 17 November; after the model changes of November 2026 spot-checked on the D3 (off, one-way), the T-gantry (off) and the single axis (off, two-way), which agree to the third digit, and on 21 November 2026 the T-gantry, screw axis, rack axis, parallel SCARA and hexapod rows (after the screw and rack damping, the screw stiffness at the nut and the T-gantry's belt runs' weight), and every row but the six-axis arm and the palletiser again on 26 November 2026 (those two on 28 November) (`sim-cli analyze ID --set effects.friction_feedforward=false`, with `--set effects.base_compliance=true` and then `--set effects.base_reaction=true`); the H4 (its SP+ 100 gearbox), rotary table, SCARA and six-axis arm (the joint kit's strain wave curve on) again on 14 December 2026; the two-way runs took 3 to 10 times as long as the one-way ones (the H4 161 s against 17 s, the SCARA 301 s against 34 s).

| Machine | Base | Tracking peak off → one-way → two-way | Dwell peak off → one-way → two-way |
| --- | --- | --- | --- |
| D2 | 300 kg, 15/15/40 Hz | 9.978e-4 → 1.174e-3 → 1.167e-3 | 3.658e-4 → 3.759e-4 → 3.620e-4 |
| D3 | 300 kg, 15/15/40 Hz | 1.523e-3 → 1.658e-3 → 1.677e-3 | 3.136e-4 → 3.334e-4 → 3.200e-4 |
| D4 | 300 kg, 15/15/40 Hz | 3.228e-3 → 3.379e-3 → 3.410e-3 | 3.908e-4 → 3.743e-4 → 3.853e-4 |
| H4 | 300 kg, 15/15/40 Hz | 1.851e-3 → 2.111e-3 → 2.121e-3 | 3.536e-4 → 3.743e-4 → 3.345e-4 |
| H4, its turn c (rad) | | 1.742e-2 → 1.742e-2 → 1.668e-2 | 3.131e-3 → 3.131e-3 → 2.970e-3 |
| Linear delta | 300 kg, 15/15/40 Hz | 6.296e-4 → 6.470e-4 → 6.107e-4 | 4.863e-5 → 7.890e-5 → 5.663e-5 |
| Parallel SCARA | 300 kg, 15/15/40 Hz | 9.842e-4 → 1.194e-3 → 1.293e-3 | 3.277e-4 → 5.837e-4 → 3.560e-4 |
| T-gantry | 150 kg, 20/20/50 Hz | 2.731e-4 → 3.445e-4 → 3.069e-4 | 1.141e-4 → 1.158e-4 → 1.145e-4 |
| Single axis | 100 kg, 25 Hz along x | 1.337e-4 → 1.358e-4 → 1.360e-4 | 3.394e-5 → 3.914e-5 → 3.812e-5 |
| Screw axis | 100 kg, 25 Hz along x | 7.684e-5 → 1.725e-4 → 1.861e-4 | 4.246e-5 → 1.159e-4 → 9.827e-5 |
| Rack axis | 100 kg, 25 Hz along x | 9.537e-5 → 3.688e-4 → 3.410e-4 | 6.227e-5 → 1.564e-4 → 8.711e-5 |
| Linear motor axis | 100 kg, 25 Hz along x | 5.019e-5 → 2.288e-4 → 2.922e-4 | 2.756e-5 → 1.238e-4 → 1.319e-4 |
| Rotary table (rad) | 20 kg m², 30 Hz twist | 1.224e-3 → 1.459e-3 → 1.417e-3 | 4.272e-5 → 6.133e-5 → 5.198e-5 |
| SCARA (rad, joints) | 30 kg m² tilts, 5 twist | 1.161e-3 → 1.161e-3 → 1.195e-3 | 2.256e-4 → 2.256e-4 → 2.351e-4 |
| Six-axis arm (rad, joints) | 100 kg m² tilts, 12 twist | 3.242e-3 → 3.242e-3 → 3.301e-3 | 1.451e-3 → 1.451e-3 → 1.451e-3 |
| Palletiser (m) | 260 kg m² tilts, 80 twist | 2.281e-3 → 2.581e-3 → 2.574e-3 | 1.593e-3 → 1.716e-3 → 1.706e-3 |
| Slider-crank, rotary knife, flying saw, disc cam | 20 kg m², 30 Hz twist about z | unchanged (4.434e-3 rad, 10.86e-3 rad, 3.100e-4 m, 3.877e-4 rad off; one-way and two-way equal them) | unchanged |
| Hexapod | 150 kg, 20/20/50 Hz | 3.352e-5 → 1.569e-4 → 1.621e-4 | 2.118e-5 → 4.367e-5 → 4.906e-5 |
| Planar cable robot | 20 kg m², 30 Hz twist about z | 7.356e-4, unchanged | 1.563e-4, unchanged |
| Spatial cable robot, its turn (rad) | as the planar | 1.676e-3 → 1.677e-3 → 1.680e-3 (place 2.590e-4 m unchanged) | 5.077e-4 → 5.115e-4 → 5.244e-4 (place 3.163e-5 → 3.172e-5 → 3.232e-5 m) |

The deltas' dwell error is their own settling, which the base's 0.1 mm sway shifts in phase; the T-gantry's tracking error grows by 26 % one-way, its traverse pushing the stand along x, and by 12 % two-way, where the drives hold the carriage against the stand's sway. The axes on their bed (25 Hz) feel it most: one-way the bed's sway is all in the tool's error, two-way the rack axis's dwell error is 44 % lower, as its drive holds the carriage still over the moving bed. Where the tool is the joints (SCARA, six-axis arm) the one-way base moves nothing (`base_shift`) and only the two-way base shows, in the motors. The six-axis arm and the palletiser were refused two-way until 23 December, their pedestal's configured inertia being less than the arm's own; on the raised one the base moves their errors by up to 13 %. The crank and cam machines' base turns about z only, and their motion is in the x-z plane: it does not move. The hexapod's two-way cycle (elastic legs), stopped after 20 minutes on 15 November, ran on 17 November.

## Motion controller

Source: [`control.rs`](../crates/sim-components/src/control.rs).

The controller plans in tool coordinates and runs one drive per motor. Each profile cycle:

1. The motion under way gives position, velocity and acceleration setpoints per tool axis: a point-to-point move, the cycle, a trajectory, or an interpolated external setpoint.
2. The [input shaper](#input-shaper) spreads them over time, if on.
3. The inverse transformation gives the motor position setpoints. Motor speed and acceleration setpoints are the inverse transformation along the plan a moment ahead and behind (first and second central difference, see [fine interpolation](#fine-interpolation-and-precontrol)).
4. The machine's rigid model gives the torque feedforward for the setpoint pose, speed and acceleration, or each motor's constant inertia times its acceleration (`drive.torque_feedforward_model`).
5. With `effects.fieldbus_delay` the drives get what was computed `profile.fieldbus_delay_cycles` cycles ago. With `effects.fieldbus_jitter` each frame takes j more cycles, j drawn evenly from 0 to `profile.fieldbus_jitter_cycles` per frame (pseudo-random from `drive.noise_seed`, a stream of its own, so every run is the same), and the drives use the newest frame that has arrived: a late frame leaves them the one before, which they carry on from by its speed and acceleration (the time since the setpoint runs on, so the extrapolated setpoint does not stand still for a cycle and then jump two), and frames never arrive out of order. With N cycles of jitter the frame in use is older than the delay by more than i cycles with probability Π_{k=0..i} (N − k) / (N + 1): N = 1 gives 0 or 1 cycle, half each.

The setpoint signals and the path error of the analysis are the controller's, before the fieldbus delay. The signals `axis.<id>.position_setpoint`, `.velocity_setpoint` and `.acceleration_setpoint` are those the last profile cycle set, held until the next; `setpoint_age` is how long ago that was at the sample (0 to one profile cycle).

### Tool position error

The tool position error is the plan at the moment of the sample less where the tool is, the length over the axes in m (the axes in rad apart, in rad): per axis p + (v + a t / 2) t − x, with p, v, a the held setpoints above, t = `setpoint_age` and x = `axis.<id>.position` (the tool as the machine has it: belt stretch, sag and frame deflection included, unlike the drives' encoder-side `following_error`). The plan is the controller's, after shaping and before the fieldbus delay, so a fieldbus delay is part of the error. It is the analysis's "Tool position error, peak" (`tracking_error_peak_m`, `Controller::plan_now` at every sample of the pass), the desktop app's run figure, path colouring and Views tab chart (`charts::axis_errors`, from the run's columns) and the report's chart. Not against the setpoint held for the cycle: that counts the tool off by up to a cycle's way at speed, 0.79 mm at 1 m/s on the T-gantry's 1 ms profile cycle where the error is 0.18 mm. A run file without `setpoint_age` (recorded before it) has the age worked out from its own timing (`charts::setpoint_age_of`): the profile cycle T is the shortest time between samples whose axis setpoints differ (the sample period where they differ at every sample), the controller sets them at every multiple of T of the simulation's time after the sample of that moment, so the age at t > 0 is t less the last multiple of T before it, in (0, T]. A file sampled at a multiple of its profile cycle above one does not hold the cycle and reads it as its sample period. Tests: `the_tool_error_is_one_number_in_the_run_the_chart_and_the_analysis` (sim-app), `a_run_file_without_the_setpoint_age_has_it_from_its_timing` (sim-machines, the T-gantry sampled every 1 and 0.25 ms: the age within 1e-13 s of the recorded one, the error the same; as held it read 0.446 against 0.082 mm), `the_setpoint_age_of_a_run_without_it_follows_from_its_timing`.

| Command | Behaviour |
| --- | --- |
| Move | Synchronised point-to-point move. Refused while busy or outside the strokes |
| Cycle | Runs the configured segments in order, repeating. On arrival the payload switches to the segment's state and the dwell runs. With `effects.gripper_time` a segment that changes the gripper's state dwells at least the gripper's close or open time (in whole profile cycles), and the machine takes the payload's mass over (gives it back) linearly over that time, the gripper holding once it is done (see "Gripper" below). With input shaping, a segment with a dwell or a gripper action has arrived when the shaped setpoint has |
| Stop | Finishes the segment under way, then stays. There is no fast stop ramp |
| Setpoint (PLC) | Linear interpolation from the present setpoint to the new one over `profile.setpoint_interval_s`, counted from the profile cycle in which the setpoint came, so that a stream of one setpoint per interval is followed without a pause. The speed setpoint is that of the interpolation, up to and including the cycle of arrival; the acceleration setpoint is 0. A setpoint further from the last one than the axis travels in one interval at its speed limit is refused |
| Trajectory | Poses at times. A cubic spline through the points with a continuous acceleration (C2, `profile.trajectory_spline = "c2"`), at rest at both ends: the speeds at the points solve m_{i−1}/h + 2 m_i (1/h + 1/h′) + m_{i+1}/h′ = 3 ((p_i − p_{i−1})/h² + (p_{i+1} − p_i)/h′²), h and h′ the spacings before and after point i (a tridiagonal system). With `"hermite"` as before 14 November 2026: the speed at each point the slope between its neighbours (of five where evenly spaced), the acceleration stepping at each point. Poses up to `Machine::setpoint_slack` beyond the travel range are taken (0.1 mm by default; some machines set their own, among them the delta H4, the wafer handler and the cable robots what their gearboxes can twist at rest anywhere in the range and the crane the payload's stretch of the longest rope plus 0.1 mm): the setpoint of a machine at rest is where its motors stand, which at an end of a stroke is some hundredths of a millimetre beyond it. A planned path's poses that rounding puts beyond the range (by less than a nanometre) are set onto its end |
| Disable / Enable | Drives off: the motion under way is dropped. Every other command is refused until Enable |

**Gripper** (`effects.gripper_time`, `[gripper]`, `crates/sim-components/src/gripper.rs`). Jaws (`kind = "mechanical"`) close in `close_s` and open in `open_s`. A vacuum gripper (`kind = "vacuum"`): the generator of suction flow Q evacuates the cup of volume V as a first-order lag towards its vacuum p_v, Δp(t) = p_v (1 − e^(−tQ/V)), and the grip is made when the vacuum switch sees p_hold: t_grip = V/Q · ln(p_v / (p_v − p_hold)). Vented with Q_vent it lets go at p_release: t_release = V/Q_vent · ln(p_v / p_release). The cup of area A holds A · p_hold along its axis. While the cycle stands at the pick or place for that time the settling verdict judges it as before (the second half of the dwell, which now lasts at least the gripper's time).

The take-over (`Controller::payload_share`, `Machine::set_payload_share`): over the gripper's time T (its close or open time, in whole profile cycles) the machine carries the share s(t) = t / T of the payload's mass while it grips and 1 − t / T while it lets go, t from the arrival, evaluated every base step; its weight, inertia and the rigid model of the feedforward with it. The signal `payload` is that share. A pick the machine refuses where its tool is (`Machine::refuses_pick`: the crane's hook block inside the payload) is refused as the gripper starts to close, before it carries any of it, and the gripper stops (`a_pick_with_the_gripper_time_is_refused_as_the_gripper_starts_to_close`). Where the machine sets the load down or takes it up on a hoist (the scissor lift's platform settling on and lifting off its load's support) the load passes from the support to the machine as the support's and the machine's stiffness share it, over a time and not in one base step, and the ramp stands for that. Where jaws or a cup pick a part from a fixed support, the support carries the part's weight until the machine lifts it off: the grip itself takes no weight, and the ramp over the close time is a smoothing choice there, not the physics, which would hand the weight over as the lift begins. Either way: as a step the 200 kg on the scissor lift rang the gearbox from 31.2 to 37.1 N m within a 15.6 µs step, and the peak the verdict saw depended on whether a base step's sample met that spike (35.94 / 36.96 N m at 62.5 / 31.25 µs). The straight line is the simplest shape that is continuous; the support's stiffness, which gives the real curve, is not modelled (the grip's is, with `effects.gripper_dynamics`: [The gripper as a moving body](#the-gripper-as-a-moving-body)). The energy the share brings or takes is booked every step in the budget's payload row. Machines whose payload is not a plain mass (the overhead crane's sling, the joint arm's swing) take it as a step when the gripper is done. Tests: `the_scissor_lift_takes_its_load_over_linearly_over_the_gripper_time`, `the_scissor_lifts_budget_closes_while_the_load_is_taken_over` (machine_file_linkage), `every_machine_with_a_payload_mass_carries_the_share_taken_over` (effects).

The verdict `gripper-hold` (not judged, and named as "never held", where the run never held the part; vacuum gripper, with `ratings.gripper_safety_factor` S): the cup sits above the part, its axis vertical. The held part of mass m (the payload) at the tool's acceleration a pulls off the cup with m (a_z + g) and pushes sideways with m |a_xy|, which the cup holds by friction μ (`gripper.friction_coefficient`) on what the pull leaves of its force; it slips when m |a_xy| > μ (A p_hold − m (a_z + g)). The verdict judges the most the part asks over the measured pass, m (a_z + g) + m |a_xy| / μ, against A p_hold / S. The acceleration is the tool's along its axes x, y, z (in m), from its speed sampled a millisecond apart while the gripper holds and is not acting; a machine without such axes is not judged. The optimiser judges it as any other verdict. Tests: `the_vacuum_gripper_takes_the_hand_calculated_times_and_holds_area_times_pressure`, `the_part_asks_the_hold_exactly_at_the_hand_calculated_slip_acceleration` (gripper.rs); `the_gripper_time_lengthens_the_dwells_and_moves_the_payload_switch_by_hand`, `the_gripper_hold_judges_the_held_part_against_the_cup_and_the_optimiser_keeps_to_it` (single axis).

The controller's setpoint starts where the motors stand, a few micrometres from the configured start pose (belt stretch and gear twist under load), so the first step has no jolt.

The following error per tool axis (signal `axis.<id>.following_error`) is the motor following errors transformed with the forward transformation. It is an encoder-side figure and does not see belt stretch or the leaning tool, unless the position loops close on load-side scales (`effects.load_encoder`).

**Check of axis limits against motor limits.** When a config is applied, for every combination of axis directions at the middle of the workspace: the motor speed at the axis speed limits against `drive.rated_speed_rad_s`, and the feedforward torque at the axis acceleration limits against `drive.peak_torque_nm`. A diagonal move loads one motor with both axes. Violations are reported, not enforced.

## Profile generator

Source: [`profile.rs`](../crates/sim-components/src/profile.rs).

A jerk-limited seven-segment S-curve from rest to rest: jerk up, constant acceleration, jerk down, cruise, and the mirror image. With limits v, a, j:

```text
t_j = a / j,  t_a = v/a − a/j         if v · j ≥ a²        (acceleration limit reached)
t_j = sqrt(v / j),  t_a = 0           otherwise
```

If the distance is too short to reach the cruise speed, the peak speed is lowered: the constant-acceleration phase is shortened, and for very short moves dropped (t_j = cbrt(d / 2j)).

A move of several axes is one profile that runs a straight line from 0 to 1. Its limits are the tightest of all moving axes (limit / |distance|), so all axes start and finish together and none exceeds its own limits.

**Shapes** (`profile.shape`, or `shape` of one `[[cycle.segment]]`):

| Shape | Law | Peaks over a move of h in T |
|---|---|---|
| `s-curve` | seven segments (above) | the limits |
| `sin2` | speed v·sin²(π t / (2 T_r)) over each ramp of T_r, cruise between (Bestehorn) | a = (π/2) v / T_r at the ramp's middle, jerk (π²/2) v / T_r² at its ends; T_r = max(π v / (2a), π sqrt(v / (2j))) |
| `poly345` | s = h (10u³ − 15u⁴ + 6u⁵), u = t / T (VDI 2143), no cruise | v 1.875 h/T, a 5.7735 h/T², jerk 60 h/T³ (at the ends) |
| `poly4567` | s = h (35u⁴ − 84u⁵ + 70u⁶ − 20u⁷), no cruise | v 2.1875 h/T, a 7.5132 h/T², jerk 52.5 h/T³ (zero at the ends) |

A polynomial law takes the shortest T that keeps all three peaks: T = max(c_v h/v, sqrt(c_a h/a), cbrt(c_j h/j)).

**Braking of its own**: with `profile.deceleration_ratio` below 1 the braking ramp has that share of the acceleration limits; the S-curve and sin² then speed up on one ramp and brake on another, each the shortest within its limit, and the cruise speed is the limit where both ramps fit the distance, else the speed at which they cover it alone (bisection: they cover v (T_up(v) + T_down(v)) / 2). A polynomial law keeps the lower of the two. With the ratio 1 the S-curve is the closed form above.

**Gravity** (`profile.vertical_axis`, `up_acceleration_ratio`): the axis that lifts has that share of its acceleration limit for an acceleration upwards. Speeding up, each axis accelerates towards its target, braking away from it; so a move up speeds up within the reduced limit and brakes (accelerating downwards) within the full one, a move down the other way round.

**Time scaling** (`Profile::stretched`): a profile stretched to k times its shortest duration has the same shape with the limits v/k, a/k², j/k³, for a planner that synchronises moves to one duration.

## Programs: G-code and robot programs

Source: [`program.rs`](../crates/sim-components/src/program.rs). `sim-cli run|analyze --path FILE` and the app's path field read a file by its extension into path pieces (lines and arcs, `path::Piece`) for the path planner below: `.nc`, `.ngc`, `.gcode`, `.g`, `.cnc`, `.tap` as G-code, `.src` as KUKA KRL, `.mod` and `.prg` as ABB RAPID, a file with lines starting `MoveL`, `MoveJ`, `MoveC` as robot moves in CSV, and anything else as a path file. The subsets, and what is refused with its line, are listed in the [user guide](user-guide.md#programs-g-code-and-robot-programs).

- **Arcs**: G2/G3 in the plane of G17 (X, Y), G18 (Z, X) or G19 (Y, Z), clockwise as seen from the plus side of the normal (Z, Y, X). The centre is the start plus I, J, K, or from R: on the chord's perpendicular bisector at sqrt(R² − d²/4) from its middle, to the right of the chord for G2 with R > 0 (the shorter arc), to the left with R < 0. Start and end must lie within 1e-4 of the radius (and 1 µm) of the centre. The direction is turned into the planner's (`cw` seen with the first axis right and the second up on two axes; from +z, -y or +x on three) by the orientation of the plane's axes among the machine's. The plane's normal goes with the arc (`Piece::Arc::plane`, from G17/G18/G19 by position, from the three points of a MoveC or CIRC): on three axes or more a half turn, whose end lies opposite its start, is in that plane, where start, end and centre alone leave it open; a piece without a plane takes the first of the x-y, x-z and y-z planes that holds the start's radius.
- **MoveC and CIRC**: the circle through start, via and end, its centre s + ((|u|² w − |w|² u) × n) / (2 |n|²) with u = via − s, w = end − s, n = u × w; the direction by n against the planner's viewing side.
- **Feeds**: each move has the speed along the path it is capped at (G1/G2/G3 with F per minute, in length units, in degrees for a block that moves only rotary axes, and for a block of both the linear axes' distance at F sets the time and the rotary axes follow in it, so `G1 C90 F3600` takes 1.5 s and `G1 X10 C90 F600` 1 s; G2/G3 with I, J, K and no end is a full circle, planned as three arcs of 120 degrees; RAPID's speed, `v100` in mm/s or a speeddata's TCP speed; KRL's `$VEL.CP` in m/s for LIN and CIRC); the reading of F is Siemens SINUMERIK's with its default FGROUP (the geometry axes; Fanuc's counting of degrees like mm in a mixed block is not taken, no primary source). A run is planned within the axis limits with each piece's speed along the path capped at its own feed (`path::plan_feeds`: each piece's speed limit, and the speed its transition curves are sized for, no higher than its feed). In G-code F is modal and the moves between two G0 are one run, so a feed that changes between blocks changes the cap with no stop (`F600 G1 X10`, `F1200 G1 X20`, `F600 G1 X30` run 10 mm at 10 mm/s, 10 mm at 20 mm/s, 10 mm at 10 mm/s; the junctions are passed at the lower feed, and no corner is rounded or transition curve laid across the change); a corner stops the path as it does without a feed. A KRL or RAPID run follows the speed it was read with and the runs follow one another with a stop between; G0, `vmax`, PTP and robot CSV run at the axes' limits, as fast as the motors allow with `--time-optimal`. Before 14 November the feed capped each axis, and a diagonal ran up to sqrt 2 faster. On an arm in tool space (axes x, y, z, rx, ry, rz) a robot program's speed is the tool centre's, the position alone, and the reorientation has its own limit, `program.orientation_speed_rad_s` (default 500 degrees per second, the default of RAPID's `v_ori`; RAPID's own speeddata `v_ori` and KRL's `$VEL.ORI1` are not read): a move takes the longer of the tool centre's distance (along the arc on a CIRC or MoveC) over its speed and the angle between its two orientations over that rate, and its cap along the path, whose length counts the rotation vector's radians with the metres, is that length over that time (`program::tcp_cap`); a move that only reorients runs at the rate. G-code keeps its feed rule. The orientation goes by slerp on lines and arcs alike, at an even rate about one axis.
- **Orientations**: on a machine with the axes rx, ry, rz (an arm in tool space) RAPID's quaternion [q1, q2, q3, q4] (q1 the scalar part, normalised) and KRL's A, B, C (R = Rz(A) Ry(B) Rx(C), components left out kept) are turned into the rotation vector those axes take (`rigid::from_quaternion`, `rigid::log`).

- **Workpiece frame** ([`frame.rs`](../crates/sim-components/src/frame.rs)): p' = R p + t with R = Rz Ry Rx (`program.frame_turn_rad`) and t (`program.frame_origin_m`). The program is read from R^T (start − t), so that incremental moves and components left out refer to the workpiece, and each piece is then placed. An arc's axis (the normal about which it turns counterclockwise) is turned by R and its direction stated anew by the planner's viewing side. An orientation as a rotation vector becomes log(R exp(r)). Its two ends then lie differently far apart in the planner's length, which counts radians with metres: the caps are scaled by the ratio, so that the time of the move stays.
- **Drawings** ([`dxf.rs`](../crates/sim-components/src/dxf.rs)): a polyline's arc with bulge b turns by 4 atan b, its centre (1 − b²) / (4 b) of the chord to the left of the chord's middle. A rational spline is evaluated by de Boor's recursion at eight points a knot span and laid as the planner's smooth curve through them. A rounded square of side a and radius r comes out 4 (a − 2 r) + 2 π r long, with its four arcs as arcs.

## Corner blending

`effects.corner_blending`: the next cycle segment starts while the current one still has its braking ahead, and the remaining distance of the old move is added on top of the new one. The lead is the smallest of `profile.blend_time_s`, the braking time of the current move and the ramp time of the next. It happens only where the machine need not stop: the segment has no dwell, no gripper action, no press, no command to a valve and no sensor to wait for, no axis reverses, and no other blend is under way.

Because both moves are on their ramps, the speeds add up to no more than either cruise speed on lift-traverse-lower cycles. For other shapes of cycle the sum of two segments on one axis is not checked against the limits.

## Path planners

Source: [`path.rs`](../crates/sim-components/src/path.rs) and `path/`. Both planners turn lines, arcs and splines into poses at times, one per profile cycle, which then run as a trajectory. A *corner* is a junction where the direction turns by more than 1 mrad; both planners stop there, unless `profile.corner_tolerance_m` rounds it (below).

**Corner rounding (`profile.corner_tolerance_m`, `round_corners`).** A corner between two lines with directions t_a and t_b is replaced by a curve from d before the corner to d after it, a polynomial in u from 0 to 2d:

```text
p(u) = corner − d t_a + t_a u + (t_b − t_a) (u³ / (4 d²) − u⁴ / (16 d³))
```

It leaves and arrives in the lines' directions at a speed by u of 1 and with no second derivative at either end, so the path has no step in position, direction or curvature (G2), and no axis's acceleration steps. Its middle is 3 d / 16 · (t_b − t_a) from the corner, 3 d sin θ / 16 off each line for a turn θ; there it turns at a curvature of 3 |t_b − t_a| / (d |t_a + t_b|²), for a right angle 3√2 / (2d), a radius of √2 d / 3. d is chosen so that the curve's largest distance from the two lines (measured at 65 places, it scales with d) is the tolerance: d = 16/3 of it at a right angle, where the tightest radius is 2.51 times the tolerance (a circular fillet of the same deviation would have 3.41 times: the curve pays for G2 with a tighter middle). d is no more than half of either line, so two rounded corners never overlap. The curve is a spline span for the planners. A turn of nearly half a circle (the curve would nearly stop) and a corner on more than six axes stay stops.

A corner next to an arc or a spline (`round_corner`) is rounded by the quintic Hermite curve in u from 0 to h = 2d that leaves the piece before d back from the corner with its direction t₀ and curvature vector k₀ and arrives d on along the piece after with t₁ and k₁, at a speed by u of 1 at both ends (in τ = u / h):

```text
p = p₀ + h t₀ τ + h² k₀ τ² / 2 + (10 (p₁ − p₀) − h (6 t₀ + 4 t₁) − h² (3 k₀ − k₁) / 2) τ³
    + (15 (p₀ − p₁) + h (8 t₀ + 7 t₁) + h² (3 k₀ / 2 − k₁)) τ⁴ + (6 (p₁ − p₀) − 3 h (t₀ + t₁) − h² (k₀ − k₁) / 2) τ⁵
```

so the path keeps its place, direction and curvature at both ends (G2); between two lines (k = 0) it is the curve above. Its deviation is measured at 65 places against the parts of the two pieces it replaces (as broken lines of 64 parts each), and d is scaled by the tolerance over the deviation until the deviation is within 2 % below the tolerance (at most 30 times, at most half of either piece). A line into an arc of 1 m radius at a right angle with 0.1 mm starts the curve 0.533 mm before the corner, as between two lines, the arc's bend over d being d² / (2R) = 0.14 µm; the curve ends with the arc's curvature of 1 / m (`a_line_arc_corner_is_rounded_within_the_corner_tolerance`). What remains of the arc is the same arc from the curve's end on; of a spline span the polynomial from that parameter on. The largest d is not the quickest: a rounding shorter than the way the speed needs to fall and rise only lengthens the crawl, and at a low jerk limit a stop can be quicker than any rounding. So each corner takes the d up to that one for which the way from the middle of the one leg to the middle of the next takes the least time under the axis limits (`corner_time`), or stays a stop. That is an estimate per corner, so the whole path is then timed within the axis limits (`quickest_corners`) at the tolerance and at the powers of two below it, with the corners alone and with curves laid along chains of short lines (below), and with a stop at each corner; the quickest is planned. A larger tolerance so does not make a path slower, but for up to 1 % where a smaller one happens to fit better; on paths of more than 100 pieces fewer tolerances are tried, above 800 only the given one. Test: `a_right_angled_corner_is_rounded_within_the_tolerance_at_the_hand_calculated_radius`.

**More than three axes.** A line runs on any number of axes. A spline runs on two to six: the cubic spline through all positions of its via points, its parameter the straight distance over all axes. An arc on three axes or more (`arc,` the end with a position per axis, the centre with three) lies on the first three as on the delta, and the other axes (a SCARA's or the D4's turn, an arm's orientation in tool space) go evenly with the distance along the arc (`Geo::Carried`): the piece counts the distance over all axes, sqrt(L² + |Δ|²) for the arc's L and the change Δ of the other axes, so that its direction has length 1 as on a line. Test: `a_four_axis_arc_keeps_its_fourth_axis_linear_in_the_arc_length`. An arm's orientation (rx, ry, rz) goes along by the quaternion slerp between its two ends, as on a line (`Geo::Slerp`; on an arc `Geo::Carried::turn`, `arc_on`): the tool turns at an even rate about one fixed axis, which per component of the rotation vector it would not where the two rotation vectors are not parallel. Where they are (`one_axis`), slerp and per-component interpolation are the same and the piece is timed as before. Transition curves and eased splines stay two- and three-axis things.

**Pieces that are one curve ([`chords.rs`](../crates/sim-components/src/path/chords.rs)).** Lines that lie on one straight line and arcs on one circle, at one feed and in one direction, are one piece (`merged`, within 1 nm), so the plan does not depend on how often a program cuts them; a dwell or a change of the corner mode still ends the path there. With a corner tolerance, a chain of short lines that turn little from one to the next (at most 0.35 rad), as a CAM writes a curve, is laid as one smooth curve within the tolerance (`smoothed_chords`): a chord of length c on a curve that turns by θ per chord lies c θ / 8 inside it, and the spline goes through the corners moved inwards by half of that. A half circle of 50 mm radius in 90 chords at F6000 on two axes of 10 m/s² and 100 m/s³ so runs nearly as the one G2. Long lines beside a chain stay lines, and what does not fit into the tolerance keeps its corners.

### Within the axis limits (default)

Each piece gets one speed, acceleration and jerk limit along the path that hold on all of it:

- **Line:** the tightest of limit / |direction component| over the axes.
- **Arc of radius R:** the direction turns through the axes, so the smallest limit of any axis holds for the length of the vector. Along the path (t) and towards the centre (n), at the speed v:

  ```text
  acceleration = t · dv/dt + n · v²/R
  jerk         = t · (d²v/dt² − v³/R²) + n · 3 · v · dv/dt / R
  ```

  The limits are shared out 3 : 4 : 5. Acceleration: 0.6 along, 0.8 towards the centre. Jerk: 0.4 for the ramps and 0.4 for v³/R², and 0.6 towards the centre. So v ≤ min(v_max, sqrt(0.8 a R), cbrt(0.4 j R²)), and the acceleration along the arc is at most min(0.6 a, 0.2 j R / v).

- **Arc with other axes carried along** (a helix, `Geo::Carried`): with s the share of the piece's distance that is on the arc, it counts as an arc of radius R / s² for the acceleration and R² / s³ in place of R² in the jerk's v³ term.
- **Torsion** (a spline span on three axes or more): the jerk has a third part, b · v³ κ τ along the binormal. It takes the share g of the jerk limit that v³ κ τ needs at the speed the full limit allows, at most 0.3 (`BINORMAL_SHARE`), and the other two parts take sqrt(1 − g²) of their shares, so the three stay within the limit together; on its own the binormal caps v at cbrt(0.3 j / max κτ). A plane curve has g = 0.
- **Orientation by slerp** (an arm's line `Geo::Slerp`, or an arc whose orientation turns by slerp): the rotation vector's rates are not the chord's and the piece bends (up to 0.2 per rad on a quarter turn about a tilted axis). Its derivatives by distance p′, p″, p‴ are read along it (p′ and p″ at 257 places, the best place's parabola for the top of p′; p‴ by third differences at 33 places a twentieth of the piece apart), and per axis row w, with P1, P2, P3 the most of |w · p′|, |w · p″|, |w · p‴|: v ≤ min(v_max / P1, sqrt(0.5 a_max / P2), cbrt(0.25 j_max / P3)); the acceleration ≤ min((a_max − P2 v²) / P1, 0.25 j_max / (3 P2 v)); the ramps' jerk ≤ (j_max − 3 P2 v a − P3 v³) / P1 (`sampled`). A turn about one fixed axis does not bend (P2 = P3 = 0), and the limits are those of a line over P1.

- **Junction** (no corner): the direction may turn a little and the curvature may jump (line into arc), which steps the axis speeds and accelerations. Taken over one profile cycle, each of the two steps may use half an axis's jerk limit. For a line into an arc that is v = sqrt(0.5 j T R): 0.07 m/s for 0.1 m at 100 m/s³ and a cycle of 1 ms. Transition curves (below) take the jump away.
- **Transition curve:** counts as an arc of its tightest radius R. Its curvature changes along it by dk per distance, which adds n · v³ · dk to the jerk; that gets 0.4 of the 0.6 towards the centre, and the 3 v dv/dt / R term the other 0.2. So v ≤ cbrt(0.4 j / dk) in addition, and the acceleration along the curve is at most 0.2 j R / (3 v).

- **Spline span:** consecutive `spline` pieces are one cubic spline through their points: the parameter u runs with the straight distance between the via points, each span is a cubic in u, and first and second derivative by u agree at every via point, so position, direction and curvature have no step there. At an end the curve takes the direction of the line or arc it joins (the first derivative is that unit direction); without one it ends with no second derivative. The derivatives at the points follow from a system with three entries per row. Each span is one piece for the timing. Distance along it is a table at 65 values of u (five-point Gauss-Legendre per part), inverted by Newton's method. Its curvature k = (p′ × p″) / |p′|³ and the change of curvature per distance are taken at 257 places; the largest of each, raised by 5 % for what lies between, give the span its limits like a transition curve: an arc of radius 1 / k_max with dk = max |dk/ds|. So a span runs no faster than its tightest place allows, and the speed changes from span to span, not within one. Where a spline joins a line or an arc the curvature steps, and the junction rule above slows the path there, unless a path tolerance lets the spline's end be eased (below). A span is a polynomial of the fifth degree where it was eased, a cubic elsewhere. A curve whose |p′| falls below 0.05 anywhere (1 on average) is refused: its via points and end directions would make it turn back on the spot.

Look-ahead then lowers the junction speeds until every piece is long enough to change from the speed at its start to the speed at its end. On each piece the speed goes by a jerk-limited ramp to the highest speed the piece has room for, stays there, and goes by a second ramp to the speed at its end. Two cycles at steady speed are kept on either side of a junction.

**Chains.** Ramped piece by piece, the acceleration is zero at every junction, which costs time where the path does not need it (a line in 200 slightly different feeds). So the pieces between two stops are also planned as one: the speed limit along all of them is a curve over the distance, and one jerk-limited run follows it, with the acceleration carried across the junctions. At a junction the steps of direction and curvature take their part of the jerk limit, up to half of it, and the ramps the rest. The quicker of the two timings is taken; a stretch of more than 100 pieces is planned as a chain only. Both planners do so.

### Transition curves (`profile.path_tolerance_m`)

With a tolerance above zero, both planners time a changed path: where a line and an arc, or two arcs, meet in the same direction, a curve is put in whose curvature k goes evenly with the distance from that of the one piece to that of the other (a clothoid). At the speed v the acceleration towards the centre then changes at the rate v³ dk / L instead of stepping (L: length of the curve, dk: step of the curvature, 1/R for a line into an arc).

Such a curve does not fit between a line and a circle that touch. It fits when the circle is moved in by

```text
e = L² / (24 R)          first term; the code solves the exact length by halving
```

So every blended arc keeps its centre and gets the radius R − e, and the curves replace about L/2 of the pieces on either side of each junction. The planned path is nowhere further from the given one than the largest e, which `path::deviation` reports. Each arc gets its own L:

```text
L = min( max over the arc's two junctions of v³ dk / (0.4 j),  sqrt(24 · tolerance · R) )
```

with v the speed limit of the slower of the two pieces of a junction and j the smallest jerk limit of any axis. With an arc moved in by its e, a line beside it is apart from it by e and the curve there comes out about L long. Two arcs turning opposite ways are apart by the sum of their e, which fits whatever their L. Two arcs turning the same way are apart by the difference of their e (the tighter one moves in more), which is positive only for one L: arcs that hand over to one another turning the same way share one L, the longest any of them needs and the shortest any of them allows. Each curve is then fitted exactly: its length is the one for which the circles that fit its two ends are as far apart as the real ones, and it is turned and placed so that they coincide. A point on the curve is the direction added up along it (Simpson's rule, 64 intervals).

**An arc with one end fixed.** An arc at a corner, at an end of the path, or where a spline joins it has to end at that end where it is given to, in the given direction. If its other end meets a line or an arc in its direction, its circle shrinks by s and its centre moves towards the fixed end by s: the new circle passes through the fixed end in the same direction (it touches the old one there from inside), and is inside the old one by s (1 − cos φ) at the other end, φ being the angle the arc turns through. That gap is made e = L² / (24 R), so s = e / (1 − cos φ), and the curve towards the line or the next arc is fitted as above (next to an arc the gap is taken as e for that arc's moving in, and the curve is fitted to where the circles are). At the angle θ from the fixed end the new circle is r − sqrt(r² − 2 s (r − s)(1 − cos θ)) from the old one, which grows up to θ = π, where it is 2 s: about e at the free end of an arc of up to half a turn. An arc that turns further gets s ≤ tolerance / 2, so e = (tolerance / 2)(1 − cos φ) and a shorter L (`an_arc_fixed_at_one_end_that_turns_three_quarters_gets_its_curve`: 270°, r = 0.1 m, 0.1 mm: s = e = 0.05 mm, L = sqrt(24 e r) = 10.95 mm, 0.1 mm reported). The larger of e and that distance is reported. This is done for arcs whose radius stays above half of what it was, not for a whole turn (no free end); for a quarter turn s = e, and the numbers are those of a free arc (`an_arc_at_an_end_or_a_corner_gets_its_transition_curve`: 15.49 mm, 0.3957 m/s into the arc instead of 0.0707 m/s at 0.1 mm).

**On three axes.** A line that meets an arc in its direction lies in the arc's plane, and so does a line or an arc that meets that line in its direction and lies in the plane (to 1 nm). Such a run of pieces is blended in its plane, on the coordinates along the first arc's start and its direction there, with the speeds of the pieces in space, and laid back into space; the curves keep their plane, and the deviation is the one in the plane. A line between two arcs in different planes lies in both and is cut in half, each half going with its arc. Two arcs that meet in their direction in different planes keep their junction, which the path passes at the junction speed: a curve between them would have to turn from one plane into the other (with torsion), and the planar fit has no counterpart there. Spline junctions are eased as on two axes. `a_path_in_a_tilted_plane_gets_its_transition_curves` (delta, a quarter arc of 0.1 m in a plane tilted by 30°, 0.1 mm): L = sqrt(24 e r) = 15.49 mm, e = 0.1 mm reported, 0.551 s against 0.616 s within the axis limits.

**A spline eased into a line or an arc.** A spline leaves a line or an arc in its direction at a speed by u of 1, but with the curvature its via points ask for, so the curvature steps by dk at the junction. With a tolerance the span next to the junction gets, over a length l from the junction (u from 0 to l, w = u / l),

```text
delta(u) = D · l² · w² (1 − w)³ / 2
```

added, D being the change of the second derivative across the direction that makes the curvature at the junction that of the neighbour (|D| = dk). delta has no value, first or second derivative at w = 1 and only the second (D) at w = 0, so the junction keeps its place and direction, the curvature there becomes the neighbour's, the rest of the spline stays as it was, and the eased part is a polynomial of the fifth degree, timed as a span. The largest of w² (1 − w)³ / 2 is 0.01728 (at w = 0.4), so the spline moves by at most 0.01728 dk l², and

```text
l = min( sqrt(tolerance / (0.01728 dk)),  9 · 1.05 · dk · v³ / (0.4 j),  half the span )
```

The second term is the length needed: at the junction the curvature changes per distance by 9 dk / l (the third derivative of w² (1 − w)³ / 2 at 0 is −9, and nowhere larger), and with the margin of the spans' limits that has to allow the speed v of the slower of the two pieces. The third keeps the via points where they are. Each junction gets its own l. The curvature overshoots on the eased part by up to 0.36 dk (the second derivative of w² (1 − w)³ / 2 falls to −0.36), and the change of curvature at the junction is about nine times that of a clothoid of the same length, so an eased junction is passed more slowly than a clothoid would allow: about 1.8 times for the same deviation (a clothoid between a spline and a line would need the spline moved as an arc is, which a spline cannot be without changing its via points). Example (`a_spline_eased_into_a_line_is_entered_at_the_hand_calculated_speed`): a span leaving a line with 10 1/m is eased over 24.06 mm at 0.1 mm and entered at 0.2189 m/s instead of 0.0707 m/s.

Limits: an arc with both ends fixed, or with one end fixed and an arc at the other, keeps its radius and gets no curve; where a curve would not fit (a wider arc moved in beside a tighter one that was not) both arcs stay as given; pieces too short for their curves halve L for the whole path, up to eight times, and then the path stays as given. What a curve takes of an arc is the angle from the arc's own end to where the curve meets it; curves that together take more than the arc has are too long, and so is a curve that turns half a circle or more (a tolerance that is large against a tight radius). The time-optimal planner times the same kind of path, with L and l worked out with the speeds its motors allow, so its curves can be longer than those of the plan within the axis limits, and its deviation (`path::deviation_time_optimal`) larger, up to the tolerance. One L still serves all curves between lines and arcs of a path: an arc whose own junctions would need less is moved in all the same by its e = L² / (24 R).

### As fast as the motors allow (`--time-optimal`)

The path the timing within the axis limits lays out (above, transition curves included, their lengths for the speeds the motors allow), timed point by point within what the motors allow. The jerk limits stay those of the axes, and so do the look-ahead over the junctions, the speed at a junction and the stop at a corner (`path::plan_time_optimal`).

**Places.** Each piece is read at places about 2 mm apart (at least 32 and at most 1000 per piece). With p′, p″ and p‴ the derivatives of the pose by the distance along the path there, the speed v and the acceleration a along the path give

```text
tool velocity      = v p′
tool acceleration  = a p′ + v² p″
tool jerk          = j p′ + 3 v a p″ + v³ p‴        (j: the jerk along the path)
```

and the rigid model gives each motor's torque as τ = c a + d v² + e: c per acceleration along the path, d per speed squared (the centripetal and Coriolis torque, `Machine::feedforward_torque_moving`, and the part of p″), e the torque that holds the tool there. With w the motor's angle per distance (central differences of the inverse kinematics) each place bounds:

```text
| w | v                                ≤  maximum speed (`drive.max_speed_rad_s`)
−T_b(| w | v)  ≤  c a + d v² + e      ≤  T_m(| w | v),   T(ω) = min(curve(ω), k_t I_drive) − (1 − profile.torque_reserve) · T(0)
3 | p″_i | v | a | + | p‴_i | v³       ≤  J_i − j_ramp | p′_i |      per axis i, J_i its jerk limit
```

Each motor has its own drive and motor (`[drive.<id>]`, `[motor.<id>]`, `[parts.<id>]`; before 14 November every motor had the shared `[drive]` here). T_m is what the curve gives in the direction the motor turns and T_b as it brakes, at the speed it turns: level up to the rated speed, then falling (linearly to the no-load speed, or as the d-q model has it with field weakening). The plan keeps back (1 − reserve) times the torque at a standstill at every speed, for friction and elasticity, which the rigid model leaves out and which do not shrink with the speed: up to the rated speed that is the reserve times the curve, as before; above it the room falls faster than the curve, and where the curve has less than that left the rigid torque has to stay as far on the braking side. Within a place the bound is taken at the highest speed of the range, as the curve does not rise (`MotorCurve`, read at 257 speeds up to the maximum and taken at the next one up). **Friction** comes off the motoring side of T at each speed: the shaft's steady friction and the gearbox's drag, c tanh(ω / ω_s) + b ω + T₀ (ω / n₀)^(2/3) (`PlanLimits::friction`, from each motor's own config as `mech::ShaftFriction` reads it, without the breakaway's Stribeck rise), and per place the guides' friction as torque at the motors where the machine gives it (`Machine::rigid_friction`: machine files, each guide's Coulomb and viscous force on its axis through the map of the rigid forces, behind a lossy gearbox over its efficiency), c + b v at the speed v along the path, and on the machine files each guide's Stribeck rise on top (`Machine::rigid_friction_rise`, a [level, speed] per guide and motor): f(v) = c + Σ level · exp(−(v / v_s)²) + b v. It is taken at its largest over the speeds up to the place's (none at a standstill) off the room on its side; with rises of either sign on one motor (two axes that turn against each other) the largest is found among the ends and the interior extremes of f, by bisection of every change of sign of f′ on a grid 2 % apart from a thousandth of the least Stribeck speed to six times the largest (`Friction`, `two_rises_have_the_extremes_of_their_sum`). As the motor brakes, friction would help; that is not counted. Before 14 November only the reserve stood for friction: the XYZ portal's Z motor held to 0.2 N m (0.04 N m kept back) has 0.02 + 1e-4 · 400 = 0.06 N m of shaft friction at 400 rad/s and 0.02 N m of the Z guide's, and its run asked for more than its peak; now the path down and across (0.1, 0.1, 0.02), (0.3, 0.2, 0.2) takes 1.064 s instead of 0.886 s without friction, and at its fastest upwards (249 rad/s) the holding torque 0.0686 N m and the friction fit under the curve less the reserve (`a_motor_whose_friction_exceeds_its_reserve_is_planned_slower_within_its_peak`). Before 14 November the plan stopped every motor at its rated speed with its full torque: no plan used the curve above it. The single axis now cruises a 1 m move at up to 398.8 rad/s, 420 − 106 · 0.76 / 3.8 (`the_time_optimal_plan_turns_a_motor_above_its_rated_speed_along_its_curve`). With `effects.drive_current_limit` the drive holds the current to `ratings.drive_max_current_a`, so T is also no more than the reserve times the torque of that current (`DriveParams::torque_of`, with saturation where it is on): a single axis whose drive gives 2 A to a 0.45 N m/A motor accelerates at (0.8 · 0.9 N m · i / r ∓ F) / m up and down a 30° incline (`the_drive_current_limits_the_time_optimal_acceleration_to_the_hand_calculated_one`: 26.186 and 32.590 m/s², 0.68649 s at the top speed less 1 %, below). Gravity counts for each direction as it is (before 13 November | e | was taken off both). The plan keeps 0.02 % of T back for what falls between two places. A place's **top speed** is the highest at which it holds all of its bounds without acceleration.

**Gearbox and pulley.** Where the machine reports a gearbox's output torque (`gearbox.<motor>.output_torque`) and the config rates it, `ratings.gearbox_max_torque_nm` (M2max) or `pulley_max_torque_nm` (the pulley sits on the output; the lower of the two counts), the output torque is a row too: the ratio i times what the motor gives less what turns the inertia at the gearbox's input (rotor and gearbox, J_in), with the motor's angular acceleration w a + w′ v² (w′ by second differences of the inverse kinematics along the path):

```text
−M  ≤  i ((c − J_in w) a + (d − J_in w′) v² + e)  ≤  M,      M = profile.torque_reserve · min(M2max, pulley rating)
```

The reserve is the motor's: the rigid model leaves out the output's friction and the elasticity's swing there as well. The output torque is what the load takes, whatever the gearbox loses. What it loses the motor gives on top: with the efficiency η (`gearbox.efficiency`, with `effects.gearbox_efficiency`) the motor gives J_in (w a + w′ v²) + (τ − J_in (w a + w′ v²)) / η while it drives the load (the load's torque turns the way the motor turns) and J_in (w a + w′ v²) + η (τ − J_in (w a + w′ v²)) while the load drives it (it brakes the load). For a motor that turns forwards along the path that is the larger of the two forms, for one that turns backwards the smaller, whatever the sign of the load's torque and of the rotor's own J_in α: so the η form holds against both bounds, and the 1 / η form against the high bound where the motor turns forwards and the low bound where it turns backwards (`Place::against`). Friction, which helps braking, is not counted: it is nil at a standstill, and the bound holds at every speed. With the 1 / η form alone against the high bound, a rotor whose inertia outweighs a load that pushes on would have been planned over its torque (0.4227 N m on a 0.4 N m bound in the unit test). On the single axis with η = 0.9 accelerating takes 0.0075 + 0.017 / 0.9 = 0.026389 N m per m/s² against 0.0245 lossless: 15.158 m/s² instead of 16.327, and braking 0.0075 + 0.017 · 0.9 = 0.0228 N m per m/s²: 17.544 m/s² (`a_lossy_gearbox_lowers_the_time_optimal_acceleration_by_its_loss`). A gearbox enters the plan where it is rated or lossy. Where it binds, a single axis accelerates at 0.8 · M / 0.085 N m per m/s² (`a_gearbox_or_pulley_rating_that_binds_limits_the_time_optimal_acceleration`: 94.118 m/s² at M2max 10 N m, 75.294 m/s² with the pulley rated 8 N m). On the shipped delta it binds (0.8 · 192 N m at the output against the motors' 0.8 · 15 N m · 20): its line across the range takes 0.432 s instead of 0.414 s with the gearbox rated 192 N m (`--set ratings.gearbox_max_torque_nm=192`; the shipped SP+ 100 was rated 278 N m then and is rated 347 N m now, and its line takes 0.414 s; both without the limits over the cycle, with them 0.436 s and 0.423 s), and each output torque stays within 0.8 · M2max (0.1 %). A holding torque beyond M is refused (`error-path-torque`).

**Guides.** Where the machine gives its guides' loads in the rigid model (`Machine::rigid_guide_loads`: a load at rest plus the size of a part linear in the tool's acceleration; the T-gantry, the single axis, the linear delta's carriages (the part of the rods' pull and the carriage's weight at right angles to its column, at rest and from what accelerating the plate takes, m a, through the same rods), the linear motor axis (attraction and weight, nothing from the acceleration along the rail) and machine files (weight and press, and an overhang's tilt and side load, m a (2 |lever| / spacing (+ 1)))) and the config rates them (`ratings.guide_max_load_n`), each guide is a row with the same room both ways: | g · (a p′ + v² p″) | ≤ R L − rest, R = `profile.torque_reserve`, as the motors keep R of their torque: the rest is for what the rigid model leaves out (vibration, friction). Before 14 November the guides used their whole rating. On the T-gantry the X guide carries m_X g + | 2 m_Z a_x (z_com − z) / s | and the Z guide | m_Z a_x | (1 + | 2 (z_com − z) / s |); rated 150 N, a line along X at z = 0.35 m accelerates at (150 − 107.87) / 5.833 = 7.222 m/s² (`the_guide_load_rating_limits_the_time_optimal_acceleration`). A load at rest beyond the rating is refused (`error-path-guide`). No reserve: what friction adds to the acceleration the motors command (`commanded_ax`) is not in it.

**The rest of what the verdicts judge (since 15 November 2026).** The plan reads every rating whose verdict depends on the motion at a point of the path, so that a time-optimal plan, run, passes its own checks:

- **The drive's maximum current**, `ratings.drive_max_current_a` ("drive-peak-current"), whether or not `effects.drive_current_limit` holds the drive to it (before, the plan read it only with the effect on, while the verdict judges it always): T is no more than the torque of that current.
- **The gearbox's input speed**, `ratings.gearbox_max_input_speed_rpm` ("gearbox-input-speed"): the motor's maximum speed is the lower of its own and that.
- **Speed ratings keep a share back** for the velocity loops' following (`PlanLimits::speed_kept`): a plan at the motors' 420 rad/s ran the T-gantry's up to 420.66 rad/s, and "motor-speed" failed by 0.16 %. The share is the most over the motors of `path::speed_kept_of`: a PI velocity loop on a ramp of acceleration a, with the share f of the torque J a from the precontrol, lags by at most (1 − f) a / ω_n, ω_n = sqrt(k_i / J), and that over the motor's top speed is kept back, at least 1 % (`SPEED_KEPT`) and at most 50 %; J is the rigid model's inertia at the place the plan is at (since 25 November 2026 each place of a piece keeps back the share of its own pose, with its own trains, inertia and jerks: `PlanLimits::kept_at`, `the_share_kept_back_is_taken_at_the_place_not_the_start`; `PlanLimits::speed_kept` is the start pose's, which the pieces' pre-timing keeps) and a what the torque reserve gives, R T_peak / J (`the_speed_kept_back_follows_the_velocity_loop`: k_i = 100 N m/rad, J = 0.01 kg m², 1000 rad/s² with half the torque precontrolled lag by 5 rad/s, 0.025 of 200 rad/s). With the shipped full precontrol it is the 1 %: the top speed of the single axis is 0.99 · 314 · 0.02 / 5 = 1.2434 m/s where it was 1.256 m/s. On top, where a motor's drive train is elastic (`Machine::trains`: the gearbox's spring K1 in series with the belt sections; behind a screw or rack K1 holds the converter's spring already, and the train is the elastic model's two-mass mode, `the_screw_axis_train_is_its_two_mass_mode`; the rotor on one side, the rest of the motor's rigid inertia J at the start pose on the other), the speed its twist adds (`path::train_speed`): two masses on a spring k, the load's share s of J and its frequency w = sqrt(k / J_load) with the motor held, the motor driven with the rigid J a(t), run ahead of the common speed by s j / w² while the acceleration changes at the jerk j (the most the axes' jerk limits give the motor, `control::motor_jerks`), and by at most s a W / w² after a step of the acceleration a (the swing's own W = w / sqrt(1 − s)), the lower of the two (`an_elastic_train_puts_the_motor_ahead_by_the_hand_calculated_speed`: J_m = 1e-4, J_L = 3e-4 kg m², k = 30 N m/rad, 1e6 rad/s³ put it 7.5 rad/s ahead on average over the ramp; `an_elastic_train_after_a_step_of_acceleration_leads_by_the_swing`: a step of 1e3 rad/s² 4.743 rad/s). The T-gantry's corner timed with the axes' jerk at 2000 m/s³ ran its motors to 420.7 and 423.5 rad/s with the 1 % alone, past the drive's 420 (with the belts rigid 416.5); with the trains' 2.6 % to 414.3 and 416.8 rad/s (21 November 2026; 414.4 and 416.7 before the runs met at their exact crossing) (`a_jerky_corner_on_the_belt_gantry_keeps_its_motors_within_their_speed`). The shipped jerks keep the shares within 1.0 to 2.1 %. An arm whose joints couple through the load (`JointMachine::trains`: each joint's M_kk with the others held) rings lower with its motors held than the trains: the hexapod's lowest held mode is 183.2 Hz, its trains 289.6 Hz. The jerk term takes the trains' frequency rightly: with motor k driven and the others held the twists y obey M y″ + K y = M e_k a, so under a jerk y_k′ = [K⁻¹ M]_kk j = M_kk j / K_k (K diagonal), which is the modal sum of the held modes' column k, Σ φ_ki (M φ_i)_k / ω_i² (K⁻¹ = Φ Ω⁻² Φᵀ); the lower modes come in through the step's swing alone, Σ |φ_ki (M φ_i)_k| / ω_i, which the cap's s a W / w² does not hold. On the default cycles the cap is not the one taken: at the start pose the jerk is 2.8e-4 to 7.6e-3 of a W on the tripod, the hexapod, the wafer handler and the joint-kit SCARA (21 November 2026), and the trains keep back 0.0044 to 0.015 rad/s on the tripod and the hexapod (of 620 and 615 rad/s), 0.0015 to 0.078 rad/s on the wafer handler (of 838).
- **The braking power**, `ratings.braking_resistor_peak_w` where the config rates the DC link (`dc_link_capacitance_uf`; "braking-resistor-peak"): as a motor brakes at the speed ω its torque is held to P / |ω| as well, the mechanical power, which while braking exceeds the electrical by the losses, so the bound is on the safe side; a line-up that brakes through one Braking Module (`drive.braking_module`) shares P out evenly over its motors. Up to the speed P / (m a_max) the motor's torque binds, above it the power: the single axis held to 50 W brakes at no more than 50 / (6.125 kg · v), 6.565 m/s² from 1.2434 m/s (`the_braking_resistor_bounds_the_time_optimal_deceleration`; the speed levels of the runs make it up to 4 % softer). A braking that the DC link cannot take is not available. The resistor's mean power ("braking-resistor-continuous", over the whole cycle with its dwells) is not a bound at a point of the path: it is among the limits over the whole cycle (below).
- **The machine's own parts** (`Machine::rigid_checks`): for each check of `Machine::rating_checks` the machine gives the value of its signal in the rigid model at a tool pose, speed and acceleration (NaN for a life or a signal the rigid model does not give). The joint machines give their mechanism's signals and each joint's force M q″ + h: a screw's speed and d n ("screw-speed", "screw-dn"), its axial force ("screw-buckling", "screw-static"), a rack's feed force ("rack-feed-force"). The plan reads each at rest, at the acceleration 1 and at the speeds 1 and 2 along the path, which gives c a + b v + d v² + e, and keeps | c a + b v + d v² + e | within the limit: the reserve's share of it where it grows with the acceleration (as the torques), the speed kept back off it where it is a speed alone, and all of it (times the margin) for a limit of the plan itself (a `plan.` signal: the flange's angular speed and acceleration, judged on the planned motion, which the rigid model gives exactly), less, where it grows with the acceleration, what the controller's cubics between the plan's points add: where a ramp of jerk J ends in a plateau the C2 spline overshoots the plateau by up to 0.0851 J h, the Hermite cubic by 0.138 J h with the five-point slopes and 2/3 J h with the neighbours' (which it takes next to the trajectory's ends), so the plan keeps back 0.0851 (with `profile.trajectory_spline = "hermite"` 2/3) of the quantity's change per acceleration times the ramps' jerk (and, per axis the piece bends, that axis's jerk left beside the ramps') times the cycle; the palletiser's turn uses 9.93 of its 10 rad/s² (2/3 · 100 rad/s³ · 1 ms = 0.067 back; before 17 November the reserve's 8, and with nothing kept back for the cubics its cycle timed time-optimal reached 10.003). A value that bends upwards over the acceleration (the planar motor's coil loss goes with the force squared) is held by its chords instead: from its value at rest straight to the acceleration, and to the deceleration, at which it meets its room, and on a bend to that v² too; it lies under them in between. The part b v takes its room off its side at its most over the speeds up to the place's, as the guides' friction does. A value at rest beyond the limit is refused (`error-path-rating`). The 1.6 m screw whirls at 1250 r/min: the plan runs it at 0.99 · 1250 / 60 · 0.02 m = 0.4125 m/s (`the_time_optimal_plan_keeps_the_screws_speed_rating`); a rack rated 500 N over the service factor 1.25 pushes 80 kg at 0.8 · 400 / 80 = 4 m/s² (`the_time_optimal_plan_keeps_the_racks_feed_force`). A rack's feed force is the force over the efficiency while the pinion drives and times it while the load drives it back (`RackPinion::feed_force`), so where the load at rest pulls against the motion the force is not of the form c a + b v + d v² + e and the fit from the four readings is not exact there.
- **The joints' friction** (`Machine::rigid_friction` of the joint machines: each joint's Coulomb level and viscous part through its ratio and what a screw or rack passes on), taken off the motor's room as the guides' friction is. Before, the plan of the joint machines left it out: the linear motor axis's friction took some 210 N of its 900 N at 6 m/s, and the run asked 944 N of the motor ("motor-peak" 1.05).
- **A margin** `profile.time_optimal_margin` (1 in the shipped configs; at most 1): the share of every limit the plan may use, on top of the reserves. It multiplies the torque reserve, the belt's share, the speed ratings and the braking power, so 0.9 plans at 90 % of the limits (`the_time_optimal_margin_plans_at_its_share_of_the_limits`).

**The limits over the whole cycle** (`profile.time_optimal_cycle_limits`, on in the shipped configs; `control::cycle`). The plan above is timed first and judged as a whole: "motor-thermal", "motor-s1", "drive-current", "gearbox-continuous", "gearbox-life", "gearbox-gearing-life", "gearbox-thermal-speed", "strain-wave-life", "guide-life", "screw-life", "pulley-bearing-life", "motor-bearing-life", "gearbox-thermal", "guide-thermal" and "braking-resistor-continuous", by the verdicts' own code (`analysis::verdicts`, the drives' loss and thermal functions, the DC link's account `LinkAccount`). The load they judge comes from the rigid model along the plan, dwells and payload changes included, not from a simulation: its torque with the machine's friction (`Machine::steady_friction`), the process's force (a cut, a press force) and the gearboxes' losses. What the simulation adds is the load's swing on the drive train's springs and in its backlash: on the time-optimal cycles the simulated RMS torque of the motors near a limit is up to 7 % above the rigid one (the four-arm delta's lightly loaded arms 8 %, the four-axis delta's 12 %), and with `effects.joint_elasticity` off within 1.2 % on the four-arm delta and 0.3 % on the rotary table and the parallel SCARA's arms; friction, torque ripple, saturation and the winding's heating change it by at most 1 %. How long a swing lasts depends on the loops and on the couplings between the motors: a two-mass swing worked out per motor (`Machine::trains`) missed the simulated RMS torque by −35 % to +11 % with the damping assumed between 5 % and what the velocity gain gives, so it is not used. The torque therefore counts 5 % higher, at a gearbox's output 12 % (its peaks swing about the rigid ones, by up to 11.5 % in the cubic mean), the braked energy 10 %. That is an empirical reserve, not a bound. It was checked on 60 simulated cycles: the seven machines slowed as shipped and the SCARA and the three- and four-axis deltas, each as shipped, with twice the payload, a fifth of the dwell, a motor of 0.7 of the rating, and these together. Every one passes every check over the cycle, the fullest at 0.98 of its limit. A cycle that cannot pass with these reserves is judged with 2 % before it is refused: so slow, nothing swings, and the simulated torque was 1.6 % over the rigid one.

If all pass, the plan stays as it is. If not, each motor whose check fails gets a budget: of torque for heat, current and wear, of speed for what is braked and the gearbox's thermal speed (one for all motors on a shared DC link). A check of no one motor (a guide's life, a part's rise) turns the budget of all. First the plan without budgets is judged as if passed 32 times slower: what fails even then, no budget helps, and the cycle is refused at once (`error-cycle-limits`); the belt pulleys' bearings are left out of this, because their film grows with the speed (a_ISO), so that they may last less at a crawl. Else all budgets are turned together, each by the power law through its last two plans (the first time by the square of the RMS law), until each check is at 0.98 to 1 of its limit or the time no longer changes, in at most 12 plans where one of them passes. What is returned has passed as a whole. The machine is read once per path, and each plan only timed anew.

The torque budget b is what a motor may give beside the torque that holds the tool, and it falls with the speed as b sqrt(1 − v / V), V = sqrt(3 a₀ L / 8), a₀ the acceleration b gives at a standstill and L the path's length. That is the least copper loss for the time: with the price λ of the loss the Hamiltonian 1 + λ a² − 2 λ a · a + p v = 0 gives a² = (1 + p v) / λ, so every move of a cycle starts at the same a₀ = 1 / sqrt(λ), whatever its length, and from rest to rest its speed is a parabola, whose top is V. A friction or weight that does not change leaves this as it is. For one axis and an inertia the loss ∫ a² dt over a distance d in the time T is 12 d² / T³; a trapezoid of thirds takes 13.5, a triangle 16. On the rigid single axis (0.8 m, 0.3 s rest, 0.13 A RMS allowed) the optimum is 1.0095 s, a trapezoid 1.0415 s, the plan 1.0190 s: 0.9 % over the optimum (`a_time_optimal_line_under_an_rms_limit_takes_the_hand_calculated_least_loss_time`). The linear motor axis, whose friction, iron loss and jerk limit the hand calculation leaves out, is at 0.770 s against 0.768 s of a numerical optimum (a quadratic programme over the moves' accelerations, at the same RMS force and jerk limit). With several motors, a speed limit or a changing inertia the law is near the optimum, not proven to be it. Against a scan of 49 × 49 pairs of budgets, the plan was as quick as the best (to the scan's grid, 0.3 %) for the two arms of the parallel SCARA and for torque and speed of the rotary table and the linear motor axis, and 0.4 % slower on the flying saw.

A path (`--time-optimal`, OPC UA, the app) is judged as its analysis judges it: run again and again with 0.3 s of rest after it: the D3's line across its range takes 0.423 s, where the 0.414 s of the plan without these limits fail "motor-thermal" (119 of 100 K) and "braking-resistor-continuous" (127 of 100 W). A program whose every move has a feed is not judged: the plan cannot slow it. Nor is a cycle with a cam or a conveyor (`[conveyor]`): the cam or the belt sets its motion. A cycle's budgets are found when the simulation is built or its config changes; that takes one plan more than before where nothing binds, and some 3 to 12 where something does: 0.1 to 0.5 s of processor time on the shipped machines (0.4 s on the URDF arm, 0.2 s on the parallel SCARA). The palletiser and the spatial cable robot take 2.5 s with or without these limits, for reading their paths.

**Lives and the parts' heat** (since 24 December 2026). A guide's load along the plan is that of `Machine::rigid_guide_loads`, a pulley bearing's the belt's pull at rest in the pose (what accelerating adds to one side it takes from the other), a screw's or strain wave gear's damage rate that of `Machine::rigid_checks` with the steady friction in its load; their cubic means over the distance give the lives by the verdicts' formulas. The part of a load that comes from accelerating counts 12 % higher, as at the gearboxes, a pulley's, screw's or strain wave gear's load as a whole 2 %. The two halves of a preloaded nut count with the sum of their rates, up to 7 % more load than the pair's own formula gives. A life has two ways to bind: the load, which the torque budget lowers, and the hours, which a slower cycle stretches; a load that only rests (the carriage on the single axis) leaves distance per hour, and the plan then runs the line at the mean speed the life allows (0.8 m in 1.0334 s by hand for 20 000 h at C = 373.6 N, `a_time_optimal_line_under_a_guides_life_takes_the_hand_calculated_time`). With `effects.part_heating` each gearbox's and guide's settled rise is its resistance times its mean loss: in a gearbox the drag at its input and what the teeth, and a rack or worm behind them, take of what they pass on (a brake's share less what the friction behind them already took), in a guide its friction times its speed. That heat goes with the top speed squared more than with the torque, so a speed budget keeps it, and the profile is a trapezoid, not a parabola (`a_time_optimal_line_under_a_gearboxs_rise_takes_the_hand_calculated_time`). Against the simulated cycles the predicted lives are 0.6 to 1.1 of the simulated ones where the load is one that wears (the T-gantry's guides, whose load swings with the bridge's yaw, 1.3), the predicted rises 0.95 to 1.2. Asked for 1.3 times the hours its shortest-lived part lasts at full speed, the linear delta, the platform on screws, the screw axis and the SCARA run slower and last them in the simulation (`a_cycle_is_slowed_to_the_life_asked_for`).

Not in the plan: the settling at the targets, an own check a machine gives no rigid value of (the crane's hoist brake, the parallel SCARA's stroke screw), what vibration alone puts on a lightly loaded wrist gear, and whatever the full model adds to the rigid one beyond the reserves. A short piece whose speed curve rises into its end faster than a run from the end can follow at the jerk (the four-arm delta's 25 mm descent from its place pose, 195 m/s² against 2500 m/s³) was refused as a crawl until the run was let rise to the slowest speed of the rest of the piece. It is planned since, and a run no longer keeps to places beyond its own end: 25 mm whose top speed rises evenly from 0.1 to 2 m/s take 0.074 s (0.263 s before 26 December), where the jerk alone would allow 0.068 s.

Test over the machines (`crates/sim-machines/tests/time_optimal.rs`, one test per machine of `MACHINES`): each machine's cycle, timed with `profile.cycle_timing = "time_optimal"`, run and judged with the shipped config, passes every verdict the plan keeps ("motor-peak", "motor-speed", "drive-peak-current", "gearbox-peak", "pulley-torque", "gearbox-input-speed", "guide-load", "belt-tension", "belt-least-tension", "braking-resistor-peak", those over the whole cycle and the machine's own checks with a rigid value).

**Jerk along the path.** On a line the ramps may use the axes' jerk limits in full: j_ramp = min over the axes of J_i / | p′_i |. On a curve they get 0.4 of the least of that over the piece, and the rest of each axis's limit is for the terms of speed and acceleration (the third bound), as `curved` shares it out for the plan within the axis limits.

**The speed curve.** Each piece gets a curve of the highest speed it may follow (`path::smoothed`, as squared speeds x at its places): it starts at the places' top speeds and is only lowered, in sweeps forwards and backwards, until its acceleration x′ / 2 is within 0.9 of what the places allow at its speed (where a slow place would come too fast to brake for, the curve comes down to it in time) and its jerk, v times the change of x′ / 2 per metre, within half of j_ramp (a peak too sharp is lowered onto the bound, a dip too sharp gets its sides lowered). It never falls below the slowest place's top. The rest of the acceleration and of the jerk is for a run to catch up with the curve and follow its bends (`the_speed_curve_comes_down_to_a_slow_place_within_its_acceleration_and_jerk`: from a place at 0.5 m/s among places at 1 m/s, 10 m/s² and 10 mm apart, x rises 0.25, 0.43, 0.61, 0.79, 0.97, 1 m²/s²).

**The runs.** Between the speeds at its junctions a piece runs: two cycles steady where a junction is passed at speed, a run up from its start to its top speed, cruise, a run down to its end (`path::follow`; the run down is planned from the end backwards under the bounds for braking). A run is integrated in steps of a quarter of the profile cycle at a constant jerk per step. Each step the acceleration rises at j_ramp as far as three things allow: the most acceleration the places allow ahead (worked out at 32 speed levels between zero and the curve's highest, each torque row at its worst speed up to the level, the jerk bound at the level; the run takes the level of the highest speed it reaches if its acceleration falls to zero from there, v + a² / (2 j_ramp); lowered ahead of where it falls by j_ramp times the least time between two places, so that the jerk can follow it); that it can still fall to zero just as the speed reaches the top speed ((a + Δa)² ≤ 2 j_ramp (top − v)); and that it can still come down onto the speed curve with the jerk left beside the curve's own (y² ≤ 2 k g for the acceleration y above the curve's and the gap g to it), unless falling to zero at once keeps the speed below the curve all the way. So a run rises along the most acceleration, meets the speed curve, follows it up and down, and goes on to the top speed; until it brakes for the top speed it is the same run whatever the top speed. On a line with constant limits this is the jerk-limited ramp of the plan within the axis limits, to a fraction of a step.

**The top speed** of a piece is the highest, up to the curve's highest, for which both runs reach it before they meet and the cruise between them holds at every place it passes, found by halving to 1e-9 of it. A higher top that fits is the quicker, since the runs are the same until they brake for it.

**Joining on the curve** (`curve_join`). Where the runs would meet while the speed curve still rises or falls, a top with no acceleration makes the plan cruise below where they meet, and a piece that has to slow down below both its end speeds somewhere has no top at all. So each piece is also timed by two runs with no top, each following the curve as far as the piece goes (it aims 0.1 % below it, as it comes onto it from both sides; one that gets above the curve started faster than the curve lets it slow down, and is refused), joined at the first place where the run from the start is as fast as the run from the end: there both are on the curve, at its speed and acceleration (to 0.02 % and four steps' jerk), and the plan switches from one to the other directly. The quicker of the two timings is taken. Test: `a_path_without_the_forced_cruise_is_quicker_than_with_it`.

**Junction speed.** A junction is passed no faster than `junction_speed` allows (the step of the axes' rates, as within the axis limits) and than the speed curve of either piece allows at the junction (its last or its first place, from where the curve can still slow down), and no faster than a run into either piece from there, after its two steady cycles, can follow its curve; the look-ahead then lowers it until both pieces fit. Before 14 November it was no faster than the slowest place of either piece: two tangent arcs of 0.2 and 0.1 m radius, the second slow (0.05 m/s) only at its far end, are now joined at sqrt(0.5 · 100 · 0.001 / 5) = 0.1 m/s, the junction's own limit, not at 0.05 m/s (`the_junction_of_two_arcs_is_passed_at_the_hand_calculated_speed`). Where the speeds the look-ahead gives leave a piece that does not fit, that piece's two junctions fall back to the rule before (where that is slower) and the look-ahead runs again, as long as pieces are left that do not fit (at most once per piece; then the whole path as before 14 November, which until then was taken at the first such piece).

**Singularities.** Where the inverse kinematics gives no finite angle, or a motor turns more per distance along the path than its top speed times 1000 s over the piece's length (`singular_turn`: crawling slower than the length over 1000 s would be needed; at most 1e6 rad per metre: 400 rad/s on a piece of 2 m gives 2e5), or the plan would take more than 1000 s (`PLAN_LONGEST`) (a crawl near a singularity, a pose per cycle without bound), the path is refused (`error-path-singular`; `the_time_optimal_plan_refuses_a_crawl_that_would_take_unbounded_poses`).

**Long plans.** A plan within the axis limits, as a program with a feed gets, of more than ten million poses (2.8 hours at a profile cycle of 1 ms) is refused as well (`error-path-long`; `programs_beyond_any_plan_are_refused_in_bounded_time` in sim-machines): a feed of 0.000001 mm/min would otherwise be planned until the memory is full.

**Cycles** (`profile.cycle_timing = "time_optimal"`). Each cycle segment is planned so, rest to rest, from where the segment before ended: the straight way as one line, a segment with via points along its path. A config whose segment cannot be planned so from the segment before is refused (`profile.cycle_timing`); the first segment, from the start pose, falls back to the timing within the axis limits where it is refused. The single axis's segment 0.1 → 0.9 m takes 0.8 / v + v / a + a / j = 0.71970 s with 0.8 · 0.5 N m and v = 1.2434 m/s (0.71404 s before 15 November, at 1.256 m/s) (`a_time_optimal_cycle_segment_takes_the_hand_calculated_time`).

So every planned pose keeps each motor's torque from the rigid model within its curve less what the reserve keeps back, each motor's speed within its maximum speed, each rated gearbox, pulley and guide within its rating, and each axis's jerk within its limit. The tests check that on the planned poses by differences over one cycle, with a margin of 0.1 %. Planning a path takes 2 to 21 ms (release build; see the table in docs/development/PROGRESS.md), against 0.2 to 1 ms with one limit per piece.

Where the holding torque alone is above the reserve at a place of the path, the path is refused (`error-path-torque`).

**Belt tension as a limit.** Where the config rates the belt (`ratings.belt_max_tension_n`, `belt_min_tension_n`), the rigid model also gives each belt section's tension at each place (`Machine::rigid_tensions`). It is linear in the acceleration, T = c + g · acceleration: the belt pulls the moved masses (not pulleys and rotors) and keeps its length, Σ (T_i − P) L_i = 0 over the geometric section lengths (the elastic law to first order in T / EA). T-gantry, with F_x = (m_X + idlers + chain) a_x and F_z = (m_Z + idler) a_z + m_Z g:

```text
d1 = −((F_x + F_z) L2 / 2 + F_x L3) / (L1 + L2 + L3)      d3 = d1 + F_x      d2 = d1 + (F_x + F_z) / 2      T_i = P + d_i
```

Single axis, F = (m + chain)(a + g sin incline): T1 = P − F L2 / (L1 + L2), T2 = P + F L1 / (L1 + L2). Each section and place is one more row of the bounds, with the same room on both sides (the belt's vibration after a change of tension swings as far the other way, below):

```text
| g · (a p′ + v² p″) |  ≤  profile.tension_reserve · min( T_max − m − c,  c − T_min − m ),   m = profile.tension_margin_n
```

The margin m and the share are for what the rigid model leaves out. The margin is the guide friction the belt pulls, roughly absolute (coulomb plus viscous at top speed: 31 N on the default T-gantry). The share (0.5) is for the belt's vibration: a change of acceleration Δa in a ramp of time T_r on a lightly damped mode of angular frequency ω leaves a swing of g Δa |sin(ω T_r / 2) / (ω T_r / 2)|, up to g Δa itself when the ramp is quick against the period, so the full model's dynamic tension is up to twice the rigid one. A share of 0.8 without a margin (until 13 November 2026) let the full model pass the rating: 331.4 N on a 330 N rating at the default 100 m/s³, 405.5 N on 400 N at 2000 m/s³, and the slack side reached 0 N (−117 N with `belt_slack` off: the belt rings at about 18 Hz after a corner). With 0.5 and the margin the full model kept both ratings on every path, rating (330 to 1500 N) and jerk (100 to 5000 m/s³) tried on the default T-gantry, 40 m/s² and 2 m/s (`the_full_model_keeps_the_belt_ratings_on_a_time_optimal_plan_at_high_jerk`; `the_time_optimal_plan_keeps_the_belt_within_its_tension_limit`: 6.355 m/s² at the line's far end by hand, 7.05 m/s² where it accelerates (6.328 and 7.02 before the belt's vertical runs weighed on Z), each taken where it is, 358 N on the full model; without the limit 19.3 m/s² and 423 N). That is a judgement backed by those runs, not a proof: several quick ramps one after another can add their swings. A path on which the holding tension alone is beyond a rating less the margin is refused (`error-path-tension`). The shipped examples are not limited by the belt at their axis limits; the user guide's corner at 2000 m/s³ is (0.78 s → 0.80 s plus rest with one limit per piece, 0.79 s point by point; it went slack before).

Assumptions and limits: the rigid model, so no friction and no elasticity (that is what the margin and the share are for); the velocity and acceleration limits of the axes play no part; the plan is not proven the fastest one possible: the two runs of a piece meet on a cruise at no acceleration, so where they meet while the speed curve still rises or falls the top is a little below where they would meet; the speed curve keeps 0.1 of the acceleration and half of the jerk for catching up with it, and its sweeps stop at a change of 1e-7 of it (at most 300); a run's acceleration bound is taken at the worst speed up to its speed level (32 levels); on a curve the ramps get the share of the jerk its bends leave at the piece's own speed and acceleration ceilings, at least 0.4 (a slight curve keeps nearly all of it), and the jerk's three terms are bounded each by its size; the bounds are read at places 2 mm apart and taken as straight between them, with 0.02 % kept back; without a path tolerance it crawls into an arc as the plan within the axis limits does; what is judged over a whole cycle is in the plan only with `profile.time_optimal_cycle_limits` (the belt's tension, the drive's current, the gearbox's and pulley's torque and input speed, the guides' load, the braking power, the joints' friction and the machine's own parts are, above); the payload is as the machine has it when planning. Until 14 November 2026 a piece cruised at one speed between two ramps (where its speed limit rose and fell between them, at the lowest of it), passed a place slower than its top at no more than 0.9 of that place's speed, took the quickest of 16 + 16 top speeds, read each ramp's bounds at its worst speed up to the top, and took the lowest of three neighbouring places; the drive's current, the gearbox, the pulley and the guides were judged after planning only. The user guide's spline example then took 1.380 s (1.340 s on 17 November 2026, 1.349 s on 16 November), the T-gantry line at 300 m/s³ and a 400 N belt 0.851693 s (0.851565 s on 14 November, 0.857 s since the belt's own mass), the delta's line across its range 0.411 s, its motors' 0.8 · 15 N m through the ratio 20 allowed up to 240 N m on gearboxes rated 192 N m M2max (0.434 s at that rating; 0.412 s with the 278 N m the shipped SP+ 100 was rated then; both without the limits over the cycle). Until 13 November 2026 the plan had one speed and one acceleration limit per piece, from nine poses, shared out 3 : 4 : 5 on arcs: the line, arc, line of the user guide took 1.429 s (1.397 s now), its spline example 1.674 s (1.381 s now), a line across the delta's range 0.429 s (0.415 s now). Until 12 November 2026 this was the classic time-optimal parameterisation on a grid of points, without a jerk limit and smoothed by a moving mean (`profile.path_smoothing_s`, which no longer exists). It was faster (0.69 s against 1.43 s on the line, arc, line of the user guide) and passed the motors' limits on arcs, many times over on short ones.

## Input shaper

Source: `shape` in [`control.rs`](../crates/sim-components/src/control.rs).

Source: the impulses in [`shaper.rs`](../crates/sim-components/src/shaper.rs).

`effects.input_shaping`: a shaper on the position, velocity and acceleration setpoints. The shaped setpoint is a weighted sum of copies of the plan at multiples of half a damped period (`profile.shaper_type`, ZVD by default: three copies, now, half a period ago and a whole period ago). With `profile.shaper2_frequency_hz` above 0 a second shaper of the same type (its damping `shaper2_damping`) is convolved with the first: copies at the sums of the two shapers' delays with the products of their weights; every entry of `profile.shaper_modes` adds one more. The first and the second act on the axes of `profile.shaper_axes` (all where it is empty), an entry of `shaper_modes` on its own `axes` (all where it has none): each axis convolves the modes that act on it, so axes can have shapers of their own frequency and damping. For an undamped mode at f a ZVD shaper at f_s with no damping leaves |H| = cos²(π f / (2 f_s)) of the vibration, two convolved the product of theirs.

| Type | Undamped weights at 0, T/2, T, 3T/2 | Left at the design frequency, at ±20 % |
|---|---|---|
| `zv` | 1 : 1 | 0, cos(0.4 π) = 0.309 |
| `zvd` | 1 : 2 : 1 | 0, 0.095 |
| `zvdd` | 1 : 3 : 3 : 1 | 0, 0.030 |
| `ei` | (1+V)/4 : (1−V)/2 : (1+V)/4 | V, \|0.475 + 0.525 cos(0.8 π)\| = 0.0503 at V = 5 % |
| `ei2` (two-hump EI) | A : 1/2 − A : 1/2 − A : A, A = (3X² + 2X + 3V²)/(16X), X = (V² (sqrt(1 − V²) + 1))^(1/3) | 0, humps of V either side |

V is `profile.shaper_ei_tolerance`. Damped, weight i of ZV, ZVD and ZVDD is multiplied by K^i (and all divided by their sum): that cancels the decay between the copies, the textbook damped shaper, which leaves nothing at the design frequency. The damped EI shapers are solved, not weighted (weighting left V K^n / Σ a_i K^i at the design frequency, 0.0424 for V = 0.05 at ζ = 0.05): with r the mode's frequency over the design frequency and g = ζ / sqrt(1 − ζ²), the vibration left is |G(r)|, G(r) = Σ A_i exp(π r (t_i − t_n) g) exp(i π r t_i), t_i in half damped periods. The EI's unknowns are A_1, A_2, t_2, t_3 and its two flank zeros r_1, r_2, its six equations G(r_1) = G(r_2) = 0, |G(1)| = V and d|G|/dr = 0 at 1; the two-hump EI's are A_1..A_3, t_2..t_4, its outer zeros r_l, r_h and humps r_a, r_b, its ten equations G = 0 at 1, r_l and r_h and |G| = V with zero slope at each hump. Newton's method solves them from the undamped closed form, carried to the damping in steps of at most 0.01, to 1e-12 at the design frequency; damped, the two-hump EI is Singhose's (his curve fit for V = 5 % has the solved amplitudes to 6e-4 and times to 2 % up to ζ = 0.2). Where the iteration does not converge (damping near 1) the weighted shaper stands in. The residual vibration of a shaper is checked against Singer and Seering's e^(−ζωt_n) sqrt(C² + S²), C and S the sums of A_i e^(ζωt_i) cos and sin(ω_d t_i).

```text
K       = exp( −ζ · π / sqrt(1 − ζ²) )
T_half  = 1 / ( 2 · f · sqrt(1 − ζ²) )
shaped(t) = ( plan(t) + 2K · plan(t − T_half) + K² · plan(t − 2 T_half) ) / (1 + K)²
```

f `shaper_frequency_hz`, ζ `shaper_damping` (the ZVD; the other types likewise with their weights). A copy between two profile cycles is the plan itself at that moment, not an interpolation of the cycles around it: the shaper keeps the motion that made each stored cycle (a move with its blended tail, a path, a cam, a conveyor pass, a stop ramp, a setpoint from outside) and works it out there as the profile generator does at a cycle; where the plan stood (idle, a dwell, waiting for a part) it is where the cycle before left it. So the copies carry no interpolation error, and at a constant period the shaped setpoint steps per cycle by no more than the plan does (a cubic through the cycles overshot the speed limit by 2.6e-9 of it where the acceleration ended, straight lines kinked the shaped acceleration). The weights add up to one, so once the plan has stood still for a whole shaper the setpoint is the plan exactly. Where a cycle segment has a dwell or switches the payload, both wait until the shaped setpoint has arrived, the ceiling of the longest axis's shaper in profile cycles after the plan (ZVD ceil(2 · T_half / cycle), with a second ZVD ceil(2 · (T_half + T_half,2) / cycle)); the process force starts with the dwell. Segments without a dwell and without a gripper action go on with the plan. A plain move (`Move`) is no longer busy when its plan has arrived.

With `effects.shaper_follows_pose` the half period of the first shaper is that of the resonance the machine reports for the planned pose, and that of a second shaper (`shaper2_frequency_hz` above 0) the machine's second mode there of the modes a shaper acts on (`Machine::sway_modes`: by default `modes`; the crane gives its swings alone, the load's and with the hook block the double pendulum's upper one, not the load's bounce on its rope, which its mode list has second without the hook block: 8.30 Hz at the start pose); one the machine does not report stays at its frequency. The T-gantry reports two modes, the single axis one. `sim-cli modes` and the app's tuning panel show them over an axis's stroke. Its resonance also depends on the payload: when the gripper closes at the start of a dwell it drops (on the delta D3 from 41.5 to 27.2 Hz, on the palletiser from 10.63 to 8.29 Hz). The period does not step with it: a step in the delays reads the copies off other points of the plan at once, a step in the setpoint wherever the plan has not stood still for the whole shaper (the palletiser's plan stands 3 ms at the pick; holding the period while the plan stood and taking the new one when it moved stepped the setpoint by 16 µm against its speed, and taken at once the longer period reached back into the D3's lift and took an arrived setpoint 0.1 mm off). A change of the machine is told from one of the pose by asking the machine again at the last cycle's pose. From that cycle on, the half periods go over from the old to the new by the quintic smoothstep 10u³ − 15u⁴ + 6u⁵, over 1.875 · Δτ_max / 0.1 (Δτ_max the change of the longest delay), so that no delay changes faster than a tenth of the time passing (`SHAPER_RAMP_RATE`; each copy runs at 0.9 to 1.1 times the plan's pace). The delays keep a continuous first and second derivative, and the speed and acceleration setpoints are the shaped position's own rates, with each copy's (1 − τ̇_i) and τ̈_i (x_s' = Σ A_i v (1 − τ̇_i), x_s'' = Σ A_i (a (1 − τ̇_i)² − v τ̈_i), v and a the plan's τ_i ago). As every delay changes slower than time passes, the moment each copy reads only moves forward: a setpoint that has arrived stays on its target while the period goes over at rest. During the ramp the shaper sits between the old and the new resonance, and a dwell or a grip waits for the longer of the two spans. Without a change of the machine nothing ramps: a constant period, and a period following the pose alone, shape as before.

A changed shaper setting in a running simulation (the switch, the frequency, the damping, following the pose) is held back until the plan stands still and the shaper's store holds nothing but that pose. Then the setpoint is the plan with the old shaper and with the new one, and does not step. Taken at speed, the three copies of the plan were suddenly read at other delays, or two of them dropped, and the setpoint jumped by up to 16 mm on the T-gantry's X axis at 0.8 m/s.

When `profile.cycle_s` is changed in a running simulation, the stored plan of the shaper is read off again at the new spacing and every stored cycle count of the motion under way is converted, so the setpoint does not jump. The fieldbus queue keeps its count of cycles.

Following the pose applies to the first and the second shaper; the modes of `shaper_modes` keep their frequency. The optimiser (`sim-cli optimise`) switches the first and second shaper as before; it does not choose per-axis frequencies.

## Analysis quantities

Source: [`analysis.rs`](../crates/sim-components/src/analysis.rs) and `analysis/`.

**What is measured.** For a cycle: the simulation starts the cycle and measures its second pass, from the moment the first segment starts for the second time to the moment it starts for the third time. If a drive trips on DC link overvoltage before that, the drives are off and the cycle never gets there: the figures are then those of the run from its start to the trip, `duration` is that time, and the load is marked as tripped. For a path or trajectory: from its start to 0.3 s after its planned end.

Per motor, summed over every base step of the measured pass (N steps):

| Quantity | Definition |
| --- | --- |
| Peak torque | max \|τ\|. τ is the drive's torque from the winding current, before ripple and shaft friction |
| RMS torque | sqrt( Σ τ² / N ) |
| Cubic-mean torque | cbrt( Σ \|τ\|³ · \|ω\| / Σ \|ω\| ): weighted with the speed, so that a turn under load counts and standing still does not |
| Peak speed | max \|ω\| of the motor shaft |
| Utilisation | max of \|τ_demand\| / (torque the [torque-speed curve](#torque-speed-curve) leaves at that speed in the direction of τ_demand). τ_demand is the velocity loop's output after its filters and before the torque limit. The delivered torque is clamped to the curve and could never exceed it |
| Thermal utilisation | RMS torque / `drive.rated_torque_nm`. Not judged; `motor-thermal` judges the winding rise |
| RMS current | sqrt( Σ i² / N ) |
| Peak current | max \|i\| |
| Winding rise (settled) | With q = ϑ_rated / (1 + 0.0039 ϑ_rated) · (I_rms / I_ref)²: ϑ = (q + h) / (1 − 0.0039 q) (`DriveParams::settled_rise`). The copper loss with the resistance at that temperature, against the loss at I_ref: the rated current `motor.rated_current_a`, or with `effects.iron_loss` the stall current `motor.stall_current_a` (the rated current then carries iron loss too; an induction motor's I_ref takes its rotor's copper loss). h = ϑ_rated · P_iron / (R(ϑ_rated) I_ref²) is the mean iron loss's share (0 without the effect; with `effects.motor_thermal_nodes` the housing's share 1 − s of it). Infinite if 0.0039 q ≥ 1 |
| Energy in | Σ P · dt over the steps with P ≥ 0 |
| Energy regenerated | −Σ P · dt over the steps with P < 0 |
| Peak regenerated power | max(−P) |
| Largest regeneration | Most energy fed back in one unbroken stretch of negative power |
| Resistor energy, peak power | Σ and max of the simulated braking resistor's power (0 without `effects.dc_link`) |
| DC link peak voltage | max of the DC link voltage |
| Energy fed back into the mains | With `effects.regenerative_supply`: Σ of the power fed back into the mains, after the line module's efficiency (`analyze` column `mains_energy_j`) |
| Line module energy, peak power | With `effects.regenerative_supply`: Σ and max of the power through the line module either way, drawn from the line plus fed back (before its efficiency) |
| Mean speed | Σ \|ω\| / N, for the lives in hours |
| Gearbox life torque | Where the machine reports `gearbox.<motor>.output_torque`: ( Σ \|τ_out\|^(10/3) · \|ω\| / Σ \|ω\| )^0.3, Siemens' equivalent torque M2eq of its planet bearings' life |
| Output torque per speed band | Where the machine reports the output torque: its peak in each band of 5 rad/s of \|ω\| (`SPEED_BAND`), for the belt's tooth load |
| Radial load, equivalent | Where the machine reports `pulley.<motor>.radial_load`: cbrt( Σ F³ · \|ω\| / Σ \|ω\| ), sampled once per millisecond: the equivalent load P of a bearing whose load and speed change (ISO 281) |

With a shared DC link every motor reports the link's resistor, rectifier and line module, as above.

For the machine, sampled once per millisecond:

| Quantity | Definition |
| --- | --- |
| Belt tension, lowest and highest | Over all signals `belt.<n>.tension` |
| Belt slack time | Increase of `belt.slack_time` over the pass. Counted every integration step, so it also catches what falls between the samples |
| Radial load peak | max over all signals `pulley.<id>.radial_load` |
| Guide load | Per guide the peak and the cubic mean over distance, cbrt(Σ load³ \|v\| / Σ \|v\|) with v the guide's axis speed (as the pulley's radial load). The peak is the highest of all guides; the mean and the life are those of the guide that wears out first |
| Guide life | L10 = (C / P)³ · 50 km with C = `ratings.guide_dynamic_load_rating_n` and P that cubic mean; on rollers (`ratings.guide_rollers`) (C / P)^(10/3) · 100 km with P the mean of exponent 10/3 (ISO 14728-1) |
| Guide speed, guide life in hours | The mean \|speed\| of that guide's axis (the tool's speed along it, once per millisecond); L10 · 1000 / (v · 3600) h |
| Path error | Distance from the tool position to the polyline of the setpoints of the last 0.5 s (the nearest of its pieces). Peak and RMS. The tool position is the machine's tool state: on the T-gantry the tool tip over the floor, frame deflection included |
| Tracking error | The [tool position error](#tool-position-error): distance from the tool to the plan of the same moment. Peak |
| Dwell error | In the second half of a dwell: distance from the tool to the planned target. Peak. With input shaping the dwell starts when the shaped setpoint has arrived |

Notes:

- Path error looks only at the setpoints of the last half second: the piece of the path the tool can be near.
- The setpoints used are the controller's (after shaping, before the fieldbus delay), so a fieldbus delay shows in the tracking error.
- The lives (`pulley_bearing_life_h`, `gearbox_life_h`, `gearbox_gearing_life_h`, `motor_bearing_life_h`, `guide_life_h` in `analysis/life.rs`):

  | Life | Formula | Source |
  | --- | --- | --- |
  | Pulley shaft bearing | L10h = (C / P)³ · 10⁶ / (60 n): C = `ratings.pulley_bearing_load_rating_n`, P the equivalent radial load above, n the pulley's mean speed in r/min (the motor's over its own `gearbox.ratio`: a `[gearbox.<id>]` table over the shared one, `own_ratio`, so on a machine whose motors have different ratios each gearbox has its own output speed; the planet bearings' n2, the gearing's revolutions and the motor bearings' test for a ratio of 1 take the same) | ISO 281 basic rating life of a ball bearing (as SKF and Schaeffler print it); Siemens uses the same form for its gearboxes' output bearings, L10h = 30000 h · (F_R,eq allowed / F_R,eq)³ |
  | Pulley shaft bearing, a_ISO | L_nm = a1 · a_ISO · L10. a_ISO = 0.1 · [1 − x · (e_C · C_u / P)^(1/3)]^−9.3, at most 50, x = (2.5671 − 2.2649 / κ^0.054381)^0.83 for 0.1 ≤ κ < 0.4, (2.5671 − 1.9987 / κ^0.19087)^0.83 for 0.4 ≤ κ < 1, (2.5671 − 1.9987 / κ^0.071739)^0.83 for 1 ≤ κ ≤ 4 (κ above 4 as 4, below 0.1 as 0.1: a shortcut, the standard gives none there). κ = ν / ν1, ν1 = 45000 · n^−0.83 · D_pw^−0.5 below 1000 r/min and 4500 · n^−0.5 · D_pw^−0.5 from 1000 r/min (mm²/s, n in r/min, D_pw in mm). ν = `ratings.bearing_lubricant_viscosity_mm2_s`, e_C = `bearing_contamination_factor`, C_u = `pulley_bearing_fatigue_limit_n`, D_pw = `pulley_bearing_mean_diameter_mm`; κ at the pulley's mean speed. Without all four, a_ISO = 1 | ISO 281:2007, sections 6.3.3.2 and 6.3.3.3 (radial ball bearings), Table 13 for e_C; C_u ≈ C0 / 22 for ball bearings below 100 mm (its Annex B) where the maker gives none |
  | Gearbox planet bearings | L10h = 20000 h · (n2B / n2) · (M2N / M2eq)^(10/3): n2B = `ratings.gearbox_reference_speed_rpm`, M2N the torque it is stated at (`ratings.gearbox_life_reference_torque_nm`, from n2B's sheet; else `ratings.gearbox_rated_torque_nm`), n2 the output's mean speed, M2eq the gearbox life torque above | Siemens, configuration manual "Planetary gearboxes for S-1FK2 and S-1FT2 servomotors", 01/2023, section 6.3.3 |
  | Gearbox gearing | Palmgren–Miner: life = 1 / Σ (n_i / N_i) h over the cycle's torque spectrum above M2N, n_i the output revolutions per hour in torque band i (1 % wide from 0.1 N m, each at its upper torque; `MotorLoad::gearbox_torque_spectrum`, every step), N_i = 30000 · (M2max / M_i)^k; at or below M2N no damage, and no figure where the cycle never exceeds it. M2max = `ratings.gearbox_max_torque_nm`, k = `ratings.gearbox_gearing_wohler_exponent` (8.7, an estimate: the tooth root's S-N slope of case-hardened gears in ISO 6336-3, ln(3000) / ln(2.5)) | Siemens' two figures: M2N continuous, M2max for at most 30000 output revolutions (equipment manual 04/2025, chapter 6). Siemens' own damage sum is in its configuration manual, not in the repository: this is the textbook method on its figures, an estimate |
  | Motor bearings | L10h = (C / P)³ · 10⁶ / (60 n) · a1 with C = `ratings.motor_bearing_load_rating_n`, P the pulley shaft's equivalent radial load, n the motor's mean speed; only where the pulley sits on the motor shaft (the key set, and `gearbox.ratio` 1). Behind a gearbox the gearbox's output bearing takes the belt's pull and the motor's bearings carry none. C from Siemens' allowable radial force F for 25000 h at a mean speed n: C = F · (25000 · 60 · n / 10⁶)^(1/3), e.g. the 1FK2205's 1000 N at 1500 r/min and 20 mm from the shoulder, 13104 N (`catalog/siemens/motor_bearings_1fk2.csv`) | Siemens, S210 operating instructions 09/2022, sections 11.1.1 (about 25000 h at medium load) and 12.1.12 (the diagrams) |
  | Guide | L10 in km over the mean speed of its axis | The catalogue formula above |

  One bearing per pulley shaft takes all of the radial load (a config can fold a pair into one C, as the EXCT-30's does); no axial load. The bearing lives are multiplied by the life factor a1 of ISO 281 for `ratings.bearing_reliability_percent` R: a1 = 0.95 · (ln(100 / R) / ln(100 / 90))^(2/3) + 0.05, the Weibull form behind the standard's table (1 at 90 %, 0.64 at 95 %, 0.25 at 99 %); R from 90 to 99.95 %, others refused by `verdicts`. The guide life is not, its makers use factors of their own. a_ISO is on the pulley shaft bearing only: Siemens' figures for the planet bearings (20000 h) and the motor bearings (25000 h) are for their own lubrication already. The motors' own bearings have no figure in any shipped config: the belt does not pull on a motor shaft there (a gearbox, or Festo's drive head with a coupling, is between). The gearing's figure appears on the delta's first arm only (about 11600 h: its NRB080 runs up to 134 N m against 120 N m rated); the belt machines' cycles stay below M2N.
- The belt's teeth (`belt_tooth_utilisation`): no belt maker publishes a life in hours or load cycles, or a Wöhler curve, for polyurethane steel-cord belts (Megadyne's MEGALINEAR handbook, Gates' polyurethane belt catalogue and BRECO's data sheets were read; Optibelt's could not be reached). They size by the tooth load and the cord tension with a service factor, so this is a rating, not a life: per motor the highest over the cycle of τ_out / r · c_s / (F_spec(n) · b / 10 · min(z_m, 12)), with r = `geometry.pulley_radius_m`, c_s = `ratings.belt_service_factor`, F_spec the allowed specific tooth load at the pulley's speed n (`ratings.belt_tooth_load_n_cm` over `belt_tooth_load_rpm`, interpolated, held beyond the ends; each speed band taken at its upper speed), b = `ratings.belt_width_mm`, z_m = `ratings.belt_teeth_in_mesh`. Megadyne's method (handbook 02.2026, page 9). The cords are judged by `belt-tension`.
- The guide life is the catalogue formula and nothing more: no load factors for shock, temperature or hardness, no moments on single blocks (but on the [arm on a track](#arm-on-a-track), which reports its most loaded block), and a guide load that is itself an estimate from the rigid model. It is not validated.

## Verdicts

Source: `verdicts` in [`analysis/judge.rs`](../crates/sim-components/src/analysis/judge.rs). Each verdict is a value against a limit; it passes if value ≤ limit, except where noted. A rating that the config leaves out gives no verdict.

Per motor:

| Check | Value | Limit |
| --- | --- | --- |
| `motor-peak` | Utilisation | 1 |
| `motor-thermal` | Settled winding rise | `motor.rated_temperature_rise_k` |
| `motor-s1` | RMS torque, servo motors only, where the config has `motor.stall_current_a` (see [S1 check](#torque-speed-curve)) | The S1 torque at the mean speed (`s1_torque`) |
| `stepper-synchronism` | A stepper's highest load angle over the pass, electrical rad (above π it has lost steps); only for `motor.kind = "stepper"` on an open-loop drive (see [stepper motor](#stepper-motor)) | π/2, the pull-out angle |
| `stepper-torque-reserve` | The least share of its torque-speed curve a closed-loop stepper has left over the pass, 1 − the `motor-peak` value; only with `drive.stepper_control = "closed_loop"` (see [closed-loop stepper](#closed-loop-stepper)) | at least `ratings.stepper_torque_reserve` |
| `motor-speed` | Peak motor speed in rad/s, where the config gives a maximum speed (a catalogue motor does) | `drive.max_speed_rad_s` |
| `drive-current` | RMS current | `ratings.drive_rated_current_a`: the drive's rated output current (a drive by name sets it). The cycle's RMS against the rated current: the power unit warms in seconds to minutes, about as long as a cycle |
| `drive-peak-current` | Peak current; with `effects.drive_current_limit` the current the velocity loop asks for where that is higher (see [drive current limit](#drive-current-limit)) | `ratings.drive_max_current_a`: the drive's maximum output current. With the effect the simulated current stays within it, and a cycle that needs more lags and fails here; without, the motor's maximum current stays the limit of the run |
| `drive-overload` | With `effects.drive_overload`: the peak of the drive's thermal image when the cycle repeats for long (1 at the rated current held) | The image's trip level |
| `pulley-torque` | Peak torque at the gearbox output | `ratings.pulley_max_torque_nm` |
| `gearbox-continuous` | Cubic mean of the torque at the gearbox output, weighted with the speed | `ratings.gearbox_rated_torque_nm` |
| `gearbox-input-speed` | Peak speed in r/min | `ratings.gearbox_max_input_speed_rpm` |
| `gearbox-peak` | Peak torque at the gearbox output | `ratings.gearbox_max_torque_nm` |
| `dc-link-energy` | See below | room = ½ C (U_th² − U_bus²). A threshold at or below U_bus is refused as out of range |
| `braking-resistor-continuous` | See below | `ratings.braking_resistor_continuous_w` |
| `braking-resistor-peak` | See below | `ratings.braking_resistor_peak_w` |
| `dc-link-overvoltage` | Peak DC link voltage; only with `effects.dc_link` | `ratings.dc_link_overvoltage_v` |
| `drive-trip` | A drive tripped on its monitoring (`effects.drive_monitoring`); the row exists only after a trip other than the DC link's overvoltage, and fails | none |
| `line-module-continuous` | Line module energy / cycle time: its mean power either way; only with `effects.regenerative_supply` | `ratings.line_module_rated_power_w` |
| `line-module-peak` | Line module peak power either way; only with `effects.regenerative_supply` | `ratings.line_module_max_power_w` |
| `supply-power` | The energy from the supply over the cycle time: its mean power, with the line module's loss and that of the drives' electronics (`electrics::drive_losses`, the same as the cabinet's: the printed loss at rated current, else 25 W + 10 W/A · I_RMS); without the 24 V supply and other loads | `ratings.max_mean_power_w` |
| `press-force` | With a segment's `press`: how far the force is from its setpoint at the end of the hold, the worst of the cycle, N | `force_control.tolerance_n` |
| `press-overshoot` | The most the force went over its setpoint, as a share of it | `ratings.press_max_overshoot` |
| `press-travel` | How far the setpoint went on for the force, or the tool to its stop, m. Fails wherever the force or the stop was not found | the segment's `max_travel_m`, or its way |
| `press-margin` | The force loop's phase margin, degrees. Passes at or **above** the limit | `ratings.press_min_phase_margin_deg` |
| `liquid-spill` | With `[payload.liquid]`: the highest wave at the rim while the tool held the vessel, m | `payload.liquid.freeboard_m`, and no more than a tenth of the vessel's width |
| `pulley-bearing-life` | Rating life of the pulley shaft bearing, h. Passes at or **above** the limit | `ratings.required_life_h` |
| `gearbox-life` | Life of the gearbox's planet bearings, h; needs `gearbox_reference_speed_rpm` and the torque it is stated at, `gearbox_life_reference_torque_nm` or else `gearbox_rated_torque_nm`. Passes at or **above** the limit | `ratings.required_life_h` |
| `gearbox-gearing-life` | Life of the gearbox's gearing, h (see the lives above); no row where the cycle never exceeds M2N. Passes at or **above** the limit | `ratings.required_life_h` |
| `motor-bearing-life` | Life of the motor's own bearings, h, where the pulley sits on the motor shaft. Passes at or **above** the limit | `ratings.required_life_h` |
| `belt-tooth-load` | The belt's tooth load over its rating (see [analysis quantities](#analysis-quantities)) | 1 |

The braking checks need `dc_link_capacitance_uf` and `braking_threshold_v`. They come in two forms:

| | Without `effects.dc_link` (estimated) | With it (simulated) |
| --- | --- | --- |
| `dc-link-energy` value | Most the link would hold (the fill below, before the resistor) | ½ C (U_peak² − U_bus²) |
| Resistor needed | That fill > room | The resistor burned any energy |
| `braking-resistor-continuous` value | What spills over the room per cycle / cycle time | Resistor energy / cycle time |
| `braking-resistor-peak` value | Peak regenerated power | Peak resistor power |

`dc-link-energy` passes if the resistor is not needed, or if the config has a continuous resistor rating to fall back on. The two resistor checks appear only when the resistor is needed. The estimate keeps the link's energy account over the cycle's stretches of one sign (`MotorLoad::regeneration_events`): what a braking feeds back fills the capacitors, what is above their room goes to the resistor, and what the motor draws between brakings empties them first (down to the bus, no lower). Brakings with too little drawn between them add up, and the cycle is counted as repeated (the link enters it as the cycle before left it). A run keeps this account online (`analysis::LinkAccount`, the motor's room from its ratings at the run): it keeps the stretches only until the link has emptied or filled whatever it held (from then on one fill stands for any entry), so the list no longer grows by one per sign change of the power (about 90 per cycle, without bound at rest with noisy power); a load built by hand gives the list. It leaves out the link's own losses, so it errs high; on the T-gantry's motor b it gives the simulated link's 0.958 W, where all that is fed back would be 2.61 W (`the_estimated_braking_resistor_power_is_not_below_the_simulated_one`; single axis with 47 µF: 2 (2.983 − 0.620) J / 2.202 s = 2.146 W, `verdicts_match_the_hand_calculation_and_fail_where_a_part_is_too_small`).

For the machine:

| Check | Value | Limit |
| --- | --- | --- |
| `settling` | Dwell error peak | `ratings.settling_tolerance_m` |
| `settling-angle` | The same for the turning axes on their own (an arm's orientation, a turning tool or table), rad: no metres and radians added | `ratings.settling_tolerance_rad` |
| `tracking`, `tracking-angle` | The tool's most from where its setpoint was at the same moment while it moves (`tracking_error_peak`, lagging along the path included), of the axes in m and in rad each on its own; judged only where the config sets the limit, none shipped does. The drives' following error window (`drive.following_error_window_rad`, p2546) trips a drive at its motor; this judges the tool | `ratings.tracking_tolerance_m`, `ratings.tracking_tolerance_rad` |
| `belt-tension` | Highest belt tension | `ratings.belt_max_tension_n` |
| `belt-least-tension` | Lowest belt tension | Passes if it is **above** `ratings.belt_min_tension_n` and no section spent any time slack |
| `gearbox-radial-load` | Radial load peak | `ratings.shaft_max_radial_load_n` |
| `guide-load` | Peak load of the reported guide | `ratings.guide_max_load_n` |
| `guide-life` | Guide life in hours. Passes at or **above** the limit | `ratings.required_life_h` |
| `belt-tooth-jump` | With `effects.belt_tooth_jump`: how often the belt's teeth jumped over a driven pulley in the cycle (see [belt tooth jump](#belt-tooth-jump)) | 0 |
| `belt-span-resonance` | With `effects.belt_span_vibration`: the lowest distance of a span's first sideways mode from an excitation at steady speed, as a share of the mode (see [belt spans](#sideways-vibration-of-the-belt-spans)). Passes at or **above** the limit | `ratings.belt_span_resonance_band` |
| `gearbox-thermal` | With `effects.part_heating`: where the hottest gearbox settles on the cycle, R_th × its mean loss (`CycleLoad::part_rises`, see [thermal model](#thermal-model-and-view)); not judged on a direct drive, which has no gearbox | `thermal.gearbox_max_rise_k` |
| `guide-thermal` | With `effects.part_heating`: where the hottest guide settles on the cycle | `thermal.guide_max_rise_k` |
| `thermal-warm-start` | With `effects.thermal_warm_start`, where something that warms acts back on the run: the most a rise the measured pass started at lies from the one it settles at, K (see [thermal warm start](#thermal-warm-start)). No row: the pass started cold, or the change has no value (a run that stopped, a winding that does not settle), whose cause fails its own row (the trip's, `collision`, `motor-thermal`) | 0.1 K (`WARM_START_TOLERANCE_K`) |
| `thermal-cycle-repeat` | Only where no pass settled where it started, nor over a period (the row above is then the change left, or, at a jump of the settled rise, what is left of the balance between its sides): how far apart two passes started at the same rises settle, K. Beyond the tolerance the cycle's motion does not repeat itself (motion left over from one pass, a load still swinging, carries into the next), which no start temperature settles | 0.1 K (`WARM_START_TOLERANCE_K`) |
| `collision` | Where the config has obstacles: the least clearance to them over the run, m (see [obstacles and crash](#obstacles-and-crash)). Passes at or **above** the limit, never at a contact (clearance 0 or less). Without obstacles it is not judged, so it cannot fail | `profile.min_clearance_m` |
| `fits-space` | Where the config has [`[space]`](config-reference.md#space): how far the machine's parts stay inside the room over the run, m. Passes at or **above** the limit | 0 (1 mm through a wall counts as touching) |
| `self-collision` | Where the machine has two parts that are not joined: the least clearance between such parts over the run, m (the machine's own parts, under [obstacles and crash](#obstacles-and-crash)). Passes at or **above** the limit, never at a contact. No row where the machine cannot run into itself by its construction (`Machine::own_parts_apart`: the list of the checks not judged says why instead) | `profile.min_own_clearance_m`, without it `profile.min_clearance_m` |

Without `effects.part_heating` (or `effects.thermal_feedback`, which warms the parts too) the two thermal checks are not judged, as a rating left out is not.

Gearbox and pulley torques are those at the gearbox output, the signals `gearbox.<motor>.output_torque`, looked at every simulation step: peak, and the cubic mean cbrt( Σ |τ_out|³ · |ω| / Σ |ω| ). The rotor's own acceleration torque is not in them (it never passes through the gearbox), and the efficiency is: driving, the output carries η times what the gear's spring transmits, driven back 1/η times. The motor torque times the ratio, which these checks used before, reads too high while the motor accelerates its own rotor and too low while the load drives the gearbox back. On a machine that does not report the signal the three checks are not made. In the elastic model the peak includes the ringing of the gear's spring and the knocks of its backlash.

## Obstacles and crash

Source: [`collision.rs`](../crates/sim-components/src/collision.rs), `Sim::check_obstacles` and `Sim::pushes` in [`sim.rs`](../crates/sim-components/src/sim.rs), the drives' monitoring and fault reactions in [`fault.rs`](../crates/sim-components/src/fault.rs) and `Controller::react` in [`control.rs`](../crates/sim-components/src/control.rs). The config's `obstacles` are boxes with their edges along the axes of the 3D view. What can hit one is `Machine::collision_bodies`, boxes of the machine's scene at its state, and `Machine::collision_capsules`, its slanted parts as capsules (every point within a radius of a segment). By default the tool alone, as a point where the scene draws it; the T-gantry gives its Z axis, flange and payload, the single axis its carriage and payload, the D3 its platform and payload as boxes and its six forearm rods (radius 6 mm, half the 12 mm drawn) and three upper arms (20 mm) as capsules along the segments it draws, the D4 the D3's and its telescope's tube (15 mm) and inner shaft (8 mm) as capsules. The payload counts only while it is attached.

- **Clearance** between two boxes: the distance of their nearest points; where they overlap, minus the depth of the overlap: how far one would have to move to part from the other, along the axis where that is least. Between a capsule and a box: the least signed distance of the capsule's segment to the box, less the radius. The signed distance of a point to a box is convex along a line, so its least along the segment is found by a golden-section search to the last bit of the segment's parameter: exact, not a box around the slanted part (which made the D3's rods up to 95 mm and its arms 40 mm wider than they are until 14 November). A contact is a clearance of 0 or less. The clearance of the machine is the least over its parts and the obstacles.
- **Before a run** (`check_path`, `check_cycle`): the path is followed straight from pose to pose, at least every millimetre, with the machine at rest at each pose (`Machine::equilibrium`). The cycle goes from the start pose to its first target with the payload attached, then target to target with the payload as the segment before left it, and round from the last target to the first; a segment with via points follows the path the planner times through them. Corner blending is not followed: it cuts the corners, and the run is checked anyway. Reported are the least clearance and the first pose in contact.
- **The machine's own parts** (`PlanCheck::own`, a figure apart from the obstacles'): at every pose `check_path` samples, the least clearance between any two of the machine's own parts that are not joined, over `Machine::own_parts`: boxes, then capsules. A machine's drawing gives them (`OwnParts::drawn`, with the sizes the parts are drawn with, trim marked `seen` left out): a segment is a capsule, a box a box as it stands turned, a prism the box round its outline, a cylinder a box that turns a side towards the other part (never less than the cylinder, so its clearance is never too large; at most 0.41 of the radius too small where the other part stands across an end's edge). By default the parts are `collision_bodies` and the capsules of `Machine::self_collision_capsules` (by default `collision_capsules`). Box with box: `Aabb::gap`, turned ones by the separating axes and, where apart, the nearest edges; capsule with box: `Capsule::gap` in the box's own frame; capsule with capsule: the distance of the two segments (closest points of Ericson's *Real-Time Collision Detection* 5.1.9) less both radii, negative in an overlap (up to the radii's sum where the segments cross: the depth is not exact). Joined pairs: the drawn parts belong to numbered bodies, and the machine names the pairs of bodies that meet by design (`Mechanism::own_bodies`, `Machine::own_parts`); parts of one body are joined too. A machine file's bodies follow from its axes: parts that the same axes move are one body, bodies one axis apart meet at that axis's guide or bearing; its payload has a mass and no size and is none of them. Else those `Machine::connected_bodies` names; by default (`None`) those that touch (within 1 nm, `TOUCHING`: faces drawn at the same place miss by rounding), overlap or lie closer than `profile.min_clearance_m` at the machine's start pose, with the payload off and on (`PlanCheck::at_start`; a carriage on its rail, a payload on its carriage, a link at its joint), whatever pose a path starts from; a number of boxes and capsules the start pose did not show is joined at the first pose with it. The default rule cannot see a collision between parts already in contact, or nearer than the clearance, at the start pose: the four-arm delta's (delta-h4) rods of neighbouring arms, capsules 6 and 8, start within its 25 mm clearance and so are joined, though they come within 14.3 mm of each other at one pose of the shipped cycle. The chain machines with links (`Mechanism::collision_links`: the URDF arms, SCARA and palletiser; their drawn "link" bars, radius half the width) give the exact adjacency: link i with i + 1, across a link of no length (coincident frames of a spherical wrist) to the next that has one, and with the links of no length at that one's end (the point at a SCARA's flange, a quill's length from the arm before it whatever the pose); the tool's boxes with the last two links of a length and those after them (the flange box reaches back over the link before the last). The base and the motors are not among the parts. A delta's platform hanging loose on what is left of its rods (`rod_break`, `arm_break`) counts as it is tipped: its plate as bars along the edges and diagonals (capsules, `loose::Loose::plate`), its payload with the upright box round the tipped one (`scene_boxes`); a level box before 23 December. The cost is linear in the samples (n (n - 1) / 2 pairs per sample, most spared by the distance of the parts' extents; no allocation per pair, the table of joined pairs made once per number of parts); with fewer than two parts, or all joined, nothing is checked and `own` is `None`: "not checked", not "clear". It is judged against `profile.min_clearance_m` (`PlanCheck::own_fails`: below it, or touching) and reported by `run` and `verdicts` before the run; a time-optimal path that fails it is refused (`error-path-self-collision`). The run (`Sim::own_parts`) looks at the same pairs in the simulated state after the first base step and then every 1 ms (`OWN_PARTS_EVERY_S`: a look draws the machine, which on an arm costs about a step), also where the setpoint stands (a swinging load, a coasting axis); its least is `CycleLoad::own_clearance` and the verdict `self-collision`. The machines' steps are not touched: parts do not push each other in the simulation.
- **While it runs**: after every base step. The simulation keeps the clearance now and the least so far (`Sim::clearance`, `least_clearance`), marks the obstacles touched, and records the first contact: the time at the end of the step that found it, the tool's pose and its speed (the length of its speed vector) then, and the obstacle; with the crash also the largest contact force since and the impact energy (below).
- **The check** `collision` judges the run's least clearance (the way to the cycle and its first pass included) against `profile.min_clearance_m`. That key was the optimiser's clearance over pick and place; it is now the one clearance the machine keeps, from the obstacles as well. A time-optimal path that comes nearer to an obstacle than it, or touches one, is refused (`error-path-collision`); a path planned within the axis limits is planned all the same and reported. The cycle optimiser judges every candidate by the verdicts, so it takes no lower lift that comes too near, and lowers each lift no further than its traverse keeps the clearance (see Optimiser below).
- **The crash** (`effects.crash`): an obstacle pushes back on a part that goes into it, with its contact stiffness k and damping c (`stiffness_n_m`, `damping_n_s_m` in its entry; [estimate] 1e7 N/m, a steel fixture on a machine bed, and 1e4 N s/m, near critical for a few kilograms; [bounds] 1e6 to 1e8 N/m), F = k d + c ḋ for a depth d, pushing only. The axes in contact are blocked by it; the others go on, until the drives' monitoring trips them (below) and each stops by its fault reaction. The push is a spring on the motors' angles θ: before each base step, for every obstacle a part has come within 10 mm of, the depth d₀ of the rigid kinematics at the motors' angles (`forward`, then `equilibrium`, then the clearance, negated) and its slope g = ∂clearance/∂θ by central differences of 1 µrad are taken, and over the step d = d₀ − g · (θ − θ₀) and ḋ = −g · θ̇ at every stage of the integration, with the torques τ = F g added to the motors' torques; the work −∫ τ · θ̇ dt it takes out of the machine is integrated with the motion and booked as the budget's `crash` row (`Sim::crash_energy`: what the damping lost and the spring holds), and the budget of the move into a box closes as the others do. At rest against a box a drive at its current limit T_max with ratio i and pulley radius r pushes F = T_max i / r (the single axis: 3.8 · 5 / 0.02 = 950 N). Reported: the force now (`Sim::contact_force`), and in the first contact the largest force since (`peak_force`) and the impact energy (`impact_energy`: the most work the pushes had taken out of the machine at any time since, at the deepest point of an impact the kinetic energy it took). The single axis at 1 m/s into a box: 9.8 kN at the impact, 3.1 J, with the push at the carriage (7.2 kN and 1.3 J when it was pushed at the motor); held there it pushes 958 N, the torque ripple (2 %) at the angle its motor then stands at (950 N without the ripple). The contact's speed is the tool's at the start of the step that found it, before the push braked it. On a machine that takes a force at its tool (`Machine::set_tool_force`: the machine files' `ConfigMachine`, the joint machines of `chain::JointMachine` (screw, rack, linear-motor axes, rotary table, URDF arm, SCARA, palletiser, arm on track, mover track, hexapods, tripod, the crank and cam mechanisms) and the crates single axis, T-gantry, linear delta, H4, cable robots, parallel SCARA and wafer handler; the files' linkage, spatial delta and scissor, `sim_netlist::linkage`, `spatial` and `scissor`, J^T F on the arms in their equations of motion, not their feedforward (with bending arms P^T F on the elbows and their moves beyond the tubes; h' F on the scissor's angle), and with them the D2, D3 and the D4, whose turn takes the push's c component) the push acts there instead: d₀ is the clearance of the parts where they are (after the last step: the parts on the T-gantry's leaning Z axis stand back from its tool point by the lean), g is taken along the tool's coordinates x by the rigid kinematics, the force's generalised forces go into the machine's equations beyond its transmissions as the process force does, F · ∂v_tool/∂q̇ⱼ on each coordinate's rate (`sim_core::tool_force_on_rates`, exact since the tool's speed is linear in the rates; the joint machines take the joints' Jacobian and the links' bending modes' `flex_shift`; on the T-gantry the lean, sway and beam take their share, on the H4 with bending arms the elbows and their moves, with the amplifier's compliance the tool's turn; the extra axes of the parallel SCARA and the wafer handler's lift their own), worked out at every stage, and the work −∫ F g · ẋ dt is the `crash` row as before (the budget of the single axis's file into a wall closes to 3e-7 of the supply, the five-axis file's tilted tip onto a slab to 1.1e-7 (8e-8 before its X and Y belts were loops round their far idlers, 1e-8 while the depth was the rigid kinematics'); with the force put straight on the joints that one was 17 % off; the crates' moves into a slab close to between 3e-9 (tripod) and 2.3e-5 (T-gantry, 1.9e-5 the hexapod) of the supply and the potential energy's change, `collision.rs`). The contact's spring then acts on the load's own coordinates, the machine's highest frequency: over a base step with a push at the tool the sub-steps are four times finer (`PUSH_SUBSTEPS`; with `sim.substeps` alone the fourth-order steps left 3.5e-4 of the T-gantry's and 2.8e-4 of the hexapod's budget, falling with the third and second power of the sub-step), and finer still where a machine asks (`Machine::push_substeps`: the T-gantry with the lean four times more, its lean held by the contact's spring through its lever, a mode faster than the load's on the belt; its move into a slab left 6.3e-5 of the supply at four times, 2.3e-5 at sixteen). The joint machines take the push's Jacobian again only where the joints have moved 1e-5 from where it was taken (the hexapod's move into a slab: 39 s against 63 s). After each step the machine is given the push at the step's end, which the losses sampled then see. Where the parts that can touch do not move with the tool alone, the push acts on contact coordinates of their own (`Machine::contact_state`, `contact_placed`, the slopes taken by moving them, the work booked through their rates): the T-gantry with its leaning Z axis (with `effects.tool_flex`: the elastic model's own coordinates x, z, the frame's sway q, the lean u and the beam's deflection, so that the slopes along them are those of whichever part touches, the payload or the Z axis's foot, whose speeds differ by the lean's rate times their distance; pushed at the payload's point alone the foot, leaning on as the payload stood at the slab, went into it unheld and the move sprang back off it; `a_leaning_z_axis_is_pushed_on_its_coordinates_at_whichever_part_touches`), the crane's load (the hook's point with the payload under it, with `effects.hook_block` the hook block's and the payload's points; the bridge travelling into a slab, the payload stands at its face by F / k and the budget closes to 7e-8) the winder's dancer (its travel, in the dancer's balance; it stands on a slab by F / k at 141 N) and its rolls (their angles: a roll grows by the web's thickness a turn, so that the rewind grows into a wall beside it, F h / 2π at its shaft; `the_rewind_roll_grows_into_a_wall_beside_it`). Since 23 December also every joint machine of `chain::JointMachine` (its joints, driven and passive, and its links' bending modes, one-way ones too: a payload on a bending arm), the four-arm delta (its elbows' angles, with bending arms their moves out of the arms' planes, and the tool's own turn: its rods go with the slide, not with the tool's turn while the amplifier is twisted) and the wafer handler (its arm's coordinates, the bands' stretch among them, and the stroke). On the other machines every part that can touch goes with the tool's coordinates alone. `every_part_is_pushed_at_its_own_speed` checks it on every machine kicked off its rest: the slopes of each collision body along the contact coordinates times their rates are that part's own speed. A face that lies flat on an obstacle touches with all its corners: they share the push, d = Σ dⱼ³ / Σ dⱼ² over the corners inside, dⱼ each one's own depth (`collision::shared_depth`): d for a flat face and for one corner alone, smooth between the two, and force and slope come from the one energy ½ k d², which turns the face back flat. By the deepest corner alone the push jumped from one to the other and the hexapod's plate rattled on a slab, 2.4e-3 of the supply missing in the budget (`a_plate_pushed_flat_onto_a_slab_stays_level`). An obstacle does not rub on what it touches. A load on a soft belt then stops at the obstacle's face (0.096 mm in it at 961 N, F / k; the single axis crate 0.0943 mm at 943 N, its impact at most 0.38 mm deep), where pushed at the motors it swings on into it by its transmission's give (2.6 mm on the single axis's belt at 1 m/s, 2.8 mm in the test's move) and springs back. No machine keeps that since 22 November. The power identity is checked for every machine that takes the push: grad E · (ṡ with F − ṡ without) = F · v to 1e-5, v the contact coordinates' rates (`a_push_at_the_tool_works_on_the_machine_at_the_tools_speed`). With `effects.base_compliance` the base's deflections are contact coordinates of their own after the machine's (`base::Based::contact_state`): the slopes along them are taken by deflecting the base (the parts moved with it), and the push's generalised forces on them act on the base directly (`Based::pushed`); before, the push reached the base through the tool's move by the base's deflection, which is the touching part's only where it is at the tool (the T-gantry with its lean sprang back off a slab on its base). It does not act through the machine's outside force (`FrameMomentum::external` leaves it out: booked there and in the crash row it was counted twice, 9e-4 of the supply on the single axis); two-way (`effects.base_reaction`) its budget closes to 6.5e-7. Where an obstacle can push the base is always two-way, whatever `effects.base_reaction` says ([Compliant base](#compliant-base)): one-way its shift by the push was work that nothing gave, and the T-gantry with its lean sprang back off a slab. The machine files' outside force (`FrameMomentum::external`) leaves the push out too (`ConfigMachine`, the linkage and the spatial delta): there it pushed the base a second time, 2 F / k_base back (0.78 against 0.39 mm on the single-axis file, 0.129 against 0.064 mm on the planar delta file). Off, contacts are still found and reported, and the machine moves through the obstacle.
- **Moving obstacles** (`motion`, `sim_core::scene::Motion`): the box is a function of the time alone, put where it is after every base step (`Obstacle::move_to`). The clearance d changes with the machine and with the box: in contact F = k δ + c δ̇ with δ̇ = −∂d/∂φ · φ̇ − ḋ_box, where ḋ_box is the rate of the clearance by the box's own motion (a central difference over `SLOPE_STEP` of its way), and the depth runs on by −ḋ_box t within the step. Going at the same speed the damper takes nothing. The box works with P = −F ḋ_box, integrated with the motion (`Sim::obstacle_energy`): the machine gets F times its own speed, the contact keeps the difference, so the budget closes with the rows `obstacles` and `crash`. The first contact's speed is then the rate at which the clearance closed. A plan with times is checked against the boxes at those times, at least every millimetre of the tool or the fastest box (`check_timed`); one without against the box around each way from place to place (`Obstacle::swept`), larger than the room a slanted way really takes. With `wait` a move of the cycle is held at rest until the earliest start (every 10 ms within 60 s) from which the machine at rest at each pose of the move and its dwell keeps the clearance (`Controller::ticks_until_free`); corners are not blended into a move that has to wait. The controller knows the obstacle's motion ahead, as from a sensor on the belt.
- **Drive monitoring** (`effects.drive_monitoring`): each drive watches, every base step after its loops (`fault::Watch`), in this order: its following error against `drive.following_error_window_rad` (S120 p2546); once its setpoint has stood still for `standstill_time_s`, the following error against the tighter `standstill_window_rad` (p2542, p2543); whether its velocity loop has asked for more than the torque limit while the motor turned slower than `blocked_speed_rad_s` for `blocked_time_s` ("motor blocked", F07900 with p2175 and p2177); and, where `torque_band` is above 0, its torque against the torque the model expects (its torque feedforward, before its weight), out by more than that share of the peak torque, as a robot controller detects a collision (with `drive.torque_feedforward_model = "inertia"` that feedforward has no gravity, so the expected torque adds what the rigid model needs to hold the planned pose, its torque at that pose at rest, which the controller works out with the setpoints: a held load is expected, a lasting extra load is not; and the friction the machine's own model takes of the motor's torque at the machine's state, its signal `motor.<id>.torque_friction`, so the guides' bristles, the shaft's breakaway and the gearbox's mesh friction count as they act through a start or a reversal, where the steady friction at the planned speed, which the monitor took before 17 November 2026, was off by nine tenths of the friction as the axis broke away behind the plan (`the_torque_band_expects_the_model_s_friction_through_a_reversal`: within 0.038 N m against 0.089 of a 0.098 N m friction, the rest the axis catching up with the plan; a machine that does not report the signal still gets the friction at the planned speed, the drive's characteristic where it has one, else `steady_friction`), so a band of the friction's size trips nothing on the hanging single axis with its friction on, `the_torque_band_expects_the_friction_at_the_planned_speed`). The first monitor that trips stops every drive by its fault reaction and drops the move or cycle; `Controller::fault` records which monitor of which drive, when, the tool pose then, how far each tool axis has gone since (the stopping distance) and when the machine stood. A blocked axis trips on its following error when that crosses the window: the setpoint runs on at its speed ω while the motor stands, so some window / ω after the contact (the single axis at 1 m/s: 1 rad / 250 rad/s = 4 ms, seen at the position loop's next cycle). Enabling the drives acknowledges the trip. The windows are settings, not physical values: [estimate] 1 rad (5 mm on a linear motor), 0.1 rad after 1 s, 3 s below 12.57 rad/s (120 r/min, the S120 defaults), no torque band; no shipped cycle trips with them.
- **Fault reactions** (`drive.fault_reaction`, per motor as `[drive.<id>]`): `off1` ramps the speed setpoint down from the speed at the trip at the rated speed over `off1_ramp_s` (p1121), `off3` over `off3_ramp_s` (p1135; on the drive both ramp times count from its maximum speed p1082, not the motor's rated speed, which `sim-cli parameters` converts: p1121 = `off1_ramp_s` · p1082 / rated), with the velocity and current loops following it and the position loop open; `current_limit` drops the setpoint to zero at once, so the velocity loop brakes at the torque limit; `sto` takes the pulses off at once and the motor coasts. A ramping drive takes its pulses off once its ramp is down and its motor below `pulse_off_speed_rad_s` (p1226). A drive with its pulses off gives no torque and its winding is left out of the integration, while the others may still ramp. When the last is off the drives are disabled and holding brakes engage (`effects.holding_brake`; the brake is the machine's, for all axes at once). An axis not in contact, on OFF3 with ramp time t and rated speed n, stops within v² / (2a), a = n / t · r / i at the carriage, plus the speed loop's lag behind the ramp (about a millisecond): the xyz portal's X axis from 0.8 m/s in 26.3 mm against 25.5 mm by hand, on OFF1 in 254.9 mm against 254.8 mm, on STO without a brake coasting 148 mm on its friction. The holding brake is the machine's (`Controller::brake_engaged`, one for all axes), engaged once all drives are off, not per axis as each stops.

A box crossing the resting axis at 0.5 m/s meets it after 0.86 s and leaves it after 1.26 s; a cart pushing the carriage along loses nothing in the contact; a move waits 0.80 s for a gate that opens (`a_move_of_the_cycle_waits_until_the_obstacle_is_out_of_its_way`).

Hand calculations in [`sim-machines/tests/collision.rs`](../crates/sim-machines/tests/collision.rs), [`sim-core/src/scene.rs`](../crates/sim-core/src/scene.rs), [`fault.rs`](../crates/sim-components/src/fault.rs) and [`machine-delta-d3/src/tests.rs`](../crates/machine-delta-d3/src/tests.rs): a box beside a straight move of the single axis keeps 0.13 m, planned and run; a move into a box at 1 m/s is blocked at its face at x = 0.47 with an impact speed of 1 m/s and trips on the following error 4 to 6 ms after the contact; unmonitored, it pushes the box with 950 N at its current limit; the xyz portal's X axis stops on OFF3 and OFF1 within v² / (2a) while its Z axis is blocked on a slab; a capsule slanted at 45 degrees keeps (0.2 − 0.1) / √2 − 0.006 = 64.711 mm from a cube; a D3 rod is no wider than its 6 mm radius plus 0.1 mm; a point inside a cube is as deep as its way out; each monitor trips at the step counted by hand; a box under the T-gantry's traverse keeps 0.048 m, which fails at the default 0.3 m and passes at 0.04 m.

## Liquids

Source: [`liquid.rs`](../crates/sim-components/src/liquid.rs)

`[payload.liquid]`: the wave at the rim of an open vessel, and its push on the machine, from linear theory. The sideways modes in each direction are pendulums of the length lₙ with the share mₙ of the liquid's mass; a pendulum's angle is the slope of its part of the wave.

| | lₙ | mₙ/m | Part cₙ of a steady slope |
| --- | --- | --- | --- |
| Round, radius R, ξₙ the zeros of J₁': 1.8412, 5.3314, 8.5363, ... | R / (ξ tanh(ξh/R)) | 2 tanh(ξh/R) / ((ξh/R)(ξ² − 1)) | 2/(ξ² − 1) = 0.837, 0.073, 0.028, ... |
| Rectangular, side a, j = 2n − 1 | a / (jπ tanh(jπh/a)) | 8 tanh(jπh/a) / (j³π³h/a) | 8/(jπ)² = 0.811, 0.090, 0.032, ... |

The angular frequency is √(g/l), g with the vessel's acceleration along its own axis. The height at the wall is half the width × Σ cₙθₙ over the first 40 modes, all with the one damping ratio. What is left, 0.5 % of a steady slope, is added at twice the steepest slope so far, which it cannot pass: the wave is never told too low, and at most 1 % too high. The two directions add as a vector in a round vessel and in the corner of a rectangular one. The pendulum runs along the simulated motion, turned with the tool, every millisecond, exactly for the acceleration held over it; the pass is run through twice, so that a vessel carried on from pass to pass still swings.

**Limits.** Linear theory. Beyond a tenth of the width the liquid splashes and starts to turn round (F. T. Dodge, *The New "Dynamic Behavior of Liquids in Moving Containers"*, SwRI 2000, the revision of NASA SP-106, section 5.1), so no wave above that passes, whatever the freeboard; its number is then not a height to rely on. Near the first mode's own frequency a round vessel's wave turns round at less than that height too. No lid, foam or splashing.

**What the machine feels.** The payload's mass is that of the liquid at rest in it. Each of the first five modes adds mₙ g (θₙ − θ at rest), at the height of its pivot, h + (2 − cosh kh)/(k sinh kh) above the bottom with k = ξ/R or jπ/a: a force and a moment on the tool on a machine that takes a force there, else at the motors through the kinematics. A mode lags a sudden start, so that the axis first moves m − Σmₙ and half a swing later m + m₁. The modes above them have together under 0.2 % of the mass. The force is held over a step of the simulation; its work is in the budget's row of the payload. With `effects.payload` off nothing pushes and only the wave is worked out.

## Linear model

Source: [`linear.rs`](../crates/sim-components/src/linear.rs), `linearised` in [`shapes.rs`](../crates/sim-components/src/shapes.rs)

A, B and C are central differences of the simulation's own equations at rest (`Machine::equilibrium`) with the holding torques on; D = 0.
Without friction the switches ending in `friction` are off, and cogging, tooth meshing, stiction and the gearbox's load-dependent
efficiency with them. Play (`gearbox_backlash`, `gearbox_lost_motion`, `amplifier_backlash`) is off either way: at rest without load the
motor stands in the middle of it, joined to nothing. States joined to no other are left out. On the belt axis the model gives the
two-mass formula worked out by hand within 3 % from 5 to 500 Hz and the simulated sweep (`sweep`) within 2 %.

## All loops together

Source: [`mimo.rs`](../crates/sim-components/src/mimo.rs)

`margins` opens one loop and leaves the others closed. Changes that come to all loops at once can do more. With every loop closed a small
sine torque is added at one motor after the other and the torque after that point is measured at all of them: the columns of
S = (I + L)⁻¹ and with T = I − S everything else, over the same frequencies and in the same poses as `margins`; the velocity and position
loops are both in it, since both are closed. That needs one simulation a motor and pose and sees the drives as they are sampled and
delayed, which the linear state space model does not have.

- Sensitivity peaks: the largest singular value of S and of T.
- Stability of the nominal machine: the run settles, and each eigenvalue λ of L (from those of S, followed over the frequency) keeps clear of
  −1: the generalised Nyquist criterion on the loci. Their smallest margins hold where **all** gains or **all** phases change alike.
- Disk margin α: the least size of a complex change f = (1 + δ/2) / (1 − δ/2), |δ| ≤ α, in each loop on its own, that makes the machine
  unstable: 1 / max µ(S − I/2) over the frequency. Guaranteed in every loop at once and independently: gain up and down by
  (1 + α/2) / (1 − α/2), phase by 2 atan(α/2). µ is bounded from above by scaling (Osborne), so the margin is never shown too large by
  that step; for up to three loops the bound is exact.
- `ratings.min_disk_margin` is the limit; without it only stable or not is judged. α = 0.67 is 6 dB and 37°.
- Reference: Seiler, Packard, Gahinet, *An Introduction to Disk Margins*, IEEE Control Systems Magazine 40(5), 2020.

## Full physics

Source: [`full_physics.rs`](../crates/sim-components/src/full_physics.rs), the list of switches [`effects.toml`](../crates/sim-components/src/effects.toml)

Every switch of `[effects]` is in one of two lists: physics, which happens on the machine whether it is simulated or not, or a choice of
whoever builds and commissions it (input shaping, notch filters, a load encoder, regenerative supply, monitoring …). The study switches on
the physics that is off, one after the other in the list's order, and keeps each one that the machine still accepts. Of two that exclude
each other the first stays, and the other is named with the reason; so is one whose values the config lacks. Nothing is filled in for it.
An effect's own share is the change it makes alone to the nominal machine: that of the verdict whose utilisation moves most. The shares
need not add up to the whole change. What a result rests on is named: the new effects' values and their marks.

## Error budget

Source: [`error_budget.rs`](../crates/sim-components/src/error_budget.rs)

The error e = planned tool − tool of one repeated pass, at the stop with the largest mean over the second half of its dwell and at the largest
error of a move. It is a vector over the machine's axes in m; where axes turn too, the way of the tool's point; of a single turning axis
in rad. Each bar is taken along the error's own direction n, so bars add with their signs: |e| = following + Σ causes + rest.

- A cause with a switch: e·n less that of the pass without the effect. A stiffness has none: with k doubled a deflection F/k halves, so the bar
  is twice what doubling takes away.
- Following: what the motors lag in a pass with every switched cause off. Heat and pitch error move an axis against its encoder without
  touching the dynamics and are added exactly.
- Without a sign, over the pass: encoder steps, noise, and the swing about the mean at the stop; added in squares. The swing is taken from a pass with counts a thousand times as fine and without noise, or both would be in it once more.
- A screw is three springs in series, its shaft, nut and bearing; the bar and its lever change all three.
- With `[tolerances]` a bar of its own: one standard deviation of what [the tolerances](#manufacturing-and-assembly-tolerances) make along the error's direction there. It is in neither sum: the simulated machine is exactly its drawing.
- The second way: half the play times the tool's way per motor turn; a count's spread q/√12 the same way; for compliances the
  deflection under weight (`Machine::equilibrium`) and under inertia, from the linear model between 1 and 3 Hz per acceleration; for a screw the force on its nut, from the rigid model, over the stiffness of shaft, nut and bearing where the nut stands. It leaves out
  friction and process forces.

On the belt axis at 10 m/s²: belt a/ω², gearbox twist M r/K and play φ r/2 by hand within 6, 8 and 1 %
([`error_budget.rs`](../crates/sim-machines/tests/error_budget.rs)).

**Limits.** One cause at a time against the full machine: a strongly non-linear pair (friction and play at a stop) leaves a large rest.

## Learning control

Source: [`learn.rs`](../crates/sim-components/src/learn.rs), the correction played in `Sim::step`

u₊ = Q (u + g J⁻¹ e), over the pass as one period, bin by bin of its Fourier series. J(ω) is the closed loop from the setpoints to what the source
reads, a matrix over the axes since one axis's step moves the others, measured by a small step of every axis's setpoint at places of the
pass; J⁻¹ is that of their mean. Q is a low-pass without phase. At each frequency a pass leaves at most σ_max(Q (1 − g J' J⁻¹)) of the
error, J' the loop at the worst of the places; the corner is lowered until that is at most 0.9 everywhere, and a gain for which no
corner does it is refused. A rad of a turning axis counts as 0.1 m beside one in m, there and in the choice of the best pass.

What is measured is linear; the run is not. A pass that comes out worse than the best (a drive at its torque limit, knocking play)
lowers the corner to 0.6 of it and goes on from the best; the second in a row ends the learning. The floor is the RMS between two passes without
correction. By hand: the factor of a first-order loop per harmonic, and two axes that drag each other (0.5); in
[`sim-machines/tests/learn.rs`](../crates/sim-machines/tests/learn.rs) the belt axis (encoder error 15 → 1.1 µm, the tool unmoved at 38 →
43 µm; from the tool 38 → 0.3 µm) and an arm.

**Limits.** The correction holds for this cycle and this load. Disturbances that differ from pass to pass stay. Whether a real drive takes a
table of additive setpoints is up to its controller.

## Safety distance

T is the longest stop over the cycle plus the three response times, d the detection capability, H the field's height (mm and s). The longest
stop is the worst found within the bounds (`stop::worst_case`): payload from 0 to its highest, everything with `[bounds]`, a holding brake's torque from 80 %;
each alone at both ends, stopped where the config stops longest and farthest, then all that made it worse at once, stopped at every moment. A
search, no proof. An axis stands once it stays below 10 mm/s or 0.01 rad/s for 0.1 s, or swings within the standstill window.

ISO 13855:2010. Light curtain, d ≤ 40 mm: S = 2000 T + 8 (d - 14), at least 100; above 500 mm S = 1600 T + 8 (d - 14), at least 500. 40 < d ≤ 70 mm:
S = 1600 T + 850. Reaching over the upper edge: the same with C_RO of the standard's Table 1 as supplement, the next lower edge and the worse of the two
neighbouring hazard heights; the larger S counts. Scanner: S = 1600 T + max(1200 - 0.4 H, 850) with H ≥ 15 (d - 50). Two hands: S = 1600 T + 250. Guard: S = 1600 T + its reach. A
stop that does not end, or ends at an end stop, gives no distance.

ISO 13855:2024, after DGUV FBHM-072 and dswerk.de: curtain 12 (d - 40) + 208 for 40 < d ≤ 55 mm, 850 up to 120 mm; scanner 1200 at any height; two hands 550; plus the makers'
supplement. How that edition chooses between 1600 and 2000 mm/s was not found in a public source: it is taken as in 2010.

## Holding brake reserve

`brake-reserve`, per motor with a holding brake that gravity pulls: the torque at rest without friction, the highest over ends and middles of the
strokes and then along each axis from the worst place, at most M_low / 1.3. M_low is the low end of the brake torque's `[bounds]`, else 0.8 M. Both numbers are settings
(`[safety]`).

## Performance level

Per part MTTFd = 1 / (Σ 0.1 n / B10d + Σ 1 / MTTFd_i), n the operations a year; at most 100 years, in category 4 2500. Its dangerous failures per hour are the row at or below
in ISO 13849-1 Table K.1 (as Omron reprints it from the 2015 edition), for a diagnostic coverage of 60, 90 or 99 %; categories B and 1 are 1 / (MTTFd · 8760 h). A part whose category's demands on
MTTFd, coverage or common cause are not met has no level. In a row the failures add up; the level is that of the sum, at most the weakest part's. Wearing parts are
due after B10d / n, at most 20 years. In category 2 the failures stand only where the part is tested 100 times per demand, or on demand before the hazard, by a channel that lasts more
than half as long as the tested one; from 25 tests on they count 1.1 times, below that there is no level. A part whose dangerous faults are all excluded counts no failures, and the
function reaches PL d at most. Not looked at: software, systematic failures.

The edition is ISO 13849-1:2023. What it changed is taken from its authors at the IFA
([Fourth edition of EN ISO 13849-1](https://publikationen.dguv.de/widgets/pdf/download/article/4894)), not from the text of the standard: the simplified procedure and Annex K stayed as
they were but for the two conditions above (the tests of category 2 now hold everywhere, no PL e on fault exclusions alone), and PFHd is called PFH. Not made here: the risk graph's
step down for a hazard that is unlikely to occur, and the procedure without an MTTFd; leaving both out is on the safe side.

## Cables and cabinet

A cable's cross-section is the smallest whose current for the way it lies (IEC 60204-1), times the factors for the air's temperature and for bundling,
is at least the motor's rated current, or the cycle's RMS where that is higher. One conductor has 0.02063 Ω mm²/m (copper at 70 °C) times length over cross-section; three times that goes onto the
winding resistance of the model, whose loss is R i² with a phase's RMS current, and the cycle is run again. The line current is
P / (√phases · U · power factor) each millisecond, P the drives' power, their losses and the rest. The drives' power is what the simulated rectifiers draw less what a line module
feeds back (`effects.dc_link`); without the DC link it is Σ max(P_k, 0), as a rectifier gives nothing back. A drive without a printed loss is taken at 25 W + 10 W/A · I_RMS.

The breaker is the smallest of characteristic C whose rated current I_n is above the RMS current, whose instant trip 5 I_n is above the peak and the inrush, and whose bimetal
holds: one body with x' = (i² - x) / 4.574 s, repeated over the pass, below (1.13 I_n)². In a warm cabinet it carries less than I_n: I_n · (1 - 0.006/K · (ϑ_cabinet - 30 °C))
(`cabinet.breaker_derating_1_k`, ABB S 200 S), against the RMS current and the bimetal; what neighbours in a row take from each other is not counted. The time constant is the quickest IEC 60898-1 allows (2.55 I_n held for 1 s from cold). Inrush: √2 U / R
of the precharge resistor, one per rectifier. Short circuit: the supply as a reactance, the cable cold for the highest current; line to earth, warm, for the lowest, without the
standard's voltage factor c. From 10 I_n on the breaker switches off within 0.1 s; allowed are up to 32 A 0.4 s at 230 V to earth (0.8 s up to 120 V, 0.2 s up to 400 V, 0.1 s above) and 5 s beyond (IEC 60364-4-41, Table 41.1). The cable survives
with √(I²t) / 115 mm². The supply cable is the smallest that carries the breaker, keeps the voltage drop, is switched off in time and survives. Distortion: √((0.98 / λ)² - 1), λ the
power factor. A motor keeps k = 0.67 to 1 of its continuous torque by air and altitude (Siemens' table for 1FK7 and 1FT7, taken for every motor; what it gives above 1 is not used): its RMS torque is held against k times the S1 torque at its mean speed (as `motor-s1`; not judged without S1 data), and its winding's rise against k² of the rated one, the copper loss a torque of k gives. Its peak torque keeps all.

The cabinet settles at its air's temperature plus heat over k A, with A after IEC 60890:
free 1.8 h (w + d) + 1.4 w d, on a wall 1.4 w (h + d) + 1.8 d h. Where that is too warm: 3.1 P / ΔT m³/h of air, or a cooler for what the
walls do not carry.

## Supply networks

Source: [`networks.rs`](../crates/sim-components/src/networks.rs)

**Mains.** The DC links hang on one voltage U₀ behind R = 2 R_cable + (3/π) X (one phase: 2/π), X the reactance of the short-circuit current; 3/π X is what the current's change from one
diode to the next takes. Each step the links below the node charge from it: Σ (U₀ - U)/R = Σ C_k dU/dt, solved implicitly. Links above the node take nothing, a rectifier gives nothing back.
A steady power P leaves U = (U₀ + √(U₀² - 4 R P))/2. "All axes at once" is that with the sum of each drive's highest power (mean of a millisecond).

A dip leaves a share of U₀ for its length, an outage nothing. Each is run from the cycle's worst moments: every axis at its fastest, the largest energy, the highest power. Way: the farthest the tool
got from where it was when the mains failed; how far a dip throws it off: against the same moment without the dip. Guided stop: a category 1 stop after `mains.outage_detection_s`.
A drive whose link falls below `ratings.dc_link_undervoltage_v` takes its pulses off.

**24 V.** The supply holds up for t_N I_N / I (t_N at its rated current I_N), then, 3 ms on, the drives lose their electronics and the brakes fall in. Voltage at the end of a loop R:
a coil U / (1 + R I/24 V), electronics (constant power) (U + √(U² - 4 R · 24 V · I))/2. A brake's coil: its copper is worth 1 + 0.0039/K · (ϑ - 20 °C)
of its cold resistance, `supply_24v.brake_coil_c` the ϑ of its data, so at 120 °C it draws 1/1.39 of its cold current; the voltage drop counts with the cold coil, opening with the
warm one. (The torque a permanent magnet brake holds with does not depend on the coil, which has no current then.) i ~ 1 - e^(-t/τ), open once i is what `brake_pull_in_v` settles at, τ such that
`brake.release_delay_s` is met at `brake_least_v`:

```text
t_open = release_delay * ln(1 - U_in / U) / ln(1 - U_in / U_least)     never at U <= U_in
```

Late brakes: the machine is switched on and started with them, and the motors' highest torque before they open is given. Fuses: the smallest that holds the lasting current and, for less than a second,
the peak. An electronic module holds a short circuit to 1.5 times its set value and switches off after 0.1 s; a breaker trips at once from 1.5 × 5 (B) or 1.5 × 10 (C) times its rated current,
if the supply gives it for 15 ms, else by its bimetal after a minute or an hour. What the supply does not give takes its voltage down for all branches.

Means over milliseconds: no switching spikes, no EMC, no contactor's bounce. A supply's own regulation is taken as ideal up to its limits.

## Geometric calibration

Least squares over measured minus computed tool pose, by Gauss-Newton with difference quotients of the machine's own `forward`, over the dimensions in the config, a zero offset per motor and the measuring
device's frame (all six values, or two shifts and one turn for a machine in a plane). Angles count the short way round. Metres and radians are weighed by how far each kind misses after the fit, refitted until the ratio stands: a poor angle does not spoil a good place, and the standard errors are of each kind's own scatter. A motor's zero is what is added to the encoder's angle for the true one. On a machine whose motors each drive a leg of their own, each leg has its own dimensions and the pose is the one all legs agree on.
Every fifth pose is held out and only checked. Values the poses cannot separate are left at the config's and named.

## Manufacturing and assembly tolerances

Source: [`tolerances.rs`](../crates/sim-components/src/tolerances.rs)

The controller sends the motors to the angles that the drawing gives for a pose; the machine built is another, and its tool stands elsewhere. `[tolerances]` says how far each
cause may be off, one standard deviation being a third of the tolerance (an even spread: 1/√3 of it):

| Cause | Moves the tool by |
| --- | --- |
| Dimensions, those `calibrate` finds; on a machine whose motors each drive a leg of their own, one per leg | the machine's own `forward`, built again with them |
| Zero of each motor, at the slide or behind the gearbox | the same `forward` at the other angle |
| Pitch of screw, rack, belt or scale, per motor | the angle times the relative error. A dimension that only scales a motor's reading (pulley, lead) is not a length but this; one that only shifts it (a rail's stroke) is the zero. Below 0.5 mm (a foil) the classes have no value: left out and named |
| Two straight axes out of square | angle × travel of the axis that leans, from its zero |
| A straight axis not straight | (T/2)(A sin + B cos)(2πs) over the travel, T from peak to peak: the same spread everywhere |
| A robot's joint axis out of its direction | the turn about the joint's nearest point to the tool: angle × distance |
| A robot's joint off its place, where a URDF file has the lengths | the shift itself, in every pose |

- **Monte Carlo**: 2000 machines, each cause drawn anew; the figure is the length of the tool's error (and of its turn) at the cycle's start and at 20 poses over the workspace: the mean, and what 95 % and 99.7 % of the machines keep.
- **Linear sum**: σ² = Σ (∂x/∂pᵢ σᵢ)², from difference quotients one deviation wide. It gives each cause's share and checks the first way; above 5 % between the two (with few machines, above three standard errors of the first) the result says so.

The default tolerances are estimates: lengths of ISO 2768-1 class m, whose table ends at 4 m (beyond it 2 mm · length / 4 m, an estimate the result names; class f ends at 2 m, class v starts above 3 mm) ([amesweb.info](https://amesweb.info/fits-tolerances/iso-2768-linear-dimensions-tolerances.aspx) lists them), a rolled screw of class C7 ([THK](https://www.thk.com/eu/en/products/ball_screw/selection/0002/)) and a rail of class Normal ([THK](https://tech.thk.com/en/products/pdf/en_a01_076.pdf)); the
rest are our own. Every one that a config does not set is named in the result.

**Limits.** Against the machine's own frame, without load, heat, play and controller. What is the same in every pose is taught away in practice, so the figure is the absolute accuracy of a machine that was not measured. The lean of joints on the legs of a
parallel machine is not counted and named. Causes are independent of each other; parts sorted or adjusted at assembly get their own `[[tolerances.of]]`.

## Measuring runs and match

The recording's position setpoints are replayed (`trace::replay`), and the torque difference is brought down by changing Coulomb and viscous friction, the masses the motors feel, and the rotors'
inertia, in at most six rounds. The slopes come from the rigid model at the recorded setpoints; a value that follows from the others is left
out. The payload is off for all of it. The error is the RMS of the torque difference over the recording's peak torque. A constant pull that none of these explains (a cable, a spring, a sensor's offset) is a value of its own per motor: it is added to the replayed torque, or it would hide smaller errors, and reported with its standard error. A recording finer than the setpoints' own cycle is first
thinned to one row per setpoint: its staircase would otherwise be read as acceleration.

## Pressing and fixed stops

Source: [`press.rs`](../crates/sim-components/src/press.rs), `Controller::press_on`, `at_stop` and `press_margin` in [`control.rs`](../crates/sim-components/src/control.rs), `Sim::pushes` in [`sim.rs`](../crates/sim-components/src/sim.rs)

- **The workpiece** (`[contact]`) is a face on one axis in m. Once the tool is δ into it, it pushes back with F = k δ + c δ̇ (or its force-travel curve in place of k δ), never pulling. The push acts where an obstacle's does: at the tool on a machine that takes a force there, else at the motors through the kinematics. Its work is the budget's row "contact". The signal `contact.force` is the obstacles' force and the workpiece's, always there, 0 without.
- **Fixed stop**: the drives run to the target with their torque held to hold ± `torque_limit` · peak torque. The stop is where an axis lags its setpoint by more than `contact_error_m` and the tool has moved less than a tenth of that for 10 ms. At the stop the axis pushes with F = `torque_limit` · M_peak · i / r less its friction.
- **Force control**: v = K_f (F_set − F), at most `approach_m_s` and changed by at most the axis's acceleration, integrated to the position setpoint. The drives' loops stay as they are, so the change from position to force has no step: the pressing starts at the speed 0 of the arrival. On a workpiece far softer than the servo the force is a first-order lag, T = 1/(K_f k).
- **Phase margin**: L(jω) = K_f e^(−jωT_d) / (jω C(jω)), with C all that gives one after the other: 1/k at the stiffest value in `[bounds]`, the drive trains, and per motor (∂x/∂θ)² / ((K_p + K_i/jω)(K_v + jω) − J ω²), the servo itself. T_d is the sensor's delay, one and a half profile cycles, the fieldbus's cycles, (1 − speed feedforward)/K_v and the input shaper's mean delay. On the belt axis at 1e6 N/m the servo is no stiffer than the workpiece: 90° − ω T_d alone would promise 85° where the force already swings.
- **Limits**: one axis in m, one force at a time; the workpiece is elastic; the dead times inside the velocity loop are not in the margin; the first touch is an impact on k and c like any other, so an approach with a stiff workpiece and no damping bounces. The time-optimal timing judges the moves of the cycle without the pressing.

Hand calculations in [`sim-machines/tests/press.rs`](../crates/sim-machines/tests/press.rs): the time constant, the force at a stop, the gain at which the swing starts to grow against the one the margin names.

## Fault injection

Source: [`inject.rs`](../crates/sim-components/src/inject.rs) (the schedule), `Sim::apply_faults` and `Sim::mirror_model` in
[`sim.rs`](../crates/sim-components/src/sim.rs), `Machine::fault_parts` and `Machine::set_fault` in
[`machine.rs`](../crates/sim-core/src/machine.rs); plan and list of faults in
[development/fault-implementation-plan.md](https://github.com/Sparkz400/KinematicsSimulation/blob/main/docs/development/fault-implementation-plan.md) and
[fault-catalogue.md](https://github.com/Sparkz400/KinematicsSimulation/blob/main/docs/development/fault-catalogue.md). Config keys: [`[[fault]]`](config-reference.md#fault-fault_options-and-fault_law).

- **Severity over time.** A fault's severity at time t is 0 before `start_s`, then `severity * min((t - start_s) / ramp_s, 1)`
  (a step where `ramp_s` is 0), and with `pattern = "intermittent"` that value for `duty` of each `period_s` from the start,
  0 for the rest. `Sim::step` works it out for every fault at the start of the step and hands the machine the severity only
  where it changed (`Machine::set_fault`; exact comparison, the schedule is a pure function of time).
- **The machine works from what it was built with.** `set_fault(part, kind, severity)` is a setting, not an increment: a
  machine keeps its built values and gives the faulted ones as a function of the severity, so the same severity is the same
  machine whatever came before. After `Sim::restore` and `Sim::reconfigure` the simulation sets every fault again (a rebuilt
  machine is healthy); the snapshot carries the severities, and the FMU's serialized state is format 12 (it carries the faults themselves, so a state set on another instance has the injected ones).
- **The controller does not know.** With faults in the config and `fault_options.controller_knows` off, the simulation keeps
  a second machine built without them (`model`) and the controller reads that one (`Controller::update`: feedforward, the
  friction it expects, the torque the monitor compares). It is never stepped; before each step it is given what the machine
  keeps outside its state (`Machine::memory`, payload, dwelling, brake, valves, part temperatures), so that with no fault in
  force it is the machine bit for bit (test `a_fault_at_severity_zero_leaves_the_run_bit_for_bit_as_it_was`). The controller's
  plans read it too (`Sim::planner`: `command`, `set_drive_mode`, `plan_path`, `plan_program`, `path_deviation`,
  `program_deviations`); the obstacle and own-parts checks, the energy budget, the signals and the scene read the faulted
  machine, which is the one that moves.
- **Energy.** What `set_fault` changes in the machine's energy at the state (a stored belt energy that goes with the belt, a
  softer part) is booked in `Sim::fault_energy` at every change, like the payload's, and is the budget's row `fault`
  (`budget-fault`) where the config has faults: lost energy positive, as in the crash row.
- **Refusals.** A part or kind the machine does not list, a severity outside 0 to 1, a negative start or ramp, an
  intermittent fault without a positive period, and a kind whose model needs an effect that is off are refused when the
  simulation is built or reconfigured, before anything changes.
- **The fault report.** `Sim::fault_report` gives one `FaultLine` per fault: part, kind, the severity the machine has now, the
  start, whether the run got to it (`begun`), and the drives' first trip if it came at or after the start, with the time from
  the start to it (the time to detection) and the trip's own record (monitor, drive, stopping distance, when it stood,
  `fault::Fault`). The cycle analyses carry it as `CycleLoad::faults`; the CLI prints it (`run`, `analyze`, `verdicts`). A
  trip is attributed to every fault begun before it. A worn guide on the single axis trips the torque band 62.5 us (one base
  step) after it begins, where the controller expects the healthy friction; a sheared D3 drive train trips nothing, since the
  drives track their motors. Test `the_fault_report_says_what_the_monitoring_made_of_each_fault`. Not in the Python and MCP
  results yet.
- **Signals.** `fault.active_count`, `fault.severity_max`, `fault.tripped` (a drive has tripped), `fault.energy` (J), `fault.part_slid` (m, how far the part has slid on its tool), at the
  end of the signal list, 0 without faults: a signal list that depends on the config would not do for an FMU.
- **What comes loose: slip** (`sim_core::Loose`, `Machine::loose`; `mech::Gearbox::slide`, `Belt::pay_out`, the winder's `slide_web`). A
  connection of a drive train holds a limit M_max: full × the motor's peak torque / severity, times the ratio at the
  output. What its springs, hysteresis and Maxwell arm carry together is capped there within the step, and at the step's end the twist x beyond the x_h that
  holds M_max has slid (elastic-plastic return): the slip grows by x - x_h, its friction has taken M_max |x - x_h|, booked in
  the budget's row `fault`. So the motor turns on, the load gets M_max and no more, and the springs unwind first at a
  reversal. Where M_max falls during a severity ramp, what stood beyond the old limit has slid at the new one and only the
  rest goes with the springs' store (`Loose::fell_from`). Hysteresis that alone would hold more than M_max holds M_max. The drive's backlash, stiffness curve, hysteresis and Maxwell arm stay as they are on the spring's side. By hand
  (`faults_loose.rs`): on the bare single axis 0.05 × 3.8 N m × 5 / 0.02 m = 47.5 N moves 6.25 kg at 7.60 m/s² where the move
  asks for 10. A belt's clamp lets belt out of its section above F_max = full × pretension / severity, one way only (a belt
  cannot push itself back): at a tenth of 300 N the carriage of 6 kg gets 30 N, 5 m/s². The web on the winder's roller
  slides where its two spans' tensions differ by more than the capstan ratio exp(π μ / s); with 100 N and μ / s 0.01 the roller
  gets 3.1 N of the 5.5 N it needs. The web's damper then takes the strain rate of a web that slides. The slip is not in the machine's state or `memory`, so the controller's pristine model
  knows nothing of it; a snapshot and a rebuild (`reconfigure`, `sync_plant`) carry it.
- **What comes loose: play.** Adds severity × full of lost motion to the drive's own backlash, in the same dead zone with
  the same contact (the flanks push, never pull; `Gearbox::beyond`): a worn pulley bore in rad at the pulley, a loose nut and an
  axially loose fixed bearing in m at the screw's carriage, a clearance c in the pins of a parallel machine as c / l at a
  drive with the arm length l (the arm's whole inertia then stands on the platform's side of the play). By hand: the lost
  motion of a slow move there and back is the play, 0.2 mm of a bore of 0.01 rad at 20 mm. At severity 0 the limit is
  infinite and the play 0, and the arithmetic is the healthy one to the bit. A delta's telescopic shaft and its cardan joints have
  their play in rad about the shaft; the T-gantry's tool on its flange a dead zone in the lean of the Z axis (`tool`/`loose_on_flange`).
- **The guide's friction fault** (single axis `guide`, T-gantry `guide.x` and `guide.z`, `friction`): Coulomb, stiction and viscous friction of the guide times
  1 + severity (A - 1), A the law `guide_friction_at_full` (`faults.toml`, [estimate] 5, a guide that has lost its
  lubrication or runs in dirt carries three to ten times its friction). By hand: severity 0.5 and A = 5 give 3; a ramp of
  0.1 s from 0.01 s reaches 0.25 of the severity 0.5 at 0.06 s, so 1 + 0.25 * 4 = 2 times the friction (test
  `the_severity_follows_the_start_and_the_ramp`).
- **The payload's, the process's and the air's faults** (every machine): the values of the config that the plant, and only
  the plant, has differently (`Sim::plant_edits`: `mass.payload_kg` or its table's, `process.force*`, `thermal_feedback.ambient_c`)
  are worked out from the faults' severities, in steps of 0.05 so that a ramp rebuilds the machine at most 20 times; when they
  change, `Sim::sync_plant` builds the plant again from the config with them, carries the state over (`adopt_state`), tells the
  machine again what it was told (payload, dwelling, brake, memory, temperatures, its own faults) and books the change of its
  energy in the row `fault`. The pristine model keeps the configured values, so the controller's feedforward and friction
  expectation are the old ones. A `drop` needs no rebuild: the plant's payload flag is the controller's and not dropped
  (`Sim::step`, `apply_faults`). By hand, tests in `faults_payload.rs`: 7 / 6 of the hold torque for a payload 0.5 heavier on a
  6 kg load, 2 / 3 after a drop of 2 of 6 kg with 1.962 J in the fault row, 0.08 against 0.24 N m of dwell torque at 20 against
  60 N, and the guide oil's viscosity at 45 degC (0.3422 of the reference) in the drive's torque at speed. The centre of
  gravity (`cog_shift`) scales `mass.payload_offset_m`, a list; the tripod's hold torques change in proportion to the shift
  (twice as much at severity 1 as at 0.5). A restore applies the snapshot's faults to the plant at once (`restore` calls
  `sync_plant`). Measured on every machine with a payload, `quick` profile: a rebuild costs 0.1 to 9 ms (the machine's build
  and `adopt_state`; 23 ms on the delta-h4), a 0.2 s ramp of 20 of them 0.05 s on most machines and 0.46 s on the delta-h4.
- **A stepper's phase** (`motor.<id>`, `phase_open`): in `Stepper::control` the A part of the current setpoint is 0, the chopper
  takes the winding's current to it as it takes any setpoint (so the energy stays booked), and `current_limit` scales the
  amplitude. By hand (unit tests in `stepper.rs`): at command 0 the drive's vector is along A and an open A gives no torque at
  all (a 0.2 N m load runs the rotor away), at 90 degrees electrical all the current is in B and the holding torque is the whole
  1 N m (0.6 N m deflects it by asin 0.6 / 50 either way); at half the current 0.4 N m is held at asin 0.8 / 50 and 0.6 N m is
  not.
- **Disturbances that come back** (`crates/sim-components/src/disturb.rs`, `disturb.toml`; every machine): two elements. A `Turn` is a
  torque at a motor's shaft over its own angle θ, n times per revolution: A sin nθ, a drag A (1 + cos nθ) / 2 against the motion (its
  sign over 1 rad/s), or a bump, one sine swing over a tenth of each period. n follows from the geometry: ball pass n_b/2 (1 ∓ d/D),
  ball spin D/d - d/D, cage 1/2 (1 - d/D), tooth mesh z_s (1 - 1/i) of a planetary stage with its ring held. A `Spot` acts along an
  axis x: a friction F sin²(πu) or a jolt F sin(2πu) as a force on the carriage, or an error e(x) of the transmission as the force
  pair +K e on the carriage and -Jᵀ K e on the motors, K the drive trains' stiffness there (`Machine::trains`, or the machine's own
  matrix where a belt runs round two motors, `Machine::axis_drive`), from the spring's
  energy K (x - Jθ - e)² / 2: at rest the carriage is off by e whatever K is, less what dry friction holds back and give or take the gearbox's play. The force acts on the axis's
  own coordinate (`Machine::set_axis_force`), so neither on a frame that gives nor on what leans on the carriage. An order
  that comes back faster than twice a base step at the motor's top speed is refused (`error-fault-too-fast`): it would alias. Left out: the pull F e′ of the
  transmitted force on the error's slope, the pulley's and roll's changing radius (only its torque), and the resonance of a cracked race
  (its ripple is a sine at the pass frequency, not an impact). The elements are evaluated in every stage of the integration, their work
  is integrated with the state and booked in the budget's row `fault`; at severity 0 there is none and the step is the healthy one.
- **Belts that run off, slip at one place or hang on a loose plate** (`disturb.toml`, `inject::LOOSE_KINDS`). The flange's friction is
  0.03 P r / i at the motor (P the pretension, r the pulley's radius, i the ratio). A belt that steers aside by its travel s from where it runs true drags with
  2 P clamp(severity × s / 0.2 m − 1, 0, 1). An idler thrown by e lengthens the belt by 2 e sin(s / r_idler); the two springs EA / L give the carriage the share
  L_side / L of it, L the loop and L_side the part between carriage and motor pulley without the idler. A bald stretch is the slip above, its limit in
  force only while the motor's angle has the stretch on the pulley (`disturb::Element::Gate`, looked at every step). A loose clamping plate is a play of the belt's
  way on the carriage, over r an angle at the pulley. A side load F_a on a pulley's bearing counts by ISO 281 for a deep groove ball bearing: P = 0.56 F_r + 1.99 F_a where
  F_a / F_r is above 0.22, F_r below (the row of light axial loads, as in New Hampshire Ball Bearings' engineering reference).
- **A strain wave gear that ratchets** (`gearbox`/`ratcheting`, `mech::Gearbox::slide`): the flexspline has two teeth less than the circular spline, 2 i of them, so one
  tooth is π / i of the output. Over the limit M the teeth part, pass 0.2 M while they ride and catch at the next multiple of π / i; the energy that takes,
  (M² − (0.2 M)²) / (2 K₁) of the spring and 0.2 M over the rest of the way, is the row `fault`. The motor's encoder does not see it. A joint that comes to
  rest while the teeth ride stays between two meshes until it is moved on.
- **A bent screw** (`screw`/`bent`): m y'' + c y' + k (y − e exp(iωt)) = 0 of the shaft's first bending mode, its mass half the shaft's and its critical speed the
  one its rating check has, (λ / l)² √(E / ρ) d / 4: y = e / √((1 − ρ²)² + (2 ζ ρ)²). The damper takes c ω² y² of the drive, a torque c ω y² at the shaft. The drag is the steady one of the
  speed of the moment (the time to swing up, 1 / (ζ ω_c), is left out); the shaft's side force on nut and bearings is not modelled.
- **Guides** (`guide`/`play`, `rail_bowed`, `rail_sag`): what a guide does across its travel shows on the machine's other linear axes, as an error of their
  transmission: e = 0.2 mm sin(π u) over the rail's length, or for a play e = the drive train's own deflection within ± 50 µm, so that nothing holds the
  carriage there. A rail that spans twice the length has an eighth of its bending stiffness (F L³ / 48 E I). The rocking about the guide's own axes is not in it: the
  only turn on guides a machine has is a bridge's yaw on its two rails (`effects.gantry_yaw`, machine files).
- **The linear motor's air gap**: the attraction goes with B², the force constant with B, so a gap that changes the attraction by a changes the force constant and the back-EMF
  by √a (`DriveFaults::gap`).
- **A roll off its axis and a wrinkled web** (winder): web speed and lever are both r + e cos φ, so the power is the same on both sides; in wrinkles half the width
  carries, E at half.
- **Diagnosis** (`diagnose.rs`, `pattern.rs`): the cycle with and without the faults, from the start over two passes, in means over 0.25 ms.
  Signals are ranked by RMS(faulty - healthy) / (max - min of healthy). The place is looked for in what loads each motor and not in the
  signal, which rings: Δload = Δtorque - J Δω̇, J the rigid inertia, for as long as the two machines' axes stay within 2 % of their
  travel. What a linear fit on all motors' speed, its sign and its acceleration explains is taken out (a friction, a mass: "no
  pattern and no place" where that leaves nothing). What is left is folded over the motor's angle at every order up to 40 that comes back at least
  4 times, the pattern fitted on the even periods and judged on the odd ones, so that a chance shape scores nothing; or over each axis's travel, where 80 % of
  it has to lie in at most 16 % of the way, alike at every pass, not at an end of the motion and over less than 0.4 of a motor's turn. A
  pattern the healthy load has too is no finding. Under those limits it is "not clear", under a 4096th of the peak torque "too small".
  Each fault kind at severity 1 on twelve machines, one motor each (`docs/development/PROGRESS.md`): of the faults with an order or a place
  (226) 178 are named, 2 by a multiple, 45 not clear and 1 wrongly (a tooth of the crane's trolley gearbox that knocks once in the travel looks
  like a place); of the 426 others 1 was given an order (a limit cycle of the SCARA's screw at a slow fieldbus, a fixed frequency).
  Before, 110 of 219 were named and 38 wrongly, and 120 of the 419 others were given an order or a place.
- **Wear and the maintenance slider** (`crates/sim-components/src/wear.rs`, `wear.toml`; every machine): a kind of wear is a
  rule, the config values it scales by key and the law that gives their factor at severity 1; the plant is rebuilt from the
  scaled config (`Sim::sync_plant`, as for the payload's mass), so every field a machine derives from a value follows it (the
  gearbox's stiffness curve, a belt's section stiffness), where scaling one field would leave the others stale. By hand: the
  friction curve of the single axis at severity 0.5 is 1 + 0.5 (3 - 1) = 2 times the healthy one, and a belt that lost pretension
  is tense by 0.7 of its 300 N at rest. For every machine of the crates and of `machines/`, and every rule it applies to, the
  plant the fault makes has the derivatives and the energy of the plant built from the config with the values scaled by hand, to
  1e-9, and every rule changes some machine's (a rack's backlash is a dead band the test's state sits inside, so only its
  equality is checked). At severity 1 on every machine a neglected plant builds and runs a quarter second with a finite state.
  The edits are looked for only when a severity moves by a step of 0.05 (looked for at every step, the neglected-everywhere test
  took 61 s instead of 7.6 s).
- **Rule modes, failures with no half, and selectors** (`wear.toml`): a rule's law is a factor (`scale`, the default) or an amount
  added (`mode = "add"`: a backlash that starts from 0 cannot be scaled); `also` groups give a fault more than one law (a belt that
  hardens gets stiffer and less damped); `discrete` gives the whole change from severity 0.5 up (a thousand times the friction stops a part within microseconds: while such a fault lasts, the step is cut finer for it, up to 256 times, and the run takes that much longer); `slider = false` keeps a rule out of
  the maintenance slider where it would count a value twice or contradict another. A fault part `guide.x` names the rule `guide` and
  the selector `x`, which picks the values whose first dotted segment ends in `_x` or that have a segment `x`; a part the machine lists
  itself (a belt section `belt.1`) is taken first. A fault whose rule has no value the scale could change (all zero) is refused as one
  with no value. The equivalence test now also compares the machine's signals and a shake wide enough to leave a dead band.
- **Fouled cooling and wear over hours** (`cooling`/`fouling`, `maintenance.hours`): the thermal resistances belong to the
  simulation's heated parts (`Sim::heated`), not to the plant, so the fault multiplies each part's `resistance` and
  `time_constant` by the change of `1 + severity × (law - 1)` when a severity moves (the heat capacity R tau stays, so tau
  follows R); a snapshot carries them. By hand: on the single axis's gearbox 1.5 K/W and 1200 s at severity 0.5 and law 1.5 become
  1.875 K/W and 1500 s, and the first step's rise is (1 - exp(-dt / 1500 s)) × 1.875 K/W × the step's loss. Wear over hours is
  the slider's level `(hours / life)^shape` and nothing more: the life and the shape are assumptions (see the config reference),
  which is why the level is the only thing a measured curve would have to replace.
- **An induction motor's phase** (`motor.<id>`, `phase_open`, phase a of the star winding, no neutral): i_a = 0 and so
  i_b = -i_c, which in the stator's frame (alpha on phase a, beta across b and c) is i_s,alpha = 0. No new state is needed: while
  the phase is open the fluxes are kept in the stator's frame (`Induction::reframe`; w_k = 0 in `rates`) with
  psi_s,alpha = (L_m / L_r) psi_r,alpha, and the model's torque, power and energy stand. The converter goes on in its own frame
  (`Phases::frame_angle`): the voltage it sets is turned out of it, only its beta part reaching the winding (at the step's middle
  angle, within U_dc / sqrt 3, u_alpha floats and does no work), and the currents it sees are the stator's turned into it. Opening
  takes the energy of the interrupted current out of the winding (the fluxes' alpha stator part falls to the minimum; booked in
  the budget's row `fault`; closing it again only turns the fluxes back); an enable with the fault active puts it on the new
  drive. By hand (unit tests in `induction.rs`, V/f, rotor held): at rest the torque is 0 at every instant and the current the
  locked rotor's 22.385 A pulsating; running, the mean torque is the double revolving field's, 3/2 p R_r L_m^2 (I / 2)^2
  (s'_f / (R_r^2 + s'_f^2 L_r^2) - s'_b / (R_r^2 + s'_b^2 L_r^2)) at I = 2 U / |Z(s'_f) + Z(s'_b)|, s'_f = w - w_r and
  s'_b = w + w_r, to 0.5 % at slips of 4, 20 and 60 %. The field-oriented drive is not hand-checkable beyond its frames (voltage
  and current turned by the angle, by hand; the opening energy, 1.0494 J for a given state): it has no phase-loss monitoring,
  its loops regulate currents they cannot make and the torque swings (observed at 100 rad/s, 5 N m demanded: -8.8 to +5.3 N m
  around a mean of -1.9 N m, the flux 0.63 against 0.995 Wb). On the induction lift, with the phase opened at 0.4 s into a 0.3 m
  move, the carriage stops 0.13 m short (healthy: within 1 mm) and the budget closes to 2e-5 J of 186 J with 0.144 J in the row
  `fault`. Not modelled: the drive's own phase-loss trip, the motor's heating by the unbalance beyond its copper loss, the
  zero-sequence (a star winding without a neutral has none).
- **The sensors' and the fieldbus's faults** (every machine): the encoder's three kinds are in `DriveFaults` and act in
  `Drive::read_encoder` (freeze: the sample is not taken; noise: severity × law × the drive's own Gaussian stream; eccentricity:
  amplitude × sin of the motor angle, added to the reading before quantisation), so they reach the position loop, and the
  velocity loop where it takes its speed from the positions (`speed_from_positions`). The load scale's offset is added to the
  tool axes before the scale's quantisation (`Controller::bus_faults`). A lost frame (`frame_loss`, drawn from the fieldbus
  jitter's stream) is pushed as a copy of the frame before and marked in `fieldbus_lost`, so that when it arrives it changes
  nothing and does not restart the drive's clock since the last setpoint; `latency` adds cycles to each frame's stamp. By
  hand, tests in `faults_sensor.rs`: a frozen reading does not move while the motor does, 1 mrad of noise gives a standard
  deviation of 1 mrad within 6 %, the eccentric reading is off by the amplitude, a slipped scale of 0.5 mm leaves the carriage
  0.5 mm short, half the frames lost halve the setpoint's changes (within 25 of 300), 4 cycles of latency put the setpoint
  4 ms behind, 1 rad at 250 rad/s.
- **The supply's faults** (every machine; parts `supply`, `dc_link`, `brake`): `mains_sag` and `capacitor_ageing` and
  `resistor_open` change the values the controller's `DriveParams` were built with (bus voltage, winding voltage limit,
  braking resistor's peak power, DC-link capacitance; `Controller::set_supply_fault`, kept as `SupplyFaults` and put on the
  values as built again after every `apply_config`), for the plant's drives and the controller's own. `outage` disables
  the drives in `Sim::apply_faults`, and again whenever an enable lands while it lasts. The brake faults override the
  engagement the machine is given (`Sim::plant_brake`); the pristine model gets the command. By hand, tests in
  `faults_supply.rs`, with the hand calculations' values: aged capacitors (0.6 of 470 uF) lift the link by the same braking energy to 229.7 V, the chopper
  holds 224.65 V and burns the rest; with the resistor open the peak is the 229.7 V; a sag to 0.7 lowers the speed the
  voltage reaches by 0.7 (the iron loss and saturation bring it to 0.685, within 2 %); a stuck-closed brake needs the
  brake torque of 1 N m at constant speed, a stuck-open one lets a disabled vertical axis fall 3 to 5 cm in 0.1 s.
- **The drives' faults** (every machine, part `motor.<id>`, kinds `magnet_loss`, `current_limit`, `encoder_offset`,
  `amplifier_dead_band`, the last in the velocity loop's output after the limits): the
  controller's, set by `Controller::set_drive_fault` into `Drive::faults` (which a snapshot carries with the controller),
  not by the machine. The drive's parameters are as built, so the controller plans, converts torque to current and watches
  the band with the healthy motor. `magnet_loss` multiplies the flux the plant has (`Drive::flux`, in the torque and in the
  back-EMF) by `1 - share`; by hand a vertical axis holds the same torque at 1 / 0.8 = 1.25 times the current with a share of
  0.2 (test `a_motor_that_lost_flux_holds_the_same_torque_at_more_current`, 1.2504). `current_limit` scales the torque limits
  of the velocity loop (`a_drive_that_derates_never_commands_more_than_what_is_left_of_its_limit`). `encoder_offset` is
  added to the position the encoder reads: the axis rests 0.2 rad / 5 x 0.02 m = 0.8 mm short (to 2 %, test
  `an_encoder_with_an_offset_leaves_the_carriage_short_by_the_offset_over_the_ratio`). The energy budget closes with a
  motor that lost flux.
- **Inside the motor and its inverter** (`motor_faults.rs`; e the electrical angle p θ, zero where phase a's EMF is). A share m of a phase's turns shorted is a winding of its
  own: EMF m E, resistance m R, inductance m² L. It takes m E² / (R (1 + (ω m L / R)²)) of the rotor and burns it in the winding; the phase makes 1 − 2/3 m sin² e
  of the torque. A transistor that does not switch on takes 1 − sin² e of the torque's half waves of one sign. Two phases crossed turn the current vector the other way
  round: a servo or a closed-loop stepper keeps −cos 2 e, an open-loop motor is itself in a mirror. Three Hall sensors give the middle of each sixth of a turn, 3 / π = 0.955 of the torque on average; with one
  stuck, 2 / π = 0.637. An error of phase a's current sensor is 2/3 of it along phase a, on the q axis −sin e times that. A rotor with a broken bar has a higher
  resistance along one axis that turns with it: at small slip the torque is 1 − x / (1 + x) sin² of the slip's angle, x the resistance added. Not modelled: the heat's own spot
  in the shorted turns, the bar's third-harmonic field, the magnetic pull of an unbalanced rotor.
- **A heat sink without its fan**: x' = (s (1 + a) (i / i_rated)² − x) / (τ (1 + a)), x its rise over the one the drive derates from, a the resistance added; the current
  limit is 1 − (x − 1) / band. It is calculated only with the fault, from a cold sink at its start.
- **The mains with one phase lost** (`SupplyFaults::phase_lost`): the rectifier holds the link up to abs(sin 2π f t) of its peak, so between the half waves the capacitors alone feed
  the drives and the voltage falls as C U dU = −P dt. The mains' own impedance is not modelled, as in the sound rectifier.
- **Homing and switches** (`switches.rs`): the machine homes at the start and at every enable. A switch out of place shifts what the encoder reads, for as long as the drives are on;
  a fault that comes later shows at the next homing, as it does on a machine. A limit switch is looked at in every step, at the axis itself and not at its reading, and only while the axis
  moves outwards.
- **Clocks that run apart** (`sync_lost`, `clock_drift`): the drive's setpoint is x v T old, x the share of a cycle T the clocks have run apart, from 0 to 1 and round again.
- **A torn belt** (T-gantry `belt.1` to `belt.3`, `cut`): from severity 0.5 the section's tension and the force on its
  material are 0 and its strain energy and damping loss are left out (never `ea = 0`, which divides by it); the belt's mass
  still moves as before. With a stretch of T^2 L / (2 EA) the energy it held is the row `fault` (a section at 300 N, 1.9 m,
  EA 5e5 N: 0.171 J). Section 2 carries the Z axis, which falls to its stop when it tears. With the slack law off the other
  two sections would hold it up by compression, so a tear needs the slack law, as shipped. Tests
  `a_carriage_whose_belt_is_torn_coasts_at_the_speed_it_had`, `tearing_the_belt_takes_its_strain_energy_out_of_the_machine`.
- **A sheared drive train** (spatial delta `drive.<motor id>`, `shear`; elastic model): from severity 0.5 the gearbox passes
  no torque, neither to the arm nor back to the rotor: the arm is free under gravity, its joint's friction and its stops, and
  the rotor accelerates at T / J under the motor's torque (J its own inertia plus the gearbox's at the input; 2.6e-4 with its brake + 7e-5
  kg m2 on the D3). The gearbox spring's stored energy leaves the machine at the break. The motor's brake still holds the rotor.
  Test `a_sheared_drive_train_lets_the_rotor_run_free_and_the_arm_fall`. The modal analysis (`arm_modes`) of a faulted machine
  still counts the sheared gearbox's spring.
- **An arm's link, bent, cracked or broken** (joint kit, `link.<n>`; [`failures.rs`](../crates/machine-joint-kit/src/arm/failures.rs)).
  *Bent*: a kink in the link's middle turns and shifts all beyond it, in the plant alone; the flange misses by the kink times the
  lever beyond (SCARA, 0.02 rad: 0.02 (0.1625 + 0.275) = 8.75 mm on the stretched arm). *Cracked*: the link's bending stiffness is
  scaled down, and the nominal stress at its root, M D / (2 I) from the bending that is simulated, is watched once a step; above
  the strength over √severity (a crack's stress intensity grows with √ of its depth) the link breaks. At the shipped 80 MPa no
  shipped arm's normal motion does that (its links carry some 1 MPa): set the law lower to see it. *Broken*: the outer part of the link
  and every body beyond weigh nothing from then on, the joints beyond turn empty, and their energy goes to the row `fault`.
- **A delta that lost a rod or an arm** (D3, D4, linear delta; [`loose.rs`](../crates/sim-components/src/loose.rs)): whole, three
  drives and three parallelograms place the platform, level. From the break on it is a rigid body with 13 states (place, velocity,
  quaternion q, spin ω), a disc with the payload a point at its centre, hung on the rods left. A rod is slender and uniform (a sixth of its mass
  at each end, two thirds at its middle) and pulls along its line with N = k (L − L₀) + c L'. Drives and platform make one system

  ```text
  M(s) (θ'', v', ω') = f,    M = Σ m Pᵀ P + diag(0, 0, R I Rᵀ),   f = Σ m Pᵀ (g − a₀) + Σ (P_top − P_platform)ᵀ N u − (0, 0, ω × R I Rᵀ ω)
  q' = (0, ω) q / 2
  ```

  with P a point's Jacobian and a₀ its acceleration at none of the coordinates'. The joints see the rest solved for: the mass matrix
  ((M⁻¹)_θθ)⁻¹ and the load that times (M⁻¹ f)_θ. The rods' dampers are in the loss row `other`. A platform with
  five rods has one motion left, with four two, and swings; nothing but the rods' dampers and the drives slows it. Not modelled: the ball joints' friction and the
  angle they come off at, and rods and platform meeting each other, the arms or the floor.
- **The four-arm delta with a rod less** (H4): its plate can move in seven ways (place, slide, three
  turns) and has seven rods left. A whole pair k allows only turns at right angles to n_k = u_k × a_k; three
  pairs' n_k span all directions, so the plate cannot turn and goes on as before, short of the rod's mass.
  The rank is 7 all over the working range (every rod, r to 0.65 m), but the hold is weaker: the smallest singular value (turns times the plate's
  70 mm) falls from 0.40 to 0.22 at the centre and from 0.21 to 0.04 at the rim. The model's rods are rigid; ones of 5 MN/m would let the plate
  tilt by 0.3 mrad per N m at the centre and 3.4 mrad per N m at the rim, which is not simulated.
- **What breaks off** ([`fallen.rs`](../crates/sim-components/src/fallen.rs)) falls with the velocity and spin it had, as a rigid body,
  and meets the floor (the lowest the machine's platform and payload reach, which is where the 3D view draws the floor), the obstacles of the
  config and the machine's own parts. A contact takes the speed towards each other away at once (no rebound) and rubs with
  Coulomb friction, coefficient 0.4 (`[estimate]`: dry steel on a floor or on aluminium), as impulses at the points that touch; so a bar that
  lands on one end topples and comes to lie. It rests once it has been still for 0.15 s (`[estimate]`). The machine does not feel the
  piece: the push back on it is left out, and no clearance or self-collision check counts it. It is in snapshots and in the scene (part `fallen`).
  A platform that has come loose counts in the self-collision check as the tilted plate and payload it is.
- **A cable robot's shifted pulley and wrongly wound drum** (`cable.<n>`/`anchor_shift`, `spooling`): the shifted pulley is geometry of the
  plant alone. A drum with the cable on its own turns pays out l + δ (l − l_start) at the drum's l, and the cable pulls it with
  (1 + δ) times its force, so the power is the same on both sides. With the drums held the platform goes to where the springs EA / l balance
  again.
- **A machine off level, a warm frame, a floor that shakes** (`base`/`not_level`, `frame`/`warmed`, `floor`/`vibrates`; [`base.rs`](../crates/sim-components/src/base.rs)): the weight's part along a
  frame that leans by θ about x and y is w = g × θ, on everything that moves v'' = v₀'' + M⁻¹ Aᵀ w with A the machine's momentum per coordinate rate; its energy is in the budget with the weight's.
  A warm frame carries the tool by α ΔT times its place on the frame, in the room and not at the drives. A floor moves the feet of the base's springs: K u + C u' on the base, u = v / (2π f) sin 2π f t.
- **Stops, hoses and what they hold back** (`stop`, `hose`): springs between one axis and the frame on the axis's own coordinate, evaluated in every stage. A stop moved in is a second one with the
  config's stiffness; an arm's hose a spring on both sides of its place, a snagged one beyond it only.
- **An arm's worn joints** (`link.<n>`, `joint`, `bar.<n>`): in worn bearings the link tips across its joint's axis to the side the weights beyond press it to, and falls over where their moment turns
  round; the flange follows, and as the tip is some 1e-3 rad it moves no weight that counts. Loose bolts add their play to the gearbox's and to the tip. A link that yields bends in its middle at
  (|M| − M_y) / d while its joint passes more than M_y = law / severity; the kink stays, and d (rate)² is booked as lost. A loose bar rocks freely by two clearances' half each over its lever c before its spring holds.
- **A delta's rod that is there but not as built** (`rod.<n>`; [`loose.rs`](../crates/sim-components/src/loose.rs), [`lengths.rs`](../crates/sim-components/src/lengths.rs)): on the deltas whose platform can come loose it hangs
  from the first moment on six rods, the free body of the broken rod. A bow b (a half sine over the length L) brings the ends nearer by (π b)² / (4 L) and gives b² L / (2 E I) more per newton. A seized ball holds the
  platform's turning against the rod by the moment M, as a couple M / L at the rod's ends too. A worn ball moves in its socket by the clearance all round; a socket on weak springs lifts beyond their pull and is off after its depth;
  released it is off. The rod is then a body of its own with its two ends as coordinates (12 states) and hangs from the arm when its ball is off. On the D2 and the H4, whose platforms the other rods hold level, a wrong length moves the pair's middle
  by half of it. An upper arm made too long is geometry of the plant alone. Not modelled: the angle a ball comes off at, rods that meet each other or the arms.
- **A cable robot's cables** (`cable.<n>`; [`faults.rs`](../crates/machine-cable-robot/src/faults.rs)): too much cable paid out and creep add to its free length; frayed, it has fewer strands (E A) and snaps for good above what is left of its breaking load. A cable off its pulley
  runs straight from the drum. A caught one hangs halfway along the run it had: the piece beyond pulls from there with its E A over its own length, the drum's piece no longer follows the platform, and where the two pulls differ by more than the place holds the cable drags
  through.
- **A crane's wheels, crossbeam and hook** (`wheel.<axis>`, `crossbeam`, `hook`): a greasy wheel is a connection that slips (above) at a share of the motor's peak torque; on one side alone, with `bridge_skew`, the bridge goes askew by the difference of the two
  sides' pulls times half the gauge over the yaw stiffness. A caught hook hangs on a spring at the place it had.
- **A winder's cores, brakes and dancer** (`roll.<id>`/`core_slip`, `brake.<id>`, `dancer`): the roll's shaft has an angle and a speed of its own, tied to the roll by a stiff torsion spring that slides at the torque its friction holds. The dancer without air keeps its weight.
- **Worn pins and cams** (`rod`, `toggle`, `cam`; [`pin.rs`](../crates/machine-crank-cam/src/pin.rs)): the slider has a coordinate g of its own beyond the place the links give it, F(g) = 0 while |g| < c / 2 and a stiff spring with a damper beyond; the drive feels F x'. The clearance is taken along the slider's
  guide. A worn cam lifts by h (1 − w / h_max).
- **What a gripper no longer holds** (`gripper`, `payload`; [`letting_go.rs`](../crates/sim-components/src/letting_go.rs)): a leak Q_l (at the end vacuum p_v) against the generator's Q leaves p_v / (1 + Q_l / Q), reached with V p_v / (Q + Q_l). Jaws hold 2 μ N across
  and N along x. What the part asks is what `gripper-hold` works out; above it the part is lost until the next grip. A part that stands on its tool slides where the tool asks for more than μ (g + a_z): the machine then carries no payload but its weight and its friction,
  the part follows with the friction's acceleration, and beyond `part_lost_at_m` it is off. The parts' energy at these changes is the row `fault`. With `effects.gripper_dynamics` the gripper's faults act in that model instead (leak, end vacuum, friction, the jaws' drive), and it says what slips and what is lost; a part that sticks stays on its give.

## Picking from a conveyor

Source: [`conveyor.rs`](../crates/sim-components/src/conveyor.rs), the conveyor cycle in [`control.rs`](../crates/sim-components/src/control.rs). With a [`[conveyor]`](config-reference.md#conveyor) table the cycle picks parts from a moving belt, one pass per part, on any machine whose tool axes are Cartesian positions; it knows the machine through its tool pose, axis limits and range alone.

- **The belt and its parts**: the belt has run S(t) = v t from the start, or v t² / (2 t_r) during a ramp of t_r (then v (t − t_r / 2)); part k passes the origin at its arrival time and is S(t) − S(arrival) along the belt from there, its grip pose the origin plus that times the belt's direction.
- **A move of a pass** is a superposition: a jerk-limited straight move (`profile::Move`, as a cycle segment's) from where the phase starts to a point Q, plus a belt term whose velocity blends from the start velocity va to the end velocity vb as va + (vb − va) h(u), h(u) = 3u² − 2u³, u = t / T. The blend has no acceleration at either end, so the phases join without a jump in acceleration; it covers T (va + vb) / 2. A target that is at P now and moves with vb is met at T, with its velocity, where Q = P + T (vb − va) / 2.
- **The intercept**: the move is planned with each axis's limits less what the belt term takes: max(|va|, |vb|) of the speed, 1.5 |vb − va| / T of the acceleration (the blend's peak, at u = 1/2) and 6 |vb − va| / T² of the jerk (at its ends). Since these and Q depend on T, T is the shortest time in which the move to Q fits into T, found by bisection (60 halvings from a bracket found by doubling); with va = vb at once, the move's own time. For a trapezoidal move with cruise it is the root of a α T² − (α c + a β + v′) T + β c = 0 (α = 1 − v / (2 v′), β = D / v′, c = 1.5 v, v′ = v_max − v), which the test checks. The sum of move and belt term keeps the axis limits; as the reservations hold over the whole move, it may use less than them: a faster belt makes the moves gentler and longer, and so need not raise the RMS torque (the validation has an 11 % fall).
- **A pass**, from rest above the place (or the start pose): to above the part (va = 0, vb = the belt's velocity), down onto it, the grip (`grip_s`) and up (all with the belt's velocity, the move only along the lift), to above the place (vb = the place's velocity), down, the release (`release_s`), up, and from a moving place to rest above it. The payload is attached at the end of the grip and let go at the end of the release.
- **During the belt's ramp** the part speeds up: the intercept meets it where it is at T, P(T), with its velocity then, vb(T), by Q = P(T) − T (va + vb(T)) / 2 (the same bisection), and the grip follows the belt's own motion S(t). The setpoint's acceleration steps by the belt's, v / t_r, where the grip begins and ends.
- **With input shaping** the shaped setpoint of a plan at the belt's speed lags it by the mean of the shaper's delays, Σ A_i t_i, and is on the plan only once the whole shaper (its last delay) has passed. So the pass is planned for the part that mean ahead on each axis, and the grip and the release last their time plus the shaper's span; the grip as the gripper and the tracking error count it begins once the shaped setpoint is on the part, and lasts `grip_s`. Planned without this, the tool trailed a part on a belt at v by v Σ A_i t_i through the grip (10 mm for a 25 Hz ZVD at 0.5 m/s).
- **Waiting and missing**: passes start also while the belt speeds up. The first part not yet planned for is taken; where the grip would begin before the window, the pass starts later, at the time found by bisection at which it begins at the window's start; on a belt that stands, not before the part has arrived. Where the grip would end beyond the window, or a pose of the pass (every 5 ms) leaves the machine's range, the part is missed and the next is taken. After a thousand misses in a row the cycle ends, and the analysis says that no part can be picked (`error-conveyor-unreachable`).
- **Results** (`CycleLoad::conveyor`): the measured pass is one pick, so the picks a minute are 60 / its time; a machine faster than the parts waits, and its passes come a pitch apart. The tracking error is the most the tool's measured pose, taken along the belt, was from the part's during the grip. The parts missed a minute are those the belt brings beyond the picks a minute, or those missed in the measured pass, whichever is more: one pass cannot see misses that come in bursts. The pass lasts a whole number of steps, so a belt that brings its parts at the pass's own rate differs from it by rounding alone; a surplus counts, as it is, where it is more than one step moves the pass's rate, 60 · dt / T² a minute (`analysis::missed_per_minute`; 1.5e-4 for a pass of 5 s at 62.5 µs). The verdicts are `pick-tracking` (against `conveyor.tracking_tolerance_m`) and `parts-missed` (against 0).
- **Where the parts come and lie** ([`parts.rs`](../crates/sim-components/src/parts.rs), `[conveyor.source]`): with `"random"` the gaps are g + (m − g) E, g the least gap, m the mean and E = −ln(1 − U) exponentially distributed: a Poisson stream where g = 0. Every draw U(seed, channel, n) is SplitMix64 of the seed, what is drawn and the part's number, so a part is the same whoever asks first; the logarithm is computed here from +, ×, ÷ alone, so that every platform gives the same bits. A part lies evenly within ± `spread` of the grip pose; the tool goes to where the camera sees it, evenly within ± `camera_error` of that.
- **Several machines at a belt** ([`line.rs`](../crates/sim-components/src/line.rs), [`board.rs`](../crates/sim-components/src/board.rs)): one list says which part is whose. Each machine plans its next pass as above when it is free, and asks the list for a part: with `first` it leaves a part alone as long as a machine before it on the belt may still take it, with `share` part k is that of machine k mod n and goes to those behind it when that one gives it up, with `nearest` it leaves it to a machine whose grip would begin earlier. A part is lost once it has left every window. The quick way goes from the end of one pass to the next with this planner and nothing else; the full simulation runs the machines' controllers in steps of 1 ms with the same list, so both take the same parts, and the passes differ by when a controller looks (its profile cycle).
- **Buffers and breakdowns**: a machine may take from a buffer or place into one. Before a pass it waits for a part (starved) and for a free place (blocked); the place is kept from then on, and the part is in the buffer once released. The time between two breakdowns (mean `mtbf_s`, running time only) and each repair (mean `mttr_s`) are drawn exponentially; a pass under way is finished first. Of a machine's time the shares busy, down, blocked and starved make 1; its availability is running over running and repair, its OEE the shortest pass times the picks over the time, as every part counts as good. The loss of runs that lose nothing is bounded by the rule of three, −ln(0.05) clumps over the parts that came, a clump being what lies on the belts at once and comes during a mean repair. The sizing looks after 3, 6, 12, 24 and 48 runs, each time with a 99 % interval, so that several looks do not make it careless, and stops once the interval is on one side of `max_loss`; else the line is told as undecided.
- **A shared zone** is booked with the pass: from the samples of the plan (10 ms) at which a part of the machine is in the zone, 20 ms before to 30 ms after; a pass whose stay would meet another's starts later. The full simulation measures the distance between any two machines' parts every 5 ms.
- **The confidence interval** is Student's t over the runs, each with its own seed; within one run the picks are not independent, so nothing is said from one run alone.
- **Obstacles**: `check_cycle` plans the passes for two pitches' worth of parts from the start pose at time 0 (without input shaping) and checks them every 5 ms with the payload as each holds it; the live check (see above) judges the run, and `collision` fails where a pass comes too near.
- **The optimiser** leaves `[[cycle.segment]]` alone with a conveyor (it does not run): it tries no lifts or via points, only the limits and switches.
- **The scene** draws the belt as a band under the grip poses (300 mm wide), slats every 100 mm that run with the belt, and each part on it that is not in the gripper as a 50 mm cube.

Simplifications (not marked in the code): the acceleration step at the grip's ends during the belt's ramp; the shaper's lead is the mean delay at the pose the pass starts from (a shaper that follows the pose may differ at the part); the reserved limits are conservative (the moves are slower than a planner that shares the limits along the move would make them); the second belt carries no parts in the scene, and its slot is wherever the place pose is when the tool leaves for it.

## Other analyses

| Analysis | Definition |
| --- | --- |
| Error bands | The cycle is run with the config as it is and with each parameter of `[bounds]` at its low and at its high value, one at a time. A bound on a value that only an effect that is off uses (`[thermal]` without `effects.part_heating` or `thermal_feedback`, `[thermal_feedback]` without `effects.thermal_feedback`, `belt.tooth_jump_factor` without `effects.belt_tooth_jump`, `ratings.line_module_efficiency` without `effects.regenerative_supply`), or that no cycle uses (`ratings.dc_link_discharge_time_constant_s`, which acts only while the drives are disabled), gets no runs, here and in the sensitivity. A band is the envelope of the verdict's value over all runs; the worst case passes only if every run passes. The runs share the processor cores |
| Sampled error bands | `--bands --samples N`: N runs with every parameter of `[bounds]` between its bounds at once, as a Latin hypercube: the range of each parameter is cut into N equal parts, each part is used in exactly one run at a random place inside it, and each parameter has its parts in a random order of its own. Random numbers from the simulator's own generator and a seed, so a call repeats. Reported per check: the envelope, the worst case, and the share of the runs (the config as it is among them) that pass; a run in which a check does not come up has passed it. It finds what two or more values do together; it does not put a value exactly on a bound, and N runs do not find the worst of the 2ⁿ corners |
| Worst corner | `--bands --worst` (`analysis::verdict_worst`): per verdict a search among the 2ⁿ corners. (1) The one-at-a-time runs above. (2) The corner where each parameter is at the bound that made this verdict worse alone (at its high bound where it moved the verdict not at all); for a verdict that is monotone in each parameter and whose effects do not depend on each other, that is the worst corner. (3) Up to `WORST_PASSES` = 3 passes: every parameter that moved the verdict alone is flipped to its other bound, one at a time; the flips that made it worse are taken together, and the worse of that corner and the best single flip becomes the corner if it is worse than before; a pass that finds nothing worse ends it. "Worse" is the margin, value − limit (limit − value for `belt-least-tension` and the lives, `AT_LEAST`), not the value, because some limits are bounded too (DC link capacitance and threshold). `dc-link-energy` is the exception: it fails only where the braking resistor is needed and has no rating, and with a resistor the link fills up to its room at every corner that brakes hard (margin 0 at all of them), so it is ranked by the energy in the capacitors, a failing run above any passing one. A corner is run once for all verdicts that land on it; reported per verdict is the worst at any run, the one-at-a-time runs and the config as it is included (so the worst is never better than the bands), with its value, limit, result and where the parameters were (a parameter left as configured is at neither bound). Cost: 2n + 1 runs, plus per pass up to the number of parameters per verdict; on the EXCT-30 (24 checks) 3101 cycles on the command line on 21 November 2026, on the single axis (14) about 300 in 3.5 s. A search, not a proof: a worst case that no chain of single flips from the sign corner reaches, or one inside the bounds (a resonance hit by a stiffness between them), can be missed |
| Sensitivity | The same runs, reported as relative changes of peak torque and RMS torque (each of the motor it changes most) and of the cycle time. Ranked by the largest of these six changes |
| Optimiser | Starts from the config. Candidates: toggle corner blending, switch input shaping off where it is on, raise velocity, acceleration or jerk of all axes by 1.5 or 1.2. A candidate without input shaping that fails `settling` and nothing else is run again with the shaper, and with the shaper following the pose where the machine reports a resonance; one with the shaper that still fails `settling` alone, with a second shaper at `profile.shaper2_frequency_hz`, or where that is 0 at the machine's second mode a shaper acts on at the start pose (`Machine::sway_modes`; the crane's upper swing with the hook block, 2.55 Hz), or with one alone at the resonance the machine reports there if that is more than 10 % off `shaper_frequency_hz` (`analysis::second_shaper_frequency`; the crane without the hook block: none, its one swing is the first shaper's). Where a second shaper is on, switching it off is a candidate too. The first of these that is shorter by more than 0.1 ms, has no motor-limit violation and passes every verdict is taken; repeat until none is. **Geometry** (`analysis::lifts`): a lift, traverse and lower is three segments in a row of which the first moves along the last axis only, away from both the start (the target before) and the end of the three, the second along the other axes only at that height, the third along the last axis only; the first two neither dwell nor change the payload. Its lowest height is the farther of the two ends plus `profile.min_clearance_m`. Candidates, before all others: every lift at its lowest, then each alone at its lowest and halfway there. After all others: a lift rounded through a via point (`control::via_pieces`: a line straight up from the start to the lift height, a spline through the via point to the point straight above the end, a line down; timed by `path::plan` within the axis limits, with the transition curves of `profile.path_tolerance_m`), the via point at the middle and 1/2, 1/4, 1/8 of the width above the lift height; a via point moved by 1/8 or 1/32 of the width along each axis; the rounding dropped. A via candidate whose planned poses between the two ends (along the other axes) come nearer to the ends than the lowest height, less the path tolerance, is not run. The new cycle is reported as a whole (`changes` entry `cycle.segment`, applied by `set_text`) and per lift (`Optimised::lifts`). On the default T-gantry with a clearance of 0.1 m the lifts go to 0.15 m and the cycle from 6.08 s to 2.228 s with the other steps (2.344 s robust; `sim-cli optimise t-gantry --set profile.min_clearance_m=0.1 [--nominal]`, 17 November 2026 and re-run 21 November; 3.36 and 3.44 s before); a rounded lift never won there (300 runs, with and without a path tolerance of 2 mm): the arch's curvature and its slower speed cost more than the two stops it saves. **Obstacles** (`over_obstacles`): where the config has obstacles, a lift's lowest height is the lowest at which its traverse, followed straight at that height with the machine at rest every millimetre (as `check_path`), keeps the clearance to them with the collision bodies; from the height above, it is moved by what the clearance lacks (or has too much, never below the height above) until it is the clearance to 1 nm, at most 40 times within the axis range (none found: the lift is not lowered). The bodies move with the last axis one to one, so a box across the traverse is cleared in one step: lift = top of the box + clearance + how far the lowest body reaches below the tool. The run sways a little (0.05 mm on the T-gantry), so a candidate that fails `collision` alone by less than 1 mm is run again, at most twice, with the lifts the obstacles raised higher by what it lacked and 1 µm. A lift an obstacle raised is also tried rounded through a via point over the obstacle's nearest pose at that height and 1/8 of the width above it, its ends at the height above pick and place; every via candidate's planned path is checked against the obstacles (clearance kept) before it runs. **Profile** (`profile`, `lift_profiles`): per obstacle, `over_obstacles` with it alone; those it raises are in the way, with the stretch of the traverse (every mm, at the lowest height, at rest) nearer to it than the clearance; overlapping stretches merged at the higher height; with two or more, two via points per stretch at its height, at its ends. The ends of the path at the height above pick and place. The planned spline is checked as every via candidate, and where it lacks clearance, all points are raised by what it lacks and 1 µm, three times at most; a profile that still lacks it is dropped. It is a candidate beside the via over the nearest pose; a profile is not moved, only kept or dropped. **Robust** (`OptimiseOptions::robust`; `sim-cli optimise` without `--nominal`, the app with "error bands" ticked): the fastest setting found is judged with the error bands (one bound at a time, 2n + 1 runs); where it fails a check there that the cycle as configured passes there, the accepted steps of the search are judged from the fastest down, each 2n + 1 runs, until one passes; the cycle as configured passes by definition. A step that fails `collision` alone in the bands, by less than 1 mm, is judged again (one run and its bands) with the lifts the obstacles raised higher by what the bands lacked and 1 µm. Checks the configured cycle fails in its bands already are reported (`Robust::excused`) and not judged. EXCT-30 (21 November 2026): the search's 1.390 s fails `belt-least-tension` and `settling` in the bands; four steps back, 1.756 s, passes; 6 × 139 = 834 band runs, nothing excused. Default T-gantry: 3.244 s fails `settling`, one step back, 3.248 s, passes; 3 × 63 = 189. **Worst corner** (`OptimiseOptions::worst`; `sim-cli optimise --worst`, the app with "worst corner" ticked): the same, judged with `verdict_worst` in place of the bands. The search stops after the first batch of runs (the 2n + 1 runs alone, the corners, a pass's single flips, its combined flips) in which a check judged on fails; it starts per verdict from the sign corner and from the previous judged step's worst corner (its parameters left as configured at the sign corner's bound), the worse of the two. The fastest is judged first, stopping at any failure; where it fails, the configured cycle is searched whole for the excused checks, the fastest judged again on the rest where it failed only excused checks or `collision`, then the accepted steps from the fastest down until one passes (step 0 passes by definition): pass and fail need not follow the steps, so none above the result is left out (`fastest_passing`; until 17 November a bisection, which could end below a faster step that passes). EXCT-30 (17 November 2026, from the fastest down): the fastest (1.390 s) fails `belt-least-tension` and `settling` at the corner, and so does every one of the eight steps, `pulley-bearing-life` excused; the result is the configured 2.048 s, 5444 corner runs, 63 min on 4 threads (21 November 2026: the same result, 5371 corner runs) (the bisection judged three steps of seven, 3001 runs). Default T-gantry (26 November 2026): the search's 3.244 s fails at the corner; four steps back, 3.382 s (velocity × 1.8, acceleration and jerk × 1.5, corner blending on) passes, settling the tightest at 0.0968 of 0.1 mm; 3769 corner runs. Not the default for that time. **Front** (`OptimiseOptions::pareto`): every setting run that passes every verdict, and from the result its acceleration and jerk, and all three limits, times 0.8, 0.6 and 0.4 (six runs), as (cycle time, energy per cycle from the supply, highest `MotorLoad::utilisation`); kept are those no other is as good as in all three and better in one (`non_dominated`). Energy from the supply (`supply_energy`): what the drives drew less what they fed back, plus what the braking resistor burned (a shared one once); with the DC link simulated also what the bleeders took and the line module's (or rectifier's) loss, (1/η − 1) of what it put into the DC link and (1 − η) of what it fed back, so that it is what the line gave less what the mains got back (`the_supply_energy_closes_with_the_dc_links_books`, within 1e-6) |
| Frequency sweep | No control. A sine torque on one motor on top of the holding torques; that motor's speed is correlated with sine and cosine over whole periods (at least 0.2 s) after settling (at least 0.3 s). Gain in rad/s per N m |
| Step response | The machine settles for 0.05 s, then the position setpoint of one axis is offset by the step size, without feedforward. Rise time 10 % to 90 %; overshoot as a fraction; settling to within 2 % |
| Closed-loop response | Without feedforward, as the step response: a sine offset on the position setpoint, measured at the tool. Bandwidth: where the gain first falls below 1/√2, interpolated on the logarithmic frequency axis |
| Motor search | See the [user guide](user-guide.md#find-the-lightest-motor). Velocity gain of a candidate = the config's gain × sqrt( ratio of inertia seen × ratio of rotor inertias ), rotor inertia with the gearbox's own, against the config's own numbers. The same rule applies wherever a part is named (`[parts]`, `--motor`, `--gearbox`). "Tightest check" leaves out `dc-link-overvoltage` and, with a braking resistor in use, `dc-link-energy` while they pass. **Duty mix** (`search::mix_verdicts_with`): over several duties (weight, cycle) each check is the worst duty's (failing before passing, then the highest utilisation), but the heat goes over the mix as the duties take turns, each for its weight times its cycle time, in the order given, over and over: the periodic state of the winding's thermal model (one node, or winding and housing with `effects.motor_thermal_nodes`, with each duty's settled rise and iron loss, `winding_stretch`), whose peak is found in closed form (`periodic_peak`: a period maps the state x₀ to M x₀ + v, the periodic state is (I − M)⁻¹ v, and within a stretch the output has at most one turning point). `motor-thermal` is the highest winding rise of that state; `drive-current` the root of the highest of the drive's thermal image driven by each duty's mean square current where the config has `ratings.drive_overload_time_constant_s` (else the time-weighted RMS, sqrt(Σ w RMS² t / Σ w t)); `motor-s1` each duty's (RMS torque / S1 limit)² through the motor's one node. Duties much shorter than the time constants give the heat of the mix's mean, much longer ones the worst duty's own; in between the order matters. Cycle time and supply energy are the means per cycle, weighted by the duties' weights |

## Positioning accuracy

`accuracy::study` (`sim-cli accuracy`, `ks.accuracy`) runs each tool axis through ISO 230-2's linear cycle and judges the real tool pose at rest; see the [user guide](user-guide.md#how-accurate-and-repeatable-is-an-axis) for the procedure.

| Quantity | Definition |
| --- | --- |
| Deviation x_ij | Real tool position less the target, averaged over the last tenth of the rest at target j, approach i |
| x̄↑, x̄↓, s↑, s↓ | Mean and sample standard deviation (n − 1) of the approaches from below and from above |
| B | max_j \|x̄↑ − x̄↓\| |
| R | max_j max(2s↑ + 2s↓ + \|x̄↑ − x̄↓\|, 4s↑, 4s↓) |
| E | max of all x̄↑, x̄↓ − min of them |
| M | max_j (x̄↑ + x̄↓)/2 − min_j of the same |
| A | max_j max(x̄↑ + 2s↑, x̄↓ + 2s↓) − min_j min(x̄↑ − 2s↑, x̄↓ − 2s↓) |
| AP, RP, vAP (tool) | Over the axes in metres, per target and direction: the distance of the barycentre of the attained poses from the target; l̄ + 3 S_l, l the distances from the barycentre; the distance between the two directions' barycentres. Each the largest over targets and directions |

**Thermal growth** (`effects.thermal_growth`) and **lead error** (`effects.lead_error`), both optional keys, off where a config does not have them, for the axes of `accuracy.axes`: the real position is x + α (ΔT_config + ΔT_part) (x − x_fixed) + e(x), x the position the controller holds, α `accuracy.screw_expansion_per_k` (11.5e-6 / K, hardened bearing steel) or `accuracy.belt_expansion_per_k` (11.5e-6 / K, [estimate]: the steel tension cords set the pitch; no belt datasheet found gives a coefficient; a glass-fibre cord would be about 5e-6, aramid about −2e-6), ΔT_part the rise of the named heated part (`Sim::heated`), e the lead error table linear between its rows and constant beyond them. The map is applied to the measured tool pose, not inside the machine's equations: a lead changed by 1e-4 changes the inertia the motor sees by 2e-4, far below what matters for a static test. With `effects.load_encoder` neither is applied; with `effects.scale_error` the linear encoder's own error is, on every axis in metres: a straight line from −e at one end of the travel L to +e at the other, e = a · max(1, L / L_a) + i, a the accuracy grade, L_a the length it holds over, i the interpolation error. A grade ±a says that the error over any L_a stays within the band, so this is its worst case; a real encoder's curve lies inside.

## Effect views

Sources: `losses` and `view_signals` (the machine's `loss_powers` and `effect_signals`) in each machine's `lib.rs`; `Lugre::steady`, `Lugre::split` and the `loss_power` functions in [`mech.rs`](../crates/sim-components/src/mech.rs); `EnergyBudget`, `Tally`, `Comparison` and `compare_effect` in [`analysis.rs`](../crates/sim-components/src/analysis.rs) and `analysis/`; `HeatedPart` and `Sim::scene` in [`sim.rs`](../crates/sim-components/src/sim.rs); the conventions `TORQUE_PARTS`, `LOSS_PREFIX`, `ENERGY_PARTS`, `FRICTION_SIGNALS`, `THERMAL_KINDS`, `TEMPERATURE_PREFIX` and the methods `friction_contacts`, `friction_curve`, `belt_sections` and `thermal_parts` in [`machine.rs`](../crates/sim-core/src/machine.rs).

A machine tells the effect views what it knows through signals with fixed names and four methods with defaults; a machine that has none of them still runs, and the views say nothing about it. Front ends and the analysis find the signals by their names only.

**Cost.** The torque breakdown needs the machine's accelerations, one more evaluation of its derivatives. So the machine gives its signals in two parts: `base_signals` (tensions, guide loads, gearbox torques: what the verdicts look at every step) and `effect_signals` (the signals of the views, after them), and the loss powers alone as `loss_powers`, without derivatives. `Sim::sample` and `run` take both parts; `Sim::step` takes only the loss powers, and only with `effects.part_heating` or `thermal_feedback`; the analysis adds up breakdown and budget only where they are asked for (`analyse_cycle_with(sim, views)`: the app's analysis and `sim-cli analyze --breakdown/--budget` ask, bands, sensitivity, optimiser and motor search do not). Every number is the same either way (`the_cheap_signals_and_the_lean_analysis_change_no_number`).

**Run time of the analyses** (13 November). Where a cycle run's time goes, release build, measured on one run each: the integration of the machine (16 evaluations of its derivatives per base step: RK4 with 4 sub-steps, 176 ns each on the T-gantry) is 90 %; the analysis's tally 10 %, of which the path error (the tool against the last 500 setpoints, every millisecond) was 6 %, the machine's own signals every step 2 %, the sample of all signals every millisecond 1 %. Changed without changing a number: the sensitivity's runs share the processor cores (they ran one after the other); the tally samples only the signals of `base_signals` where every signal it looks at is among them (`Sim::sample_base`); the path error skips a piece of setpoint path that the tool is beyond along one axis by more than the nearest distance found so far (plus 1 pm), looking at the newest pieces first, and reuses the oldest setpoint's storage; the bands and the worst-corner search in the app share their first 2 n + 1 runs (`verdict_worst_and_bands`). The searches were on all cores already, and 8 cores with 16 threads are the limit there.

### Torque breakdown

Per motor four signals `motor.<id>.torque_inertia`, `_gravity`, `_friction`, `_rest`. The machine's own forces are mapped onto the motors with the transpose of its rigid kinematics, the mapping the torque feedforward uses. T-gantry, with k_r = r / (2 i) and s = +1 for motor A, −1 for B:

```text
inertia  = k_r · (I_x + s · I_z)
I_x      = m_c · (ẍ + q̈) + m_z · (ẍ + q̈ + ü) + m_M · ẍ + m′ · w · (v_x − w/2)       elastic
I_x      = (m_x + m_M + m_idler,x + m_chain(x)) · a_x + ½ · m′ · v_x²                   rigid
I_z      = (m_z + m_idler,z + m_M) · z̈
gravity  = s · k_r · m_z · g
friction = τ_shaft(ω) + τ_brake + τ_gear loss + k_r · (F_f,x + F_idler,x + drag + s · (F_f,z + F_idler,z))
rest     = τ − inertia − gravity − friction
```

m_M = 2 (J_pulley + i² J_rotor) / r² is both pulleys and both rotors seen at the tool; m_c is the carriage with its idler and chain mass; w the carriage's speed over ground. The gearbox loss at the rotor is τ_g / i − τ_out / i in the elastic model (what the rotor gives the gear less what reaches the pulley, over the ratio) and (τ_through − τ_out) / i in the rigid one. Single axis, with r / i in place of k_r: inertia = r / i · ((m + J / r²) · a + ½ m′ v²) with J = J_pulley + i² J_rotor, gravity = r / i · m g sin(incline), friction = τ_shaft + τ_brake + τ_gear loss + r / i · (F_f + drag).

**Inertia is taken at the load's acceleration**, with rotors and pulleys turning as a rigid machine would turn them at it. Rotors and pulleys that ring against the load on the belt or knock through the gearbox backlash are then in the rest, together with the belt force that drives the ringing. Taken at the rotors' own accelerations instead, the backlash knocks of the default T-gantry put peaks of 1.3 N m into the inertia part and the opposite into the rest, with a peak motor torque of 0.64 N m (measured before the winding was integrated with the mechanics; 0.67 N m now).

**The rest** holds: the belt's and the gearbox's elastic forces beyond what the load needs (stretch, ringing, backlash), the force of the leaning Z axis's spring on Z, ripple and cogging (τ − ripple(τ)), tooth meshing, the process force and the end stops. In the rigid model only ripple, meshing, process force and end stops are left; with those off, the rest of a rigid model is zero to rounding (`a_pure_inertia_move_is_all_inertia`).

**The parts add up to the motor torque** at every step to rounding (1e-9 relative is tested), because the rest is defined as what the other three leave. A breakdown that left the rest out would have to add up by itself; this one cannot fail to, so what the tests check is that the three named parts are right (hand calculations) and that the rest is nothing where nothing elastic is.

The analysis looks at the parts every step and reports per part its peak of |value| and its RMS (`MotorLoad::torque_parts`). Peaks and RMS values of the parts do not add up to those of the torque: they come at different times.

### Loss powers and energy parts

Signals `power.<place>` in W. Each is what goes into a place of the machine less what that place stores, so that together they close the machine's balance: the work of the motor torques Σ τ_k Δφ_k equals the change of `Machine::energy` plus the time integral of all `power.*` (`testkit::loss_budget`, 0.1 %; measured 1e-4).

| Signal | Power |
| --- | --- |
| `power.guide_x`, `power.guide_z` | F_f · v, the LuGre force times the guide's speed. Counts what the bristles store as lost; that is below a millijoule |
| `power.idlers` | F_idler,x · v_x + F_idler,z · v_z |
| `power.cable_chain` | drag · v_x |
| `power.shaft_<motor>` | (τ_shaft(ω) + τ_brake) · ω |
| `power.gearbox_<motor>` | Elastic: (τ_g / i) · ω − τ_out · θ̇ − k_g · twist · (ω / i − θ̇), the efficiency loss and the damping. Rigid: (τ_through − τ_out) / i · ω. On a direct drive (ratio 1, `Gearbox::is_coupling`) the `[gearbox]` table is the coupling, and this is the coupling's damping c_g · (ω − θ̇)², labelled "Coupling damping loss": the EXCT-30's 9.1e-5 J per cycle |
| `power.belt` | Per section T · d(geo)/dt − M · d(mat)/dt − dV/dt; c_s · (rate)² while taut |
| `power.frame`, `power.tool_flex` | c_f · q̇², c_u · u̇² |
| `power.hard_stops` | −(F_stop + k_s · beyond) · v per axis |
| `power.other` | (τ − ripple(τ)) · ω per motor, less what the tooth meshing and the process force put in. What the process takes is work done on the workpiece; ripple and meshing can give or take |

Signals `energy.kinetic`, `energy.potential`, `energy.elastic` in J; they add up to `Machine::energy`. Elastic is belt, gearbox springs, frame spring, the leaning Z axis's spring and the end stops.

### Energy budget

`EnergyBudget` of a cycle or path, over the measured pass (for a cycle from the state after the step in which the pass begins):

```text
supply = Σ P · dt                                         drives' electrical power, net; without the DC link
       = Σ drawn                                          with effects.dc_link: what the rectifier (or line module) drew from the line
rows   = copper loss per motor  Σ E_cu                    integrated with the mechanics (see the winding)
       + braking resistor (with the DC link; a shared link's one resistor once)
       + DC link discharge of drives switched off           with the DC link: ½ C (U² − U'²) per step through the bleeder
       + fed back into the mains                          with effects.regenerative_supply
       + line module (or rectifier) loss                  with effects.dc_link: (1/η − 1) of what it put into the link + (1 − η) of what it fed back
       + every power.* · dt
       + ΔE windings (½ L i² of all motors)
       + ΔE capacitors (with the DC link)
       + Δenergy.kinetic, Δenergy.potential, Δenergy.elastic
       + carried off with the payload = −(sum of the steps of Machine::energy when the payload switched)
       + crash = work the obstacles' pushes took out of the machine                with effects.crash
unaccounted = supply − rows
electrical  = supply − copper − resistor − discharge − mains − line module − ΔE windings − ΔE capacitors − Σ W   (W: shaft work)
```

The drives' own electronics are not in this book, which ends at the DC links; `supply-power` and the optimiser add them. η is `ratings.line_module_efficiency` (a link of its own takes its motor's): an S210's rectifier loses its share of what it draws too, whether or not anything is fed back, so with a DC link the supply is 1/η of what the DC link received (η = 0.98 in the shipped configs: 2.04 % more). The rectifier's energy is counted on its own, every step, as what lifts the capacitor energy back to that of the bus voltage. A payload picked up brings its kinetic and potential energy into the machine and one put down takes it away; the simulation adds up these steps (`Sim::payload_energy`). The stores are read after the last step counted: a cycle's measured pass leaves out the step in which it begins and the one in which the next begins, flows and stores alike. (Until 12 November the stores were read one step later than the flows ended, which on the loss-free elastic configs put up to 0.8 % into "not accounted for", taken then for backlash knocks.)

**The electrical side is checked on its own** (`EnergyBudget::electrical_unaccounted`): the supply against copper loss, resistor, the discharge of drives switched off, mains, line module, the windings' and the capacitors' stored energy and the work the torques did on the shafts, integrated with the windings (`EnergyBudget::shaft_work`). Within `ELECTRICAL_TOLERANCE` = 1e-6 of the supply on every machine and config, the loss-free ones included: measured at most 3.2e-7 (single axis, loss-free inclined), 1e-12 on the default configs; it falls by 15 with each halving of the integration step, as fourth order does. With `effects.back_emf` off the shaft work comes from nowhere and this does not close; no shipped config has it off. What `unaccounted` holds beyond it is the machine's own balance.

**Tolerance.** What is not accounted for stays below `BUDGET_TOLERANCE` = 0.1 % of the supply on every config, the loss-free ones included: measured 0.0004 % on the default T-gantry (−6.4e-4 J of 144.1 J, `sim-cli analyze t-gantry --budget FILE`, 21 November 2026; −7.1e-4 J of 142.9 J on 17 November, −5.4e-4 J of 143.0 J earlier that day; 0.009 %, 1.2e-2 J of 139.5 J before), 0.00001 % on the single axis, 0.0004 % on the EXCT-30, at most 0.03 % on the loss-free elastic T-gantry (`the_energy_budget_closes_on_every_machine_and_config`). It is the machine's losses taken at the end of each base step and summed times the step, the trapezoid rule but for the ends of the pass, and the undamped ringing knocking through the gearbox backlash on the loss-free configs, which the fixed step integrates through without events. An axis in an end stop is the exception: the stop's damper takes kilowatts from the moment of contact, which the value at the step's end misses for up to a whole step, so there `power.hard_stops` is summed over the sub-steps the step is cut into (`Sim::step_losses`). Before 23 December the rotary hexapod, its platform fallen 0.24 m onto its cranks' stops with slipping couplings, was 0.5 J of 276 J off; since then 6 mJ, one sub-step's share.

### Friction view

Per contact that `friction_contacts` names (the X and Z guides of the T-gantry, the X guide of the single axis), `friction_curve(i, v, λ)` is the steady sliding force of the LuGre model split into three parts:

```text
[ λ · F_c · sign(v),   b · v,   λ · (F_s − F_c) · exp(−(v / v_s)²) · sign(v) ]       sum: g(v) · sign(v) + b · v
```

Its signals `<id>.friction_speed`, `_coulomb`, `_viscous`, `_stiction` and `_load_scale` give where the contact is now: the guide's own speed (on the T-gantry the carriage along the beam, not the tool tip over the floor), λ, and the force of the LuGre state split as b · v and the bristle force σ₀ s + σ₁ ds/dt shared in the proportion λ F_c : λ (F_s − F_c) e^(−(v/v_s)²). In steady sliding these are the curve's parts; held at rest the bristle force is shared in the proportion of F_c to F_s − F_c. The three add up to the signal `<id>.friction`. The app draws the curve at the load factor of the newest sample, at 200 speeds from −v_max to v_max of the axis, closer together near standstill (v_max · (j/100)³), and the point (speed, force) of the newest sample on it; off the curve means the bristles are not in steady sliding (breaking away, reversing).

Not in the friction view: the motor shafts' friction (Coulomb and viscous, no stiction), idlers and cable chain. They are in the breakdown's friction part and in the energy budget.

### Thermal model and view

**Windings** (`effects.winding_heating`, on by default): one thermal mass per winding, as before (see the drive). At a constant current i the rise follows τ dϑ/dt = R(ϑ) i² · R_th − ϑ with R_th = ϑ_rated / (R(ϑ_rated) i_rated²), so it settles at the rated rise at the rated current and rises with the time constant τ = `motor.thermal_time_constant_s`.

**Gearboxes and guides** (`effects.part_heating`, off by default): `thermal_parts` names the parts that warm, each by the id of its loss signal `power.<id>` and its kind (`gearbox` or `guide`). Each is one thermal mass with a thermal resistance R_th to its surroundings:

```text
tau · d(rise)/dt = R_th · P − rise              P = power.<id>, the loss the energy budget counts
rise(t + dt)     = rise + (1 − exp(−dt / tau)) · (R_th · P − rise)        every base step, P at the end of the step
```

The step is the exact answer of the first-order lag to a loss held over the step. Under a steady loss the rise settles at R_th · P, and the gap to it shrinks by the factor e every τ. R_th, τ and the rated rise come per kind from `thermal.<kind>_resistance_k_w`, `_time_constant_s` and `_max_rise_k`. The model lives in the simulation (`Sim`), not in the machine: the machine's state, its energy and the standard suite are untouched, and nothing feeds back (friction and efficiency do not change with the temperature; `effects.temperature` stays the hand-set factors). The rises are the signals `temperature.<id>` (K), present whether or not the effect is on; switched off, they stay where they are. A reconfigure keeps the rise of every part that is still there.

| Machine | Parts | Shown in the 3D view by |
| --- | --- | --- |
| T-gantry | `gearbox_a`, `gearbox_b` (`power.gearbox_a/b`), `guide_x`, `guide_z` (`power.guide_x/z`) | the gearboxes, the carriage, the Z axis's column |
| Single axis | `gearbox_m`, `guide_x` | the gearbox, the carriage |

A direct drive (`gearbox.ratio` = 1, as the EXCT-30) has no gearbox: its gearboxes are not among the parts that warm, are not in the thermal view and not judged; what `power.gearbox_*` counts there is the coupling's damping (see the loss powers).

**The view** draws, over the scopes' window, the rise of each winding and, with `effects.part_heating`, of each heated part, and a table: now, where it settles on the analysed cycle, its rated rise and the share of the rating where it settles (marked "above the rating" over 100 %). The share is that of the settled rise, not of the rise now: with time constants of 20 to 40 minutes the rise now is a few percent of where the part ends up. A winding settles at `MotorLoad::winding_rise` (the copper loss of the cycle's RMS current at the resistance of that temperature); a part at R_th times its mean loss over the measured pass, `CycleLoad::part_rises` = R_th · Σ P dt / cycle time, the same as its row of the energy budget over the cycle's duration. Winding rises are rated by `motor.rated_temperature_rise_k`. The checks `gearbox-thermal` and `guide-thermal` judge the same settled rises.

**Estimates.** The guide's R_th is that of the rail and the aluminium profile it is bolted to, not of the carriage alone: the carriage runs over the whole stroke and spreads its heat along the rail, and aluminium conducts well. About 0.35 m² of profile at 10 W/(m² K) (still air about 5, radiation of anodised aluminium about 5) with a fin efficiency of about 0.6 gives 0.5 K/W (bounds 0.25 to 1); about 5 kJ/K of aluminium and steel gives τ ≈ 40 min. The carriage alone, 2 K/W as first estimated, put the EXCT-30's X guide at 101 K (50.7 W mean loss) and the single axis's at 50 K, above the 40 K rating with the effect on (the default T-gantry's 16.8 K passed). With 0.5 K/W they settle at 25.3 K and 12.5 K; at the high bound of 1 K/W the EXCT-30's X guide reaches 50.7 K and fails the band's worst case. One R_th per kind: the T-gantry's Z guide sits on a smaller profile and is taken with the X guide's value.

**Colour.** `Sim::scene` gives a part a heat value h = rise / rated rise (`Part::heat`): the k-th motor housing (`scene::MOTOR_PART`, drawn by `drive_unit`) with motor k's winding while `effects.winding_heating` is on, and the part `thermal_parts` names with its rise while `effects.part_heating` is on. The 3D view then draws the part in the heat scale in place of its own colour: blue at 0, yellow at 0.5, red at 1, magenta above 1 (`model::heat_color`).

### Temperature feedback

Source: `ThermalFeedback` in [`mech.rs`](../crates/sim-components/src/mech.rs); `effects.thermal_feedback`, off by default. It replaces `effects.temperature`: while it is on, the hand-set factors of `[temperature]` are not used. It warms the parts as `effects.part_heating` does (`sim::heats`), whether that is on or not, and before each base step `Sim` tells the machine the rises the last one ended with (`Machine::set_part_temperatures`). The config's friction, efficiency and EA hold at `thermal_feedback.reference_c` (20 °C, the temperature gearbox makers quote their no-load torque at); the machine stands at `ambient_c`, and a part is at ambient plus its rise.

```text
nu(T) / nu_ref = exp(B · (1/T − 1/T_ref))                 T in K, B = thermal_feedback.viscosity_slope_k
guide:   b = b_config · nu(T_guide) / nu_ref              Coulomb and stiction levels stay
gearbox: 1 − eta = (1 − eta_config) · (1 − s + s · nu(T_gearbox) / nu_ref),   at least 0.01       s = gearbox_viscous_loss_share
belt:    EA = EA_config · (1 − alpha · (T_ambient − T_ref))                    alpha = belt_stiffness_coefficient_1_k
```

- **Viscosity.** Andrade's (Arrhenius) law for a lubricant's viscosity. B from a mineral oil's viscosities at 40 and 100 °C (viscosity index about 100): ISO VG 32 (32 and 5.4 mm²/s) gives 3470 K, VG 68 (68 and 8.7) 4000 K, VG 220 (220 and 19.4) 4730 K; 4000 K, bounds 3470 to 4730. 30 K above the reference the oil has 0.2817 of its viscosity, at −10 °C 4.74 times.
- **Guide.** The viscous coefficient is the lubricant's drag and follows the viscosity; the Coulomb level of a rolling contact and its seals is taken as constant.
- **Gearbox.** Without `effects.gearbox_drag` the model has one efficiency and no no-load torque. Makers quote the no-load running torque at 20 °C and it falls as the gearbox warms (churning and bearing drag in thinner oil), while the tooth friction under load does not. So a share s of the loss (1 − η) follows the viscosity, the rest stays: an estimate, s = 0.5, bounds 0.25 to 0.75. 30 K warm, a 95 % gearbox has 96.80 %. With `effects.gearbox_drag` the churning and bearing drag is the [no-load torque](#gearbox) itself, T_0 ∝ (ν / ν_ref)^(2/3) at the gearbox's temperature, and s is taken as 0: the efficiency is the teeth's. Harmonic Drive's chart of a size 32 gear (20 to 40 °C: 0.54) agrees with this law at B = 4000 K (0.56).
- **Shaft seals.** The motor shaft's Coulomb and breakaway levels are its seals' and bearings'; on a geared motor the seal is the gearbox's input seal in its lubricant: (ν / ν_ref)^m at the gearbox's temperature, m `seal_viscosity_exponent` (estimate 0.33, bounds 0 to 0.5). At −10 °C (ν 4.74 times) that is 1.67 times the level, at 30 K above the reference 0.66.
- **Belt.** Polyurethane softens as it warms, but the steel cords carry EA, and steel's modulus falls by about 2.5e-4 per K: alpha = 3e-4 per K (bounds 0 to 1e-3), 0.6 % at 20 K. The belt is taken at ambient: it has no loss of its own in the model, and an EA that changed while running would change the stored energy without a loss to account for it. So the belt's factor acts only when ambient differs from the reference.
- Without part heating's losses the parts stay at ambient; the windings are not part of this (their resistance already follows their temperature, `effects.winding_heating`).

Tests: `the_temperature_laws_follow_their_formulas` (the factors at fixed temperatures), `with_thermal_feedback_friction_and_gearbox_loss_follow_the_temperature` (the machines at 30 K), `a_guide_settles_where_its_loss_and_heat_flow_balance` (single axis, R 2 K/W at 1 m/s: rise = 2 (λ F_c + b ν/ν_ref v) v settles at 40.2 K instead of 72.5 K).

### Thermal warm start

Source: `analyse_cycle_with` and `analyse_trajectory_with` in [`analysis/cycle.rs`](../crates/sim-components/src/analysis/cycle.rs); `effects.thermal_warm_start`, on in the shipped configs. It is not a physical effect but how the analysis starts; it sits among the effects because every switch of a run does, the app shows it there, and a config without it keeps starting cold. With thermal time constants of 20 minutes to an hour, a cycle of seconds analysed from cold sees every part at the temperature it started with: the winding's resistance at ambient, and with `effects.thermal_feedback` the guides' friction and the gearboxes' losses cold. A machine that sizing judges has run for a while.

The rises that act back on the run are the windings' (with `effects.winding_heating`: their resistance) and the gearboxes' and guides' (with `effects.thermal_feedback`). Where there are such rises, the cycle repeats:

```text
pass 1                 from cold, not measured (as before)
pass 2                 measured from where pass 1 left the rises r_2: settles them at s_2
                       (winding: settled_rise(I_rms); part: R_th × its mean loss, as the thermal checks judge)
pass 3                 measured with every rise put at s_2 at its start: r_3 = s_2
pass k + 1             the fixed point of the straight course through the passes: r_(k+1) = r_k + (1 − B)⁻¹ (s_k − r_k),
                       B each rise's own slope m = (s_k − s_(k−1)) / (r_k − r_(k−1)), clamped to [−20, 0.5], corrected
                       to pass through every pass before too (Broyden's update); m alone where that step is
                       longer than 2 max |s_k − r_k|
                       or, where passes within 1 K lie on both sides, the balance r = Σ λ_k r_k, Σ λ_k (s_k − r_k) = 0
stop                   when max |s_k − r_k| ≤ 0.1 K (WARM_START_TOLERANCE_K), or, after 4 warm passes (WARM_START_PASSES), when a pass
                       started within 0.1 K of the balance, or after 12 (WARM_START_PASSES_MOST)
```

The step: a warmer guide or gearbox loses less (its lubricant thins), so the rise a pass settles at falls with the rise it starts at, and plain substitution r = s oscillates towards the fixed point; on the EXCT-30's guide (slope about −0.4) it was still 0.3 K off after four passes. A winding's settled rise depends on its current alone, which a warmer guide changes: a slope per rise takes that for the winding's own, and with the passes before in B it is told apart (as many passes as rises give all of B; `the_warm_start_finds_the_fixed_point_of_rises_that_act_on_each_other`).

The last measured pass is the result; `CycleLoad::warm_start` has the warm passes and the last change, and the verdicts a row `thermal-warm-start` (that change against 0.1 K). A rise that does not settle (a winding loaded beyond what its copper can shed) ends the iteration at once, not converged. So does a run that stops (a drive trips, the machine hits an obstacle) in a warm pass; one that stops before a warm pass began was measured from cold, as `CycleLoad::warm_start` then says. Neither has a `thermal-warm-start` row: the trip, the crash or `motor-thermal` fails for it. Over a measured pass the rises drift with their time constants, by a hundredth of a kelvin in a cycle of seconds. A trajectory or path (`analyze --path`) counts as a cycle that repeats: between passes the machine goes back to its start (`Command::MoveTo`) and rests 0.3 s; the rises are set after that, and what the way back left ringing in a lightly damped machine is in the next pass. Each warm pass costs one more cycle. On the shipped configs one (the windings alone converge in one: their settled rise depends only on the current); with part heating and the feedback on, two (T-gantry, delta picker) or three (single axis, EXCT-30, which ends 0.045 K off). `verdicts` on the default T-gantry with the feedback on took 3.8 s against 2.9 s from cold.

Where the passes do not converge within 4 warm passes, the settled rises may repeat over a period of 2 or 3 passes
(a pick that alternates between two places): `period_of` finds it, and the warm start goes on with spans of that period,
measured as one. Where there is none, no rise settles at itself, for one of two reasons:

- The settled rise jumps. The EXCT-30 on some 1FK2 motors at the worst corners of its bounds, its velocity loop near its
  limit, rings a little longer or shorter for a start 0.05 K higher, and its windings settle 0.7 K apart.
- The cycle does not repeat: what one pass leaves moving carries into the next. The crane with `effects.hook_block` on
  its unshaped cycle: the double pendulum carries the swing (0.57 m at the dwells), and two passes from the same start settle
  0.107 K apart, beyond the 0.1 K (until 27 December 2.7 K, the bridge's winding at 1.9 to 4.7 K pass by pass); shaped it
  converges to 0.017 K.

The machine, whose rises move by about a thousandth of the difference in a pass, then stays at the balance r above,
where the mean loss of the passes holds the rise (`the_warm_start_stays_at_the_jump_of_a_settled_rise`). The warm start
goes on until a pass starts there, and that is the measured pass; `thermal-warm-start` is how far its start is from the
balance plus what the balance lacks to close. One more pass is run from the same rises (`WarmStart::repeat`, verdict row
`thermal-cycle-repeat`): settle the two alike, the rise jumps there; further apart than the tolerance, the motion itself
differs from pass to pass. The measured pass is one of those that balance: its winding rise is up to their spread off
the mean.

What it moves: the most loaded winding of each machine settles at 1.4 to 35 K on the shipped cycles; on six of them (single axis, T-gantry, D3, parallel SCARA, stacker crane, flying saw) the verdicts move by less than 0.5 % against a cold start, the energy of the DC link by up to 5 %. With part heating and the feedback on, the single axis's guide settles at 10.03 K instead of 12.52 K (its viscous friction is 0.637 of the cold one there, not 1) and its `gearbox-continuous` falls from 0.793 to 0.680 N m; the T-gantry's guide at 3.91 K instead of 4.31 K; the EXCT-30's X guide at 15.91 K instead of 23.70 K, its windings at 9.16 and 8.79 K instead of 9.33 and 8.90 K (`sim-cli verdicts` with `--set effects.part_heating=true`, and `--set effects.thermal_feedback=true` added, 27 December 2026, windings by `sim-cli analyze`; 8.87 and 8.51 K instead of 9.04 and 8.62 K on 26 November; 8.81 and 8.46 K instead of 8.98 and 8.56 K on 17 November; 6.62 and 6.08 K instead of 6.88 and 6.24 K before). A 0.5 A-rated winding (single axis) settles at 73.8 K, and the measured pass's copper loss is R (1 + 0.0039 · 73.8) I² = 1.026 W instead of the cold 0.797 W.

Tests: `a_winding_started_warm_loses_the_hand_calculated_copper_power_at_its_settled_rise`, `a_guide_started_warm_has_the_hand_calculated_friction_at_its_settled_rise`, `the_warm_start_converges_on_the_default_t_gantry_within_its_pass_limit` (belt_and_heat).

### Belt view

`belt_sections` names the belt sections, each with its pretension. Signals `<id>.tension` (N, the existing `belt.<i>.tension`) and `<id>.stretch` (m):

```text
stretch = geo − mat         the section's length less its unstretched belt; T = EA · stretch / mat (+ damping)
rigid model: stretch = geo − geo / (1 + P / EA) = geo · P / (EA + P), tension = P
```

At rest without a load every section has the pretension P and the stretch geo · P / (EA + P). Held against gravity the sections balance the weight: on the single axis T₂ − T₁ = m g sin(incline); on the T-gantry, whose Z axis hangs in the loop of section 2, 2 T₂ − T₁ − T₃ = m_z g and T₁ = T₃. The view draws tension (with the pretension as a dashed line) and stretch (mm) per section over the scopes' window, and a table of the newest sample with `ratings.belt_max_tension_n` and the share of it.

**Colour.** Each machine's `scene` colours the strips of a section by h = (T − P) / P, clamped to ±1, from the same tensions as the signals. The 3D view moves the belt's own colour towards red by h above 0 (red at T = 2 P) and towards blue below (blue at T = 0, slack). The view draws this scale as its legend.

### Effect comparison

`compare_effect(entry, cfg, effect)` copies the config twice, sets `effects.<effect>` true in one and false in the other, and runs each on a simulation of its own (two threads) through the configured cycle. As in `analyse_cycle`, the second pass is the one measured: every signal is kept once per millisecond, with the time counted from the start of that pass. `Comparison::difference(i)` is the peak of |on − off| and the RMS of on − off of signal i over the rows both runs have; where the effect changes the timing (corner blending, input shaping), the longer pass's rest is not compared. A config compared with itself differs in nothing (the simulation is deterministic).

At constant speed the difference of a friction effect is the friction force through the drive train: guide friction on against off changes the motor torque by r / i · (λ F_c + b v) / η on a motor that drives its gearbox (× η on one that is driven back); on the T-gantry each motor carries half (r / (2 i)), plus or minus the force the Z guide's bristles hold while Z stands still.

## Fit

Source: [`identify.rs`](../crates/sim-components/src/identify.rs), [`trace.rs`](../crates/sim-components/src/trace.rs).

**Replay.** The motor position setpoints of the trace become tool poses through the forward transformation and run as a trajectory. Each row is commanded one row earlier, because a run writes a row before it computes the step at that time. The simulator's own controller makes the speed and torque feedforward from the poses. The simulation starts from the trace's own state: at rest at p0 − v0 T / 2 (p0 the first row's setpoint pose, v0 its measured speed in tool units), it runs up along p0 − v0 T / 2 + v0 T (2.5 u⁴ − 3 u⁵ + u⁶), u = t / T, a smootherstep of the speed with zero acceleration at both ends, over T = max(0.25 s, 1.875 |v0| / (a_max / 4)) per axis, and reaches p0 at v0 one row before the first row; the rows are recorded from there. The run-up starts at the setpoint the machine has at rest there (its motors, a sag away from the tool) and takes that difference up along a smoothstep. A trace that starts at rest where the config's machine stands at rest (its drives' setpoints those of the first row to within one encoder count, as in a trace a run of the config wrote or a drive in whole counts) runs no run-up: the replay starts from that state, row 0 the machine at rest. Behind the last row two points carry the motion on with the last rows' speed and acceleration before it stops, unrecorded.

**Friction beyond the sliding level** (`identify::friction_details`, rows of `fit`). From an axis's force F, speed v and travel, with its rigid values m, b, c (Coulomb), k (constant): the force held at rest after the last motion, the mean of F − k over the last stretch whose 11-row mean speed is within 1 % of the top speed, after its first 0.1 s; the breakaway level, the mean of sign(v) (F − m a − b v − k) on the rows between 1 and 5 % of the top speed whose speed falls in size and keeps its sign across the window; the presliding stiffness, σ = c ln 2 / x0 with x0 the travel from the turning point at which sign(v_after) (F − m a − k) passes zero, the median over the reversals (Dahl's law above). Means with the standard error of n rows widened by (1 + ρ) / (1 − ρ) for their lag-one correlation ρ; the median with 1.25 times the reversals' spread over the root of their count. The same on the replay, as for the rigid values.

**Stage 1, rigid values.** Motor torques become axis forces through the machine's transformation (motor angle per axis travel; the same power on both sides), so the fit works per axis even where every motor moves every axis. Per axis, least squares of

```text
force = mass · acceleration + viscous · speed + coulomb · sign(speed) + constant
```

The acceleration is the second difference of the axis's travel (an encoder's position is far less noisy than the speed differentiated, and noise on a regressor pulls its value towards zero); force, speed and every column are smoothed alike by a triangle of half-width h (`identify::smoothing_span`, 40 ms where the trace allows), the same as the fit in the motors' coordinates. Rows slower than 5 % of the top speed, or whose window holds a reversal or a standstill (a speed below 1e-4 of the top), are left out. A payload picked or dropped during the trace (found as in the fit in the motors' coordinates) adds a column per step, the payload's force on the axis from the step on. The same estimate runs on the trace and on the config's own simulation of the trace's setpoints, on the rows both take and on the trace's columns; what the simple estimate gets wrong (gearbox losses that grow with torque, load-dependent friction) it gets wrong on both sides, so the difference is what the config is off by. Its standard errors are those of that difference: the noise's variance from the residual of (trace − replay), Σ (r_trace − r_replay)² / (N − m · per) · per, where per ≈ 1.5 h rows count as one measurement and each of the m values fitted takes per rows' worth of freedom; at least 0.001 of the trace's own residual, the floor a replay of the config's own run, without noise, would otherwise fall to. On the config's own trace with noise the bands cover it (standard deviation of (fitted − config) / error 0.88 to 1.15 over 80 seeds); on a machine that differs from the config the rigid model mixes the changes a little (on the single axis 1.5 kg more mass shows as 1.57 kg), which a second pass with the config corrected takes out. The same errors in the motors' coordinates.

**Stage 2, resonance.** In a sweep of motor torque to motor speed, the load resonating on the belt shows as a dip. Gain times frequency is level for a pure inertia; the dip's flanks are where that has twice the power of the lowest point. Frequency = geometric mean of the two flanks; damping ratio = (high − low) / (2 · frequency); frequency error = half the spacing of the sweep's points there. The config's sweep is run up to a factor of √2 beyond the measured range so that a dip near its end keeps both flanks. Which of the config's dips is the measured mode is told by how they move with the stiffness (`fit_sweep`): the config is swept again with `belt.stiffness_ea_n` raised by 1.1 (`STIFFNESS_PROBE`), and each dip matched to the probe's dip of the same mode (the nearest, within a factor 1.2) gives its exponent s in f ∝ k^s, s = ln(f_probe / f) / ln 1.1: 1/2 for a mode the belt carries alone, less for one it shares, 0 for one it does not carry. Each dip with s ≥ 1/4 is tried as the measured one: the stiffness that puts it on the measured frequency moves every dip by its own exponent, and the dip is taken whose moved dips meet the measured ones best (the sum of the log distances, each measured dip to the nearest moved one and each moved one inside the measured range to the nearest measured one; of equal sums the nearer). The factor is then found by sweeping the config at it: a secant on ln f over ln k from the config's own and the probe's dip, at most four more sweeps (`SECANT_STEPS`), each step's dip the one nearest where the secant puts it (within a factor 1.2), as a mode the belt shares does not move as sqrt(k) over a wide range. Its error is the measured frequency's, factor · (error / f) / s, with s the chord from the solution to the nearest swept point at least the probe's step away. With no dip of s ≥ 1/4, or no `belt.stiffness_ea_n` in the config, the nearest dip in frequency with the pure belt law, (measured / config frequency)².

## Pneumatic cylinder

Source: [`pneumatic.rs`](../crates/sim-components/src/pneumatic.rs). A machine file attaches one with a
`[[machine.cylinder]]` node ([machine-files.md](machine-files.md)). On a switching valve the cylinder is no tool axis: the
cycle commands its valve and waits for its end-position sensors (`[[cycle.segment]]` `valves` and `wait`, see
[config-reference.md](config-reference.md)). Its states follow the machine's: piston position x (0 retracted, s
extended) and speed v, and per chamber the air's mass m and internal energy U, then running totals for the balances.

**Chambers.** Cap side 1 (area A1 = π D²/4), rod side 2 (A2 = A1 − π d²/4), each a control volume of an ideal gas
(R = 287.058 J/(kg K), κ = 1.4, c_p = κ R/(κ − 1)):

```text
V1 = V01 + A1 x,  V2 = V02 + A2 (s − x),  p = (κ − 1) U / V,  T = p V / (m R)
dm/dt = ṁ,   dU/dt = c_p T_in ṁ + α A (T_wall − T) − p dV/dt
```

T_in is the port's temperature for air flowing in, the chamber's for air flowing out. **Thermal assumption:**
adiabatic with heat transfer to the wall, `heat_transfer_w_k` = α A per chamber. 0 is the adiabatic limit (a closed
chamber's air spring has the exponent κ); a heat transfer quick against the process (α A ≫ m c_v / t) is the
isothermal limit (exponent 1). Both limits are tested on the natural frequency. The wall and the supply are at
`ambient_temperature_k`. Past the piston seal air passes from the chamber of higher pressure to the other, ṁ = ρ0 C (p1 − p2) (`seal_leak_c_dm3_s_bar`, 0 for a tight seal), carrying c_p T of the chamber it leaves: the two chambers' mass and enthalpy change by equal and opposite amounts, so the gas's energy is the same before and after.

**Flow elements (ISO 6358).** Every flow path is a sonic conductance C (m³/(s Pa), ANR; the config gives l/(s bar))
and a critical pressure ratio b:

```text
ṁ = C p_up ρ0 sqrt(T0 / T_up) ψ(r),  r = p_down / p_up,  ρ0 = 1.185 kg/m³, T0 = 293.15 K (ANR, ISO 8778)
ψ = 1 for r ≤ b (choked),  ψ = sqrt(1 − ((r − b) / (1 − b))²) above
```

The last 0.5 % of r before 1 is a straight line through zero (the root's slope is infinite there, which no fixed step
integrates; a shortcut, see below). Elements in series combine to C = (Σ C_i⁻³)^(−1/3) and 1 − b = C² Σ (1 − b_i)/C_i²:
the cube rule for the choked flow, and b so that at small pressure drops (where the elliptic law is Δp ∝ ṁ² (1 − b)/C²)
the drops add up.

**Valve and paths.** A 5/2 valve (or 5/3 with a closed centre) switches `valve_switch_time_s` after its command
changes; extending, chamber 1 is on the supply (`supply_pressure_bar` gauge plus ambient) and chamber 2 on the exhaust
(ambient), retracting the other way. Air into a chamber passes valve and tube (the throttles' and cushions' check
valves open); air out of it passes valve, tube and its meter-out throttle (`throttle_extend_*` on the rod side's port,
`throttle_retract_*` on the cap side's). Within `cushion_length_m` of its end (effects.cylinder_cushion), the cushion
spear closes the main bore and the chamber exhausts through valve, tube and the cushion bleed alone, blended in over the
first millimetre.

**Piston.**

```text
(m + payload) dv/dt = p1 A1 − p2 A2 − p_atm (A1 − A2) − F_load − (m + payload) g sin(incline) − F_seal + F_stop
F_seal = (F_c + k_p p̄_g) (1 + (r_s − 1) exp(−(v/v_s)²)) tanh(v / v_ε) + b v      (effects.cylinder_friction)
```

p̄_g is the chambers' mean gauge pressure (`friction_coulomb_n_bar` per bar), r_s the breakaway ratio, v_s the Stribeck
speed, v_ε the smoothing; a Stribeck curve rather than the LuGre bristles of the guides, whose bristle stiffness would
add a stiff state for no gain at a cylinder's speeds. F_stop is `mech::HardStop` with the cylinder's own
`stop_stiffness_n_m` and `stop_damping_n_s_m` (the elastic bumpers), always on. The payload rides on the rod while the
gripper holds it (effects.payload).

**What it reports** (`cylinder.<id>.*`): position, speed, both pressures (absolute) and temperatures, the spool, the two
end sensors (on once the piston has been within `sensor_band_m` of the end for `sensor_delay_s`), the supply's flow and
the air drawn in normal litres (ANR), the air of the last double stroke (between two switches to extend), the
compressor's energy for it (`compressor_energy_kwh_m3`), the last stroke times out and back (from the spool switching
to within the sensor band), the speed and kinetic energy entering the cushion (at the end stop without a cushion), the
speed at the end stop, the bounce back from it and the settling time (until the piston last left the sensor band), and
the load factor. Checks: `cushion-energy` (the highest kinetic energy entering the cushion against
`rated_cushion_energy_j`) and `load-factor` (the force the cylinder works against, load and weight, over p_g A1
extending or p_g A2 retracting, the worse, against `load_factor_limit`, 0.7 by the usual rule).

**The ride** (`effects.cylinder_reaction`, `Ride` in [`pneumatic/servo.rs`](../crates/sim-components/src/pneumatic/servo.rs)).
The moved mass m is among the masses of the body that carries the cylinder. A cylinder along a linear axis that carries
it (leaning on it by an angle: by the cosine), or on a compliant base, feels the carrier's acceleration along its
stroke, −m A, and pushes the carrier back by its piston's change of speed against it, −m dv/dt. Both are taken as the
last base step had them, 62.5 µs late, so over a run each impulse is m times the change of speed exactly. The work goes
through the budget's row `power.cylinder_reaction`. By hand: a rod of 0.5 kg going 100 mm out along a free carriage of 11.147 kg in
all pushes it 4.486 mm back (`a_cylinder_along_its_carriage_pushes_it_back`). A compliant base takes the push along the whole
stroke, tilt included, also where no tool axis lies along it (`Machine::base_ride`): 2.5 kg at 0.3 m/s give the frame under a
Z cylinder 0.75 N s (`a_servo_pneumatic_axis_pushes_the_frame_that_carries_it`); the row holds that work only where the base is
in the budget (`effects.base_reaction`). On a rotary axis, or on one that takes no force at its
tool, a cylinder is refused.

**Energy.** The cylinder is an open system: `Machine::energy` and the energy view leave it out. Its own balance: the
change of U1 + U2 + ½ m v² + (m g sin + F_load + p_atm (A1 − A2)) x + the stops' springs equals the enthalpy from the
supply less that to the exhaust, plus the heat from the wall, less the seals' and the stops' dampers' work, each
integrated as a state.

**Step.** The model is stiff where a chamber is small: the flow law's straight end, the air spring of the dead volume,
the stops, the seal's smoothing and the heat transfer each give a rate; a cylinder whose largest rate times the
integrator's sub-step (`sim.dt_s / sim.substeps`) exceeds 2 is refused with `error-cylinder-unstable`, naming the rate
and the largest sub-step that would do (RK4 is stable to 2.8). Not modelled: a switching valve's spool travel (it switches at once after its delay), tube dynamics (a tube is a flow
element; its volume belongs in the dead volumes), a cylinder on a rotary axis.

## Servo pneumatics

Source: [`pneumatic/servo.rs`](../crates/sim-components/src/pneumatic/servo.rs). A proportional valve in place of the
switching one, and with `tool_axis = true` in the node a position loop on it that makes the cylinder an axis of the
tool: it follows the cycle's, a path's or a program's setpoint together with the servo axes, at any place of its stroke.

**The valve** (`valve = "proportional"`), a 5/3 spool with four metering edges. Its place y (−1 to 1 of its travel)
follows the command u, which first passes a play as wide as `valve_hysteresis`, as a second order:

```text
y'' = ω² (u − y) − 2 ζ ω y',   ω = 2π f / sqrt(1 − 2ζ² + sqrt(1 + (1 − 2ζ²)²)),   f the −3 dB frequency
o(y) = (y − l) / (1 − l), held to 0 … 1,   l = valve_overlap
```

Supply to cap side and rod side to exhaust open by o(y), the two other edges by o(−y); an edge's conductance is o C, in
series with the tube and, on the way out, the throttle or the cushion's bleed. With an underlap (l below 0) all four edges
are open by |l| / (1 + |l|) at the centre and air runs straight through. By hand at 95 Hz and ζ = 0.7: ω = 590.96 1/s; an
edge half open, C 1.65 in series with a tube of 3.0: 0.8194 l/(s bar)
(`a_proportional_valve_meters_by_its_spool_s_place`).

**The loop** samples the piston's place and both chambers' pressures every `control_cycle_s`; what it works out acts a
cycle later. On its air springs the piston has the frequency

```text
ω0² = κ (p1 A1² / V1 + p2 A2² / V2) / m
```

31.4 Hz for 0.5 kg in mid-stroke of a DSBC-32-100, 14 Hz for 2.5 kg, with next to no damping. The loop asks for the jerk

```text
j = j_set + k2 (a_set − a) + k1 (v_set − v) + k0 (x_set − x)
k0 = ωc ω0²,  k1 = ω0² + 2 ζc ω0 ωc,  k2 = 2 ζc ω0 + ωc,   ωc = 2π loop_frequency_hz,  ζc = loop_damping
```

which puts the poles at (s + ωc)(s² + 2 ζc ω0 s + ω0²): it leaves the piston its frequency and gives it damping. It then
opens the valve by what gives that jerk at the pressures and the place measured, so the gains follow the stroke. a is
the pressure force over the mass (the pressure-difference feedback), less its mean over 5/ωc, as a steady friction force
is no acceleration. Within `standstill_window_m` of a setpoint at rest the valve stays at its centre, so that friction
does not make it hunt.

**Checks.** `cylinder-following` (the largest distance from the setpoint), `cylinder-accuracy` (the largest once the setpoint has
rested for `settle_time_s`), `cylinder-valve` (the largest opening the loop asked for) and `cylinder-stability`: the peak of
|1 / (1 + L)| over frequency and stroke, L the open loop cut at the valve's command, with the valve's lag, the filters, the
cycle's delay and hold (1.5 cycles) in it. A peak of 2 leaves at least 6 dB of gain margin and 29° of phase margin; a
loop whose Nyquist curve encircles −1 is unstable and reported as 1000. The signals `gain_margin` and
`phase_margin` are the worst over the stroke. On `machines/servo-pneumatic-axis.toml`: 3.1 mm of 10, 0.35 mm of 0.5, 0.16 of 0.9
and 1.75 of 2. Asked for a damping of 1.5 the valve is too slow, the check says 1000 and the simulated piston follows
5.5 mm behind and rests 0.78 mm off, outside the 0.5 mm (`a_servo_pneumatic_axis_follows_its_setpoint_and_its_margins_tell_when_it_cannot`).

Not modelled: flow forces on the spool, a drift of the valve's zero, the pressure sensors' noise and the tubes' delay
(at 0.5 m about 1.5 ms).

## Hydraulic cylinder

Source: [`pneumatic/oil.rs`](../crates/sim-components/src/pneumatic/oil.rs). A `[[machine.cylinder]]` whose table has
`medium = "oil"`: piston, seals, stops, ride, proportional valve spool and position loop are those of the two sections above;
the chambers hold oil with a share a of entrained air, and the supply is a power unit of its own.

```text
v(p) = (1 − a)(1 − (p − pa)/E0) + a (pa/p)^(1/n)
E(p) = v / ((1 − a)/E0 + a (pa/p)^(1/n) / (n p))
dp/dt = E/V (q v(p) − dV/dt)
ω0² = (E1 A1²/V1 + E2 A2²/V2) / m
q = o Q_N Δp / (sqrt(Δp_N) (Δp² + p_l²)^(1/4))
(V_g/(n p_s) + V_o/E) dp_s/dt = v (q_pump − q_relief − q_valve),   V_g = V_a (p_0/p_s)^(1/n)
```

**The oil.** v is what a volume of 1 at the ambient pressure pa takes at p, E its bulk modulus, a sum of the liquid's give
(`bulk_modulus_pa` = E0) and the bubbles' (`entrained_air_share`, `gas_exponent`; `effects.cylinder_entrained_air`). None of
the air dissolves, the soft side. By hand at 50 bar with 0.5 % of air: 1.490 GPa of 1.6
(`air_in_the_oil_softens_it_by_the_hand_calculated_amount`). Below 0.05 bar E stays what it is there: the bubbles fill what
the piston leaves empty (cavitation).

**The piston on its oil** rings at ω0; with equal areas in mid-stroke that is sqrt(4 E A²/(V m)), V both chambers together:
120.5 Hz for 50 kg on a 40 mm bore with 0.35 l (`the_piston_rings_at_the_hydraulic_natural_frequency`). The position loop is
that of "Servo pneumatics", with this ω0 and, per share of the valve's opening, the oil's gain.

**The valve.** Each edge follows the square root of its drop from the data sheet's nominal flow (`valve_flow_l_min` at
`valve_flow_drop_bar` per edge), laminar below `valve_laminar_bar`. The rod side's edges have the share `valve_rod_share` of
it: on equal edges a cylinder of 2:1 lets a hanging load suck its cap side empty. A fully open valve moves the piston at
k sqrt((p_s A1 − F)/(A1³ + A2³/s²)) (`a_loaded_piston_runs_at_the_hand_calculated_speed`). A little underlap is the spool's
leakage; `seal_leak_l_min_bar` a laminar leak past the piston.

**The supply** (`effects.cylinder_supply_dynamics`; off, it stands at its set pressure): a pressure-compensated pump gives
its full flow up to `supply_pressure_bar` and none `pump_band_bar` above it, `pump_lag_s` late; the accumulator's gas is
polytropic; the relief valve opens in proportion to the pressure above `relief_pressure_bar`.

**Energy.** Oil of the flow q carries q (w + p v), w its elastic energy; every throttling turns the difference into heat. The
pump's work is the change of what chambers, accumulator and piston have stored, the heat and the seals' and stops' work, to
1e-6 over a stroke out and back with the relief valve open (`the_pump_s_work_is_stored_throttled_or_rubbed_away`).

**Checks** beside the position loop's four and `load-factor`: `cylinder-pressure` (the higher chamber pressure against
`rated_pressure_bar`), `cylinder-speed` (against the seals' `rated_speed_m_s`), `cylinder-supply` (how far the supply dips
below its set pressure), `cylinder-suction` (how far a chamber falls below ambient pressure, where air leaves the oil) and
`cylinder-buckling` (the rod's force over Euler's load π² E I/l², l `buckling_length_m`). On `machines/hydraulic-axis.toml`:
91.8 of 161 bar, 0.33 of 1 m/s, no dip, no suction; ω0 27 to 36 Hz, sensitivity peak 1.34, 0.28 mm behind, 0.14 mm at rest.

Not modelled: the oil's temperature and viscosity, pressure waves in the lines (their volume belongs in the dead volumes),
flow forces on the spool, a tank under pressure.

## Known shortcuts

Every place where the code carries a `shortcut:` comment (`git grep -n "shortcut:" -- crates catalog/tools tools`, 38 on 27 December 2026), in the Rust crates, the Python package, and three Python tools outside the simulator (marked *tool*).

| Where | Shortcut | When to upgrade |
| --- | --- | --- |
| [`sim-components/src/pneumatic.rs`](../crates/sim-components/src/pneumatic.rs), module | The ISO 6358 flow law's last 0.5 % of pressure ratio before 1 is a straight line through zero (`LINEAR`), not the root. | ISO 6358-3's laminar region, if a test against measured data needs the last 0.5 % of a pressure |
| [`sim-components/src/mech.rs`](../crates/sim-components/src/mech.rs), `Lugre::eval` | Bristles that would settle faster than `BRISTLE_RATE_MAX` settle at that rate, their force scaled so that sliding still takes the level | Step the friction state implicitly, if what bristles do within 10 µs ever matters |
| [`sim-components/src/mech.rs`](../crates/sim-components/src/mech.rs), `Buffer` | A shock absorber is a linear damper with a spring; a self-compensating one's force stays nearer to constant, the linear one's peak is up to twice as high for the same energy | With the maker's force over the stroke |
| [`sim-components/src/path/by_motors.rs`](../crates/sim-components/src/path/by_motors.rs), `smoothed` | The speed curve's sweeps stop at a change of 1e-7 of its highest or after `CURVE_SWEEPS`; a sharp dip converges by about 1 % a sweep | Solve the bends directly (a parabola around each dip) if a machine's dips need more |
| [`sim-components/src/path/by_motors.rs`](../crates/sim-components/src/path/by_motors.rs), `TIMED_BOTH_WAYS` | A stretch of more than 100 pieces between two stops is timed as a chain only, for the time the planning takes; one of rounded corners with short lines between them can be up to a fifth quicker piece by piece | Split chains at their slowest places if long programs of rounded corners need it |
| [`sim-components/src/path/by_motors.rs`](../crates/sim-components/src/path/by_motors.rs), `CHAIN_STEPS_MOST` | A stretch of more than 2.5 million profile cycles between two stops (42 minutes at 1 ms) is timed piece by piece, each ramping from no acceleration to none | Steps that grow where the speed is constant, if programs run longer without a stop |
| [`sim-components/src/path/pieces.rs`](../crates/sim-components/src/path/pieces.rs), `CORNER_TRIES` | On paths of more than 100 pieces fewer corner tolerances below the given one are tried, above 800 none, so a larger tolerance can be slightly slower there | Trying each stretch between two stops on its own, if long programs need it |
| [`sim-components/src/analysis/tally.rs`](../crates/sim-components/src/analysis/tally.rs), `repeating_peak` | Where the drive's overload image tripped in the pass, the drive lowered its current and the image is no longer linear in its start; the peak is that of the pass as it ran, corrected as if it were (it is at or above the trip anyway) | — (the verdict fails either way) |
| [`sim-components/src/analysis/life.rs`](../crates/sim-components/src/analysis/life.rs), `life_modification_factor` | κ below 0.1, where ISO 281 gives no factor, is taken as 0.1 (a_ISO 0.1); above 4 as 4, as the standard says | If a machine runs its bearings that slowly with that thin a lubricant |
| [`sim-components/src/chain.rs`](../crates/sim-components/src/chain.rs), `add_balance` | A balancer spring's own rate is not in the held modes (`coupled_modes`): some N/mm beside a drive's N/µm | — |
| [`sim-core/src/balance.rs`](../crates/sim-core/src/balance.rs), `with_weights` | No frame momentum from here where a counterweight rides along or sits on a lever: only the machine knows where that is in space | — |
| [`sim-components/src/gripper.rs`](../crates/sim-components/src/gripper.rs), module | The product that may tip has no moment of inertia of its own | Add it when tall parts are turned fast |
| [`sim-components/src/liquid.rs`](../crates/sim-components/src/liquid.rs), `Watch` | What the liquid felt is kept every millisecond, 32 bytes each | Thin it when paths of hours carry liquid |
| [`sim-components/src/line.rs`](../crates/sim-components/src/line.rs), the full simulation's step | Neighbouring machines are looked at every 5 ms, some millimetres apart at the speeds of these machines | Every millisecond where a contact has to be timed |
| [`sim-components/src/route.rs`](../crates/sim-components/src/route.rs), the router | An axis of no range is divided by 1e-12, not 0; it cannot move, so the unit cube is flat there | — |
| [`sim-components/src/dxf.rs`](../crates/sim-components/src/dxf.rs), `MOST_EDGES` | Joining and ordering compare every edge with every other, a second at 20,000 edges, the most that is taken | A grid of the ends |
| [`sim-components/src/catalog.rs`](../crates/sim-components/src/catalog.rs), `motor_data` | A maker that prints no standstill values (Yaskawa, Mitsubishi) has its rated ones stand for them, one that prints no rated torque (SEW CMP) its standstill one: a few per cent too much at speed | With the makers' rated data |
| [`sim-components/src/catalog.rs`](../crates/sim-components/src/catalog.rs), `apply_drive` | The makers publish no base-load current; the S210's share of the rated current stands in | With published base-load currents |
| [`sim-components/src/catalog.rs`](../crates/sim-components/src/catalog.rs), `motor_config` | Per-motor parts keep the shared `[drive]`'s cycle times, noise seed and DC link | If drives of one machine need different cycles |
| [`sim-components/src/catalog/mechanics.rs`](../crates/sim-components/src/catalog/mechanics.rs), `fitting` | A flange is taken to have an adapter plate, and the shaft's length is not checked | With the makers' motor-specific adapter lists (their configurators) |
| [`sim-components/src/charts.rs`](../crates/sim-components/src/charts.rs), `torque_speed` | No S3 line in the torque-speed chart: no catalogue the simulator reads gives S3 data | With that data |
| [`sim-components/src/drive.rs`](../crates/sim-components/src/drive.rs), `flux` | The rotor has no temperature of its own | Give it a node if magnet heating by eddy currents matters |
| [`sim-components/src/report.rs`](../crates/sim-components/src/report.rs), `width` | Bold text is taken as 6 % wider; the bold metrics are not in the table | If a bold column ever needs to fit exactly |
| [`machine-t-gantry/src/lib.rs`](../crates/machine-t-gantry/src/lib.rs), the sections' forces | In a torn belt section the belt's mass still moves with the pulleys and the carriage as before | — |
| [`machine-joint-kit/src/arm.rs`](../crates/machine-joint-kit/src/arm.rs), `dynamics` | Without the payload the swing's joints carry a unit inertia of their own, apart from the arm, so that they stay solvable | Drop them when the payload goes and add them back when it comes |
| [`machine-joint-kit/src/planar.rs`](../crates/machine-joint-kit/src/planar.rs), the tilt at which an edge lands | A planar motor's mover lands at the same tilt at every height, that at the highest gap | A contact of the four corners, if a mover's landing is to be simulated |
| [`machine-joint-kit/src/conveyor.rs`](../crates/machine-joint-kit/src/conveyor.rs), a belt conveyor's drum near slipping | The drum passes on at most 0.999 of its limit, as a step takes the creep of its start | An implicit step, if a thousandth of the grip ever matters |
| [`sim-netlist/src/lib.rs`](../crates/sim-netlist/src/lib.rs), `no_suite_configs` | A machine file brings no loss-free configs for the standard suite; the tests build their own | — |
| [`sim-netlist/src/lib.rs`](../crates/sim-netlist/src/lib.rs), `Cache` | Every distinct machine-file text stays for the life of the process, about the file's size per edit and reopening in the app | When a session of hundreds of edits shows it |
| [`sim-netlist/src/machine.rs`](../crates/sim-netlist/src/machine.rs), `ConfigMachine::new` | An axis without a guide fades its cable chain's drag out below 1 cm/s | Give the axis a guide to set the speed |
| [`sim-app/src/schematic.rs`](../crates/sim-app/src/schematic.rs), a test | The new nodes of kinds that no file in `machines/` has (`linear_motor`, `worm`) are not tried | Once a machine file has one |
| [`sim-app/src/ui.rs`](../crates/sim-app/src/ui.rs), `usage` | `dc-link-energy` is named, as a verdict does not say how it judges; at its limit the chopper holds the voltage, so a share there says only that the resistor took over | When verdicts carry how they judge |
| [`sim-app/src/ui.rs`](../crates/sim-app/src/ui.rs), `concerns` | Load colours rely on the scene's part ids and on the k-th "motor", "gearbox", "pulley" being motor k's | The machine naming the parts each check concerns |
| [`sim-app/src/ui.rs`](../crates/sim-app/src/ui.rs), `inspector` | A label is near its part within 0.2 m of the part's middle | Labels naming their part, when a machine puts them further away |
| [`sim-py/src/lib.rs`](../crates/sim-py/src/lib.rs), `PySim` | A step holds Python's GIL (a cycle is short) | Release it, if long steps from several threads are wanted |
| [`sim-py/python/kinematics_sim/mcp.py`](../crates/sim-py/python/kinematics_sim/mcp.py), `LIMITS` | A summary of a section of `docs/overview.md`, kept by hand (the wheel cannot carry `docs/`) | Update it with that section |
| *tool* [`catalog/tools/cataloglib/pdfvec.py`](../catalog/tools/cataloglib/pdfvec.py), module | Reads unencrypted PDFs with flate and object streams only, no images, no font decoding | A PDF library, if a document needs more |
| *tool* [`tools/cad/onshape_mass.py`](../tools/cad/onshape_mass.py), module | The URL path is untested (no keys), and whether Onshape's inertia tensor is about the centroid or the origin is open (`--inertia-about`) | Verify both against a box once keys exist |
| *tool* [`tools/validation_dashboard.py`](../tools/validation_dashboard.py), `outcomes` | A test name defined in two crates gets both crates' outcomes together | — (the source links tell them apart) |

## Other simplifications

Not marked as shortcuts in the code, but worth knowing. Most are stated in the sections above.

| Area | Simplification |
| --- | --- |
| Motor | One equivalent winding; with `effects.field_weakening` (on in the shipped configs) the q axis of a d-q model. No phases, PWM or inverter dead time; the speed losses (`effects.iron_loss`) heat the motor by the rated data's thermal split and drag the shaft by the printed rated torque's gap, one exponent over speed for both. The field-weakening d current takes the unsaturated back-EMF (a voltage reserve of up to the saturation's share). The stepper and the induction motor are models of their own |
| Drive | Delays are whole cycles; the fieldbus jitter is whole profile cycles, evenly spread, frame by frame independent. The same settings for every drive. The filters are generic, not a vendor's |
| Loop margins | A rising crossing of the negative real axis beyond −1 that no falling one undoes (an unstable open loop) is not counted; the servo loops' open loops are stable |
| Thermal | One thermal mass per winding, gearbox and guide (`effects.part_heating`); no belt temperature (the belt is at ambient). With `effects.thermal_feedback` guide friction and gearbox losses follow the temperatures (one viscosity law for all lubricants); without it `effects.temperature` is two factors set by hand |
| DC link | One per drive, or one for all with the sum of their capacitances; feedback into the line only through an ideal line module of one efficiency (`effects.regenerative_supply`); the braking resistor warms with `effects.braking_resistor_heating` (on in the shipped files); no Line Module capacitance or busbar resistance; the bleeder draws only while the drives are disabled |
| Belt | Mass lumped on the pulleys, or summed run by run where the runs move over ground otherwise (T-gantry, the coupled-belt and portal machine files). Sideways span vibration as first-mode frequencies only, no amplitude (`effects.belt_span_vibration`); tooth jump with a quasi-static climb-out law and the belt sliding over a sinusoidal ridge (`effects.belt_tooth_jump`); no wear |
| Friction | Guide loads from the commanded acceleration of a loss-free rigid machine, not from the true one. Moments on a guide block only on the linear delta, whose rod joints may stand off the guide's centre (`geometry.rod_joint_along_m` and the like) |
| Gearbox | One teeth's efficiency (with `effects.gearbox_drag` the efficiency falls at part load and with speed and the cold; with `effects.gearbox_mesh_friction` its loss is a mesh friction that sticks, in the elastic models only); the friction's bound in proportion to the torque the spring passes, not to the mean of input and output; constant stiffness unless `effects.gearbox_stiffness_curve`; hard dead zone |
| Frame | One mode, in X only |
| Z axis | Rigid body leaning on a compliant guide, in X only |
| Stop | Categories 0, 1 and 2 ([Stops](#stops)); category 2 brakes along the direction of motion, not along a curved path, and without a jerk limit; the OFF3 ramp is a time from the rated speed; no safe torque monitoring beyond the SS1 timer |
| Brakes | A spring up to the brake torque, then slipping with it; no wear. Engagement and release delays one for all brakes of a machine (`effects.brake_delay`); during the release delay the drive holds against the brake (a drive's brake control would wait for it). In the rigid model the spring holds the whole machine with the damping meant for the rotor |
| Cycle | The payload's mass switches as a step on arrival or, with `effects.gripper_time`, rises and falls linearly over the gripper's time (the crane's sling and the joint arm's swing still as a step when it is done), not by the jaws' or the support's own stiffness; the gripper's times are fixed or a first-order vacuum build-up; the gripper's motion and give are `effects.gripper_dynamics` (on only in `machines/gripper-portal.toml`). The vacuum cup's hold is judged with its axis vertical and its vacuum at the switch level. A swinging payload only on the joint machines (`effects.payload_swing`) |
| Feedforward | Rigid model with inertia and gravity, loss-free: the gearbox's efficiency on them is the friction feedforward's, or stays in the integrator with it off. The friction feedforward (a recorded characteristic, or the machine's own friction along the plan) is on where the tool follows better, off elsewhere ([validation](validation.md#friction-feedforward-in-the-shipped-configs)) |

## Weight balancers

`effects.balancer` with `[[balancer]]` (`sim_core::balance`). Each has a travel c that follows its axis q, the energy ∫F dc and the
force −F dc/dq on the axis:

| | c(q) | F(c) | carried by the drive too |
| --- | --- | --- | --- |
| Counterweight on a rope | −i q, its height against the axis | m g | m i² |
| Counterweight on a lever l | l sin(q − q₀) | m g | m l² |
| Gas spring | the way it is pushed in | F₁ (1 + (x − 1) c / s) (T / 293.15 K) | – |
| Spring | the way it is drawn out | F₀ + k c | – |

On a turning joint a gas spring or spring stands between two points at a and b from the joint, L² = a² + b² − 2 a b cos(q − q₀).
Friction F_f tanh(ċ / 0.01 m/s) dc/dq is the loss row `power.balancer`. A counterweight that rides on another axis adds its mass to
what that axis carries, and couples to a beam under it: the beam moves the slide by m_z and the counterweight by −i m. In the
momentum the counterweight moves down by i per metre of the axis. By hand: 10 kg lifted, 8 kg against it, 1:1, 5 m/s²:
2 · 9.80665 + 18 · 5 = 109.6 N instead of 148.1 N. A gas spring of 80 N, progression 1.3, over 0.2 m takes in 18.4 J.

Left out: the springs' own mass, the rope's stretch and mass, a gas spring's end damping and the slow loss of its gas. A spring's
rate is not in the modes the drives' tuning uses: some N/mm beside a drive's N/µm. On a compliant base a joint machine takes only
a counterweight that hangs straight beside it. The faults `balancer/lost` and `balancer/weak` leave the drive with the weight.

## Shaft attachments

Each `[[coupling]]` is a mass m on the motor's shaft through a spring k and a damper c at the radius r: m x'' = F - (what
acts on it), F = k (r φ - x) + c (r φ' - x'), and the shaft takes -F r. Its own frequency with the rotor held is
√(k / m) / 2π, on a rotor of inertia J √(k (1 / m + r² / J)) / 2π, and where it follows the shaft it adds m r².

The bristles, the generator's current and the grip only relax towards where they settle; they are integrated by their
exponential, exact for a constant rate. For the rest a bound on the fastest rate, λ = (C + √(C² + 4 K)) / 2 with K and C
the sums of every spring and damper over the masses it moves, cuts the step so that λ h ≤ 0.5. Beyond 256 parts the run
is refused.

Each attachment keeps a ledger: work of the shaft + energy given from outside = energy handed on + losses + energy
stored. A run in which it gains more than 5 % of what went through it, and 10 mJ, is an error. The two thermal nodes
take every loss: C₁ T₁' = Σ P - G (T₁ - T₂), C₂ T₂' = G (T₁ - T₂) - H (T₂ - T_a). With `effects.thermal_warm_start` the
measured pass starts where they repeat: a pass takes the rises r to Φ r + g, Φ = exp(A t), so r = (I - Φ)⁻¹ g.
Left out: the elastic energy a stiffness changing with temperature takes or gives.

Wear depth (Archard): h' = K |F| (s |v| + |Δv|) / (H A), v the speed at which the flanks roll, s `specific_sliding`, Δv the
rate at which the mesh gives (fretting). Damage index (Miner): D' = (|F| / F_ref)^e |v| / (p N), one load per pitch p.
`attachment-wear` and `attachment-damage` are the measured pass's mean rate times `ratings.required_life_h` against
`max_wear_m` and `max_damage`; of several attachments on a motor the one nearest its limit. The wear widens the mesh's
gap within a run, not over the projected life.

## Stands and beams of profiles

`[stand]` (`stand.rs`): every member an Euler-Bernoulli beam in space, cut in two; its bending written by the end turns against the
chord, with the flexibility L / (6 E I) [[2, −1], [−1, 2]] + diag(1/k₁, 1/k₂) of beam and corners. The structure is reduced to the
machine's six coordinates by its static shapes (Guyan) and becomes the base's stiffness and mass; its damping has the ratio
`stand.damping_ratio` in every mode. Exact for loads through the machine, the lowest frequency a little high. The stress is
N/A + M/W at the ends and middles, the stand's own weight included. Shear makes a member softer by 12 E I / (G A_v L²) (Timoshenko),
A_v = A h / (b + h) for the web of a tube. Buckling: [strength](#strength).

The gantry's beam: deflection the quasi-static sag plus the mode, stress M/W of the moving load at the carriage plus the beam's own
weight.

## Strength

Source: [`strength.rs`](../crates/sim-components/src/strength.rs), for the stand [`stand.rs`](../crates/sim-components/src/stand.rs)

`[strength]` puts signals on struts, welds and bolts. They are read once a millisecond over the cycle, as for every rating check; a
swing faster than that is not in the spectrum. Each check is a share of what the part bears, at most 1.

| Part | Formula | From |
| --- | --- | --- |
| Strut, relative slenderness λ = √(A Re / N_cr), N_cr = π² E I / (K L)² | F_k = χ A Re, χ = 1 / (Φ + √(Φ² − λ²)) ≤ 1, Φ = (1 + α (λ − λ₀) + λ²) / 2; share F S / F_k. Steel: λ₀ = 0.2, α 0.13 / 0.21 / 0.34 / 0.49 / 0.76 for curve a0 / a / b / c / d. Aluminium: class A α = 0.20, λ₀ = 0.1, class B 0.32, 0 | EN 1993-1-1:2005, 6.3.1.2, tables 6.1 and 6.2; EN 1999-1-1:2007, 6.3.1.2, table 6.6 |
| Fatigue: ranges | rainflow of the repeating cycle, begun at its highest point | ASTM E1049-85, 5.4.5 |
| Fatigue: cycles endured | Δσ_C / γ_Mf at 2·10⁶; normal stress slope 3 to 5·10⁶, 5 to 10⁸, none beyond; shear slope 5 to 10⁸ | EN 1993-1-9:2005, 7.1 |
| Fatigue: aluminium | the same with the category's own slopes: m1 to 5·10⁶, m2 to 10⁸, none beyond | EN 1999-1-3:2007, 6.2 |
| Fatigue: sum | D = Σ n / N, normal and shear added | Palmgren and Miner; EN 1993-1-9, 8(3) |
| Bolt preload | F_M = 0.9 R_p A_s / √(1 + 3 (3/2 d₂/d_s (P/(π d₂) + 1.155 µ_G))²), least F_M / α_A − F_Z | VDI 2230 part 1 |
| Bolt stress | √(σ_z² + 3 (0.5 τ)²) / R_p, σ_z = (F_M + Φ F_A) / A_s | VDI 2230 part 1 |
| Joint opens | (1 − Φ) F_A / F_V,min | VDI 2230 part 1 |
| Joint slips | F_Q S / (q µ_T (F_V,min − (1 − Φ) F_A)) | VDI 2230 part 1 |
| Bolt fatigue | Φ ΔF_A / (2 A_s) against 0.85 (150 / d + 45) N/mm², rolled before heat treatment | VDI 2230 part 1 |
| Stand buckles | the least factor a on the members' highest compressions at which K − a K_G is singular (geometric stiffness, two elements a member) | textbook |
| Member gives way sideways | M_cr = π / L √(E I_side G I_t) against its highest bending | textbook, equal end moments |

- `curve = "iiw"` goes on with the slope 3 (shear 5) without a knee. The IIW recommendations put theirs at 10⁷ cycles (10⁸ for shear) and go
  on with another slope; what that is for loads of changing height could not be checked in a public source, so the program stays on the
  safe side of it.
- Mean stress is not credited: a range counts the same in compression, as in EN 1993-1-9 for welds as they come from welding.
- A strut's bow and its residual stresses are in χ. The stand's buckling (`stand-buckling`) is the straight frame's elastic load: what its
  members' bows and a leaning stand take away has to be in the factor you ask for (`ratings.stand_min_buckling_factor`).
- A wall so thin that it buckles by itself (class 4 sections), a strut's weld and its softened zone (aluminium loses up to half its strength
  there) are not in χ.
- Not judged: the bolt's bending and an eccentric clamp, the pressure under its head, the thread's engagement (`load_factor` is given and
  not worked out), plates that buckle, the throat of a fillet weld beyond the nominal stress you enter, notch and hot-spot stresses.
  Members' highest compressions are taken together even where they come at different moments, which is on the safe side.
- **It is a layout check and no certificate**: the formulas are those of the standards named, checked against the published examples listed in
  [validation](validation.md); the standards themselves have more conditions than are asked here. EN 1993-1-9 is meant in its edition of 2005; the edition of 2025 was
  not available.

## The gripper as a moving body

Source: [`grasp.rs`](../crates/sim-components/src/grasp.rs). With `effects.gripper_dynamics` (and `effects.gripper_time`)
the gripper of `[gripper]` moves and builds up its force, the part swings on the give of the fingers or cups, slips where
friction does not hold it, and pushes the machine back. Shipped on `machines/gripper-portal.toml`.

**The force of the grip** N(t).

- Vacuum cups of area A on a volume V: an ejector whose flow falls in a straight line from Q to nothing at its end vacuum
  p_v, against a leak past the lips that is Q_l at p_v: V dp/dt = Q (p_v − p) − Q_l p; vented, V dp/dt = −Q_vent p; N = A p. The
  vacuum ends at p_v Q / (Q + Q_l) with the time constant V / (Q + Q_l).
- Jaws, each a mass, run from their open end stop onto the part. The finger's and the part's give makes the force,
  N = k s + c s', never a pull. `jaw_drive = "pneumatic"`: a piston between two chambers that fill and vent through the valve's
  C and b (ISO 6358) at the ambient temperature. `"electric"`: a drive that runs the jaws at a speed and pushes with a
  highest force. Dry friction acts against both.

The grip is made at `holding_pressure_pa` or `grip_force_n`, and the move starts; the force goes on rising. It is let go at
`release_pressure_pa`, or when the jaws are `jaw_clearance_m` off the part. A run of this same model at the start gives the
cycle's gripping times; `close_s` and `open_s` are not read.

**The part** (mass m, inertia I, centre c below the grip) hangs on a spring with a damper in every direction: sideways
along x and y, along z, tilting about x and y, turning about z. With u the shift of the grip along x, φ the tilt, f the
force per kg that the part asks for (acceleration, turning, weight) and α the tool's turn:

```text
m (u'' − c φ'') = −m f_x − S,   I φ'' = −I α − k_t φ − c_t φ' − c S − m f_z c φ,   S = k (u − u0) + c_u (u − u0)'
```

u0 is where the grip sticks. It slips (Coulomb) where the force across the grip passes

| | sideways | along z | about z |
| --- | --- | --- | --- |
| Cups | μ (N − pull along z) | comes off where the pull passes N | 2/3 μ (N − pull) r |
| Jaws, closing along the tool's x | y with z: 2 μ N; x: N, where the fingers give way | with y | 4/3 μ N r |

r = `lever_m`. A part that comes off or has slipped `lose_slip_m` is lost: the machine goes on without it until it grips
the next. While the grip is made or let go, what the part stands on carries the rest of it and holds it.

**The machine** has the payload as a mass that is fixed to it. To that the grip adds S + m f_x along x, and likewise in the
other directions, as a force and a moment on the tool. The force is worked out for the middle of the coming step, from the
acceleration as it changes, and held over it; its work is in the budget's row of the payload. By hand: a carriage of 6.385 kg and a part of
2 kg on 1e5 N/m swing against each other in 24.52 ms (`a_free_carriage_and_its_part_swing_against_each_other`).

**Checks.** `part-slip`: the most the part slipped in the grip, against `ratings.part_slip_tolerance_m` (1000: lost).
`part-placed`: how far its centre stood off its place in the grip as it was let go, from slipping and swinging, against
`ratings.part_place_tolerance_m`. Signals `gripper.force`, `gripper.vacuum`, `gripper.jaw`, `gripper.part_shift`,
`gripper.part_sag`, `gripper.part_slip`. On a belt (`[conveyor]`) the gripper closes for `grip_s`: too short a time shows as a
lost part.

Left out: the part's own give, the shift of its weight across the grip in the tool's moment (m g u), jaws that close
unevenly, jaws that run on into the gap a lost part leaves, and the energy that moves the gripper (compressed air, its drive).

## A tool changer

Source: [`tool_changer.rs`](../crates/sim-components/src/tool_changer.rs). With `[tool_changer]` the payload of the plant and of the
feedforward is what hangs on the coupling: the tool and the part it holds, as one body. With m_i, r_i and J_i the mass, the centre
from the coupling's middle and the inertia about that centre of each:

```text
m = sum m_i,   r = sum m_i r_i / m,   J = sum (J_i + m_i (|d_i|² E − d_i d_iᵀ)),   d_i = r_i − r
```

These go into the machine's own payload values. A machine that has one value for the inertia, about the turning axis, gets it about
that axis; one that has three gets no products of inertia. While the changer couples, the tool comes on evenly in twentieths, as
the part does while the gripper acts.

**What the coupling holds**, in the tool's own frame, with a the acceleration of its middle, g upwards, ω and α the tool's turning speed and
acceleration:

```text
F = m (a + g + α × r + ω × (ω × r)),   M = r × F + J α + ω × (J ω)
```

`tool-coupling-force` and `tool-coupling-moment` judge the largest |F| and |M| of the cycle against `max_force_n` and
`max_moment_nm`. The acceleration is that of the simulated tool. A maker who rates bending and torsion apart is not
followed: |M| against the smaller of the two is on the safe side. By hand: 5 kg at 10 m/s² across and 1 g are 70.0 N
(`a_tool_taken_in_the_cycle_weighs_and_costs_time`).

Left out: the play of the coupling, the shock of coupling, and its air and power lines.

## A product that tips or slips

`[payload.product]` (`gripper.rs`): with F the force the product's mass asks for in its own frame, one that stands tips when
|F_x| h > F_z b/2 and slips when |F_xy| > µ F_z; under a cup what the pull leaves of the hold has to carry the larger of |F_xy| / µ
and |F_xy| h / r. The cup is that of `[gripper]`, with or without `effects.gripper_time`; where the table or the safety factor is missing, the check is listed as not judged with the keys it lacks. The centre of mass takes a turning tool's own acceleration with it. The product's moment of inertia is left out.
