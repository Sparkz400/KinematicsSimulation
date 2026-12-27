# First sizing in 10 minutes

One machine, one change, one verdict. The numbers below are real output of a `sim-cli` built from the source on 27 December
2026, after release 1.2.1 (single axis, its default config). Your numbers move when the configs move; the steps do not.

## 1. Pick a tool

- **Browser, no install:** open the [live page](https://sparkz400.github.io/KinematicsSimulation/). Everything runs in
  your browser.
- **Command line:** `sim-cli` from a [release](install.md). It has the motor search and the report, which the page
  does not.
- **Desktop app:** the same steps with a window; see the [user guide](user-guide.md).

## 2. Pick a machine

In the browser, choose "Single axis" under "Machine". On the command line, list the machines:

```text
> sim-cli list
t-gantry	T-gantry
single-axis	Single axis
delta-d3	Delta picker (3 arms)
...
```

The single axis is a belt axis: a carriage of 4 kg carries 2 kg over 0.8 m and back, 1 m/s, 10 m/s².

## 3. Change payload and cycle

In the browser, change the payload in "Parameters" (the field whose key, shown when you point at it, is `mass.payload_kg`) and the speed limit
(`axis.x.max_velocity_m_s`). On the command line, each change is a `--set`:

```text
> sim-cli analyze single-axis --set mass.payload_kg=3 --set axis.x.max_velocity_m_s=1.5
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,...
m,1.770000,0.953632,0.489561,377.0943,0.2614,...
```

A faster axis: the cycle drops from 2.2 s to 1.77 s, the peak torque rises from 0.77 N m to 0.95 N m.

## 4. Run the check

In the browser, press "Run sizing check". The line beside it counts the machine time simulated; the T-gantry takes
some 12 s. On the command line:

```text
> sim-cli verdicts single-axis --set mass.payload_kg=3 --set axis.x.max_velocity_m_s=1.5
check,motor,value,limit,result,unit,source,note
motor-peak,m,0.2614,1.000,ok,1,derived,
motor-thermal,m,11.24,100.0,ok,K,catalogue,
motor-s1,m,0.4896,1.270,ok,N m,catalogue,
motor-speed,m,377.1,542.8,ok,rad/s,derived,
...
```

Now ask for 2.2 m/s:

```text
> sim-cli verdicts single-axis --set mass.payload_kg=3 --set axis.x.max_velocity_m_s=2.2
...
motor-speed,m,553.0,542.8,FAIL,rad/s,derived,
...
```

The exit code is 1. The motor would have to turn at 553 rad/s; at the DC link's 540 V it reaches 543.

## 5. Read the verdicts

- **ok / FAIL:** each row is one check. `value` is what the cycle needs, `limit` what the part allows. A check passes
  while the value stays on the right side of its limit.
- **Margin** (browser): what is left of the limit. 0.1 means 10 % left. The page marks less than 10 % in red.
- **Estimate marks:** some limits rest on values the makers do not publish. The motor search names them in its column
  `estimated` (for example `motor-winding-derived;motor-pole-pairs;drive-base-load`). Treat a check that rests on an estimate
  with more care than one on catalogue data.
- **Error bands:** `--bands` runs the check again with every uncertain value at its low and its high bound:

```text
> sim-cli verdicts single-axis --set mass.payload_kg=3 --bands
check,motor,value,limit,result,low,high,worst_case,limit_low,limit_high,unit,source,note
motor-peak,m,0.2176,1.000,ok,0.2034,0.2390,ok,1.000,1.000,1,derived,
motor-thermal,m,7.499,100.0,ok,5.751,10.07,ok,100.0,100.0,K,catalogue,
...
pulley-bearing-life,m,51599,20000,ok,10001,99298,FAIL,20000,20000,h,catalogue,fails-within-bounds
...
```

`low` and `high` are the band of the value; `worst_case` says whether the check still passes at the bad end. Here one does not:
the bearing of the pulley shaft lasts 51599 h as written, but only 10001 h with its grease at the thin end of its band
(`ratings.bearing_lubricant_viscosity_mm2_s` 30 instead of 60), and 20000 h are required. So the exit code is 1. The browser does not run bands.

A "–" in the browser's load table means the figure's effect is off (for example the housing rise without
`effects.motor_thermal_nodes`), not 0.

## 6. Change the motor with the search

The search runs every catalogue motor (here the Siemens 1FK2) with its drive on the cycle and ranks those that pass, the
lightest first. Command line only:

```text
> sim-cli search single-axis --set mass.payload_kg=3 --series 1FK2
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,...
,1FK2203-2AK,,6SL3210-5HE10-4UF0,siemens,400v,1.53,1.53,ok,motor-s1,0.6939,0.7621,...
,1FK2103-2AH,,6SL3210-5HE10-4UF0,siemens,400v,1.55,1.55,ok,motor-s1,0.6126,0.7344,...
...
```

Take the first row into the config:

```text
> sim-cli verdicts single-axis --set mass.payload_kg=3 --set 'parts.motor="1FK2203-2AK"' --set 'parts.drive="6SL3210-5HE10-4UF0"'
check,motor,value,limit,result,unit,source,note
motor-peak,m,0.4125,1.000,ok,1,derived,
motor-thermal,m,41.15,100.0,ok,K,catalogue,
...
```

A name is a TOML string, so it keeps its double quotes inside the single ones (as typed in bash and PowerShell 7; Windows
PowerShell 5.1 drops them, write `'parts.motor=\"1FK2203-2AK\"'` there). In the browser, type the motor's article
number into the field "Motor (catalogue)" under
"Parameters".

## 7. Save the report

```text
> sim-cli report single-axis --set mass.payload_kg=3 --out report.html
Report written, every check passes: report.html
```

`--out report.pdf` writes a PDF, `--bands` adds the error bands. In the browser, "Save as CSV" saves the verdicts,
"Save config" the changed config, and "Copy share link" a link with your changes.

## Next

- What a check means and what the model leaves out: [user guide](user-guide.md), [validation](validation.md).
- Your own machine: [machine files](machine-files.md).
