# Open after 1.2.1

What is not built is in [ROADMAP.md](../../ROADMAP.md); what is estimated, chosen or left out, with its size, is in
[estimates-and-open-items.md](estimates-and-open-items.md). This file lists what is left to run or decide (state of
26 December 2026, `main` at d3f1ff17; 1.2.1 was released that day). What each round did is in
[PROGRESS.md](PROGRESS.md).

## Before the next version

- "Publish Python" (all wheels) and "Fuzz" ran on 26 December 2026. "Packages": Linux on both processors built; macOS got
  no runner from GitHub that day. The first arm64 .deb has no published one to upgrade from. On ARM the app's window was
  only drawn on Debian 13: Ubuntu's software Vulkan for ARM fails by itself, and no ARM computer with a graphics card was
  at hand.
- Open the exported files once where they are meant for: a URDF package in ROS 2, a 3MF in a slicer, KRL and RAPID in the
  makers' offline tools. Try a SpaceMouse and a touch screen on the 3D view.

## Open from the rounds for 1.2.0 and 1.2.1

- Measure the revised T-gantry gain on hardware. The 0.029 N m s/rad setting kept at least 35.55° and 9.31 dB
  in both supplied variants over the individual active bounds and the eight belt and gearbox corners.
  This finite search cannot guarantee interior points or other combinations.
- Obtain gearbox emergency-stop ratings for unresolved models such as the default rack axis. The new
  `stop --gear-envelope` search retains an unknown result where no manufacturer limit is available.
- PLC server: a fault that rebuilds the machine may hold its loop once, as the slack at rest is worked out anew (not
  tried).
- The loop measurement can miss a resonance damped below about 0.05 %.
- Diagnosis: its thresholds were tuned on the twelve machines it was judged on.
- Simple mode: a rough first result comes within a second, on the slowest machines after about four. "Make it work" was
  not timed to its end on the palletiser, the planar cable robot and the hexapod.
- The stacker crane has little room to real time (1.5 s of processor time for 2 s simulated on a busy Ryzen 7 9800X3D).
- Ray tracing while the machine moves is experimental; smoothing over several pictures is off at first, as it makes thin
  moving ropes paler.

## Data and verification (no code can close these)

- Section 1 of the open-items list: measured traces of the project's own machines, unpublished motor data, the texts of
  ISO 13849-1:2023, ISO 13855:2024 and FEM 9.851, how loud a machine is.
- Section 7: the catalogue rows whose vendor document could not be had on 22 December 2026: Kollmorgen AKM / AKM2G / AKD
  (bot check on kollmorgen.com), Rexroth MS2N (behind a sign-in), THK (site down). Harmonic Drive CSF / CSG: check against
  TI-26108 once harmonicdrive.net serves it again (and settle the hysteresis loss at ratio 50).
