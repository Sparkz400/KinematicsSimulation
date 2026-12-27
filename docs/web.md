# The simulator in the browser (WebAssembly): 3D view, plots and sizing check

The core, the machines, machine files, the catalogue and the analysis build for `wasm32-unknown-unknown`.
`crates/sim-wasm` wraps them in a few C-ABI functions, and `crates/sim-wasm/web/index.html` is a static page that loads
the module: pick a machine (registered, one of the machine files of `machines/`, or a TOML or JSON machine file opened or pasted
into the editor), edit its config, run its cycle or a path, and the page shows the machine in 3D with its obstacles and
the tool's trail, time plots of torque, speed and following error per motor, and a sizing check with every verdict,
every column of `sim-cli analyze` and the operating points over the motor's torque-speed curve. A frequency sweep and a
fit of masses and friction to a measured trace are there too, and so are the error bands, the catalogue's motor search and
the sizing report as a PDF. A switch at the top changes to the simple mode: the app's, with a few sliders and one light.
Nothing leaves the browser; there is no server beyond one
that hands out two files. The page is in English and German (the switch at the top; the browser's language first).

It is the workbench without an install: every machine of the registry and every machine file of `machines/` in the
selector; a form over the config (the motor, supply, gearbox, drive, belt and axis from the catalogue, the masses and
payload, the axes' profile limits, the velocity loop's gains, and every other number behind a filter), which writes a
change into the config's own TOML with its comments kept; the config saved as and opened from a TOML file; the verdict
table of `sim-cli verdicts` with each check's margin; scopes of position, speed, torque, current, following error and
winding temperature rise per motor over one pass of the cycle or the run of a path, with zoom and the values under the pointer; and a share
link that carries the changed values in the URL's fragment.

**Live page:** https://sparkz400.github.io/KinematicsSimulation/, built from `main` by the workflow
[`pages.yml`](../.github/workflows/pages.yml) when a release is published, and by hand.

## Build and open

```bash
rustup target add wasm32-unknown-unknown
cargo build -p sim-wasm --profile wasm --target wasm32-unknown-unknown
cp target/wasm32-unknown-unknown/wasm/sim_wasm.wasm crates/sim-wasm/web/
python -m http.server 8765 -d crates/sim-wasm/web
```

Then open http://localhost:8765/. Browsers load WebAssembly only over HTTP, not from a `file://` page, so any static file
server will do. To publish it, copy `index.html` and `sim_wasm.wasm` to any static host. The CI job `wasm` builds both
and keeps them as the artifact `sizing-page`; the workflow `pages.yml` builds them the same way and publishes them on
GitHub Pages.

The profile `wasm` (root `Cargo.toml`) is the release profile with link-time optimisation and one codegen unit: on the
T-gantry some 5 % faster and 10 % smaller than `--release` (14 November 2026). No wasm-bindgen, no wasm-opt and no
JavaScript toolchain: the page writes a request into the module's memory and reads JSON back, so `cargo` is the only
build tool. The module is 15,265,665 bytes (26 December 2026, with the machine files and
the catalogue built in; the page compiles it once for its three workers).

## Speed

The page compiles the module once and runs it in three Web Workers, so that it stays responsive: one steps the 3D view, one
answers what the page asks as it is used (the texts, the form, the sliders), one runs the analyses, one at a time. Each
worker has its own instance and so its own machine files; the page hands an opened file to all three. "Cancel" ends the
analyses' worker, whatever it is at, and starts another with the same machine files. The module imports three
functions: `env.now()`, the page's clock in seconds since 1970 for the date in a result's origin, `env.early(ptr, len)`,
what a request has to say before its answer (JSON, below), and, while a request
runs, `env.progress(seconds, runs, of)`, called every 0.5 s of machine time simulated in it with how many of its runs are
done, of how many (a search, error bands) (`sim_components::analysis::on_step`
counts the base steps); the worker posts that to the page, which shows "Sizing check: 12.0 s of machine time simulated
so far" and then the same for the scopes. It is time simulated, not a share: the warm start runs passes until the
rises settle, so the total is not known beforehand. On the T-gantry the page's two requests took 11.8 s in Chrome (13
December 2026), while a 50 ms timer on the page kept firing (240 of 240). The view's worker answers one request at a time with
all the simulated time owed since the last one (at most 0.25 s, so a machine too slow for real time falls behind
instead of piling up work), and hands the frame back as a transferred copy.

Measured on 14 November 2026 on the development machine while other builds ran: the T-gantry's default config
simulates 10 s in 0.70 s of processor time in the module (Node 24, the same wasm), about 14 times real time with the
plots' samples; the module of the release profile without LTO took 0.86 to 1.05 s. In headless Chrome (software WebGL)
the page ran the T-gantry at 1.01 times real time, the sizing check alongside taking 4.0 s. The earlier page's third of
real time could not be reproduced: the module itself was some ten times faster than real time then too; what the page
did on the main thread around it (the sizing check blocked it, and every frame waited for the step) is now in workers.

## Requests

The page writes a request into memory from `alloc`, calls `call(kind, ptr, len)` and reads the answer, JSON, from
`out_ptr()` and `out_len()`; `call` returns 0 for a result and 1 for `{"error": "..."}` with the simulator's message.

A request has lines: the machine, the language (`en`, `de`) with options after it separated by spaces, then the config
as TOML (empty: the machine's default), and after a line `---` the text an option names (a path, a trace). A machine
is a registered id (`t-gantry`), a machine file of `machines/` built into the module (`file:corexy.toml`), or one the page
handed in (`upload:<file name>`).

| kind | request | answer (JSON) |
| --- | --- | --- |
| 0 | language | every machine: `[{"id", "name", "file", "of"}]`, the registered ones (with `use`, `plain` and `what`: the group, the plain name and the sentence of its card in the simple mode), then the machine files by their own `[machine]` name (translated where the name is a translation key, else as the file writes it); `of` is the registered machine whose name a file takes (the page marks it "file form of the built-in machine"), null for the others |
| 1 | machine | `{"config"}`: the default config (of a machine file: the file) |
| 2 | machine, language and options, config | the sizing check: `machine`, `cycle_s`, `tripped`, `warnings`, the machine-wide columns of `sim-cli analyze`, `motors` (every per-motor column of `sim-cli analyze` under its name, `points` the operating points, `curve` the peak torque-speed outline, `s1` the continuous rating), `verdicts` (check, label, motor, value, limit, margin, ok, `undecided`), `numerics` (null: not checked; with the option `numerics` the rows of `sim-cli numerics`: `id`, `label`, `motor`, `unit`, `value`, `error`, `sampling_error`, `order`, `undecided`), and for a cycle `simple`: the result in the simple mode's words (`light`, `sentences`, `estimates`, `figures`). Early: `{"rough"}`, `simple` of the first pass alone, and with `numerics` `{"run_s"}`, the seconds its own run simulated |
| 3 | machine, language and options, config | starts the 3D view: `{"dt_s", "low", "high", "motors", "sample"}`: the base step, the corners of the box round the scene at the start pose, the motors and the floats per sample |
| 4 | file name, language, machine file (TOML, or JSON by the name's extension `.json`) | `{"id", "name", "config"}`: the file checked as `sim-cli --machine-file` checks it (an error names the file and the line; a JSON file is converted to TOML first, as `sim_machines::load_file` does) |
| 5 | machine, language and options, config | `{"motor", "amplitude_nm", "points": [[frequency Hz, gain rad/s per N m, phase °]], "note"}` as `sim-cli sweep`; `note` names the frequencies left out (the machine drifted to where its model has no answer, or never settled), empty where none was |
| 6 | machine, language and options, config, `---`, trace, a line `%%%`, mapping file, a line `%%%`, measured sweep (each may be empty, not both trace and sweep) | `{"rows": [[quantity, of, config, fitted, standard error]], "advice", "units"}` as `sim-cli fit`: the trace in the simulator's own columns, or through the mapping file (`--map`); option `stiffness` (`stiffness-key=` for another key than the belts') as `--stiffness`; the sweep with `motor=K`, `amplitude=NM` as `--sweep` |
| 7 | language, then translation keys, one a line | `{key: text}`: the page's texts (`crates/sim-wasm/i18n/*.ftl`) and those keys from the simulator's translations |
| 8 | machine, language, config | the form: `params` (`path`, `group`, `label`, `value` as TOML text: every number but `[effects]` and `[bounds]`, labelled as the app's parameter panel) and `parts` (`key`, `value`, `options`: the supplies, the motors of the config's supply, the gearboxes that fit the named motor, the drives of the supply, the belt axes) |
| 9 | machine, language, config, `---`, lines `path = value` | `{"config", "changed", "compact"}`: the values set over their own text in the config (comments and layout kept; an unknown key or another type refused, as `Config::set_text` refuses it), every value that differs from the machine's default as a line `path = value`, and whether those lines on the default give the config back |
| 10 | machine, language, config | the scopes: `step_s`, `time`, `signals` (`id`, `label`, `unit`) and per motor `data`, one array per signal: `angle`, `speed`, `torque`, `current`, `following_error`, `winding_temperature` of one pass of the cycle as `record_cycle` (`sim-cli compare`) keeps it, or with the option `path` of the path's run from rest to 0.3 s after its end, once a millisecond, 6 significant digits |
| 11 | file name, language, its text | `{"text", "notes"}`: a config or machine file of an earlier version as this one reads it (`sim_core::upgrade`), and a line on each thing changed for that |
| 12 | machine, language, config | the error bands of the config's cycle, as `sim-cli verdicts --bands`: `summary`, `all_pass`, `rows` (`check`, `label`, `motor`, `low`, `high`, `limit` lowest and highest, `ok` of the worst case, `share` of the runs passed, %); refused without `[bounds]` |
| 13 | machine, language and options, config | the catalogue's motors on the config's cycle, ranked as `sim-cli search`: `rows` (`motor`, `gearbox`, `drive`, `supply`, `mass`, `cost`, `ok`, `check` the tightest or why it was not run, `share` value over limit, `set` the lines that put the parts into the config with request 9) |
| 14 | machine, language and options, config | `{"pdf"}`: the report of `sim-cli report` in base64 |
| 15 | machine, language, config, `---`, a change or nothing | the simple mode's view of a config: `config` its text, `dials` (`slider`, `label`, `hint`, `unit`, `value`, `min`, `max`, `decimals`), `faults` (`label`, `on`), `hidden` the values neither shows. The change: `start` (a config still the machine's own becomes the one this mode starts with), `dial N VALUE`, `fault N on` or `off` |
| 16 | machine, language, config | "Make it work": `{"config", "lines"}`, a setting that passes every check and what was changed for it; `config` null where none was found, with what to change instead. Early, in the same form: the first setting that works, while a better one is looked for |
| 17 | machine, language | the names of the view's forces so far, in the order of the numbers their arrows carry: `["Belt force", …]` |

Options: `path` runs the path after `---` (format: `sim_components::path`, the file `sim-cli --path` reads) from the
start pose instead of the cycle, timed within the axis limits or with `time-optimal` as fast as the motors allow
(kinds 2 and 3); kind 2 warns, as `sim-cli` does, where the planned path is off the given lines and arcs. `motor=K`,
`from=HZ`, `to=HZ`, `count=N`, `amplitude=NM` set the sweep as `sim-cli sweep` takes them (the page asks for 40 points
instead of 120: each is a run of its own). `series=PREFIX` keeps kind 13 to the articles that start so, `supply=NAME` tries
that supply in place of the config's, `supply=all` every one. `bands` puts the error bands into the report (kind 14), `numerics` the numerical
error of every figure and check into the sizing check and the report (kinds 2 and 14).

## What it computes

The same computation as `sim-cli verdicts` and `sim-cli analyze` for the cycle of the config or the path: one pass
measured after the machine has settled into the cycle, or the path run through, judged against the motor and drive data
and the `[ratings]` of the config, with every column `sim-cli analyze` writes (housing rise, drive overload, RMS and peak
current, the energies, DC link, lives, belt tension, path and tracking errors, the warm start's change). The error bands, the motor search and the report are of the config's cycle, also where a path is chosen. What the page
does not give: `analyze`'s `--breakdown` and `--budget` (the effect views; the page runs without them, as `verdicts`
does), the sampled runs and the worst corner of `verdicts`, and the search's further options (gearbox series, axes,
prices, duty mixes).

Under the verdicts the page says that the numerical error was not checked. With "numerical error" ticked the sizing check
runs the cycle, or the path, five times more (at the step, half and a quarter of it, and once read at every second
step: [how far the numerics may have a figure wrong](model-reference.md#how-far-the-numerics-may-have-a-figure-wrong))
and shows each figure's and check's error and order as `sim-cli numerics` does; a check that passes by less than its error
stands as undecided, and the summary does not call it passed. One after another that is 13 to 26 times the check's own
processor time (24 December 2026, Node 24: 44 s for 2.6 s on the T-gantry, 4.6 for 0.3 s on the single axis, 7.7 for 0.4 s
on the delta, 14.5 for 1.1 s on the SCARA, 33 for 1.3 s on the CoreXY file). The time left stands beside the button, from
what the study has done so far, a run at a quarter of the step counted as four at the step; "Cancel" ends it and leaves the
result before it.

A figure whose effect is off shows "–" (null in the answer), not the 0 the analysis leaves in it: the housing rise
without `effects.motor_thermal_nodes`, the drive overload without `effects.drive_overload`, the braking resistor's energy
and mean power and the DC link's peak voltage without `effects.dc_link`, what is fed back into the mains without
`effects.regenerative_supply`, the tracking error on a cycle and the dwell error on a path (as in the app's table). The
tool's place errors (in m) are "–" on a machine without an axis in m, its turn errors (in rad) on one without an axis
in rad. A 0 that stays is measured: a braking resistor that never switched in, a belt that never went slack.

The numbers agree with the command line's to three or four significant digits, not bit for bit: WebAssembly computes
`sin`, `exp` and the like with Rust's libm, the native build with the platform's maths library, and the simulation
amplifies the differences in the last bit. One measured example: a peak torque of 0.4600761 N m in the browser against
0.4601061 N m from `sim-cli`. A verdict close to its limit can therefore come out the other way. Parts named under
`[parts]` come from the built-in catalogue.

The operating points are those of the analysis (motor speed and torque, sampled once a millisecond), over the outline of
`DriveParams::torque_curve` (peak torque of motor and drive both ways, at its corners and 40 speeds between, so a
field-weakened curve bends) and the S1 box (rated torque up to the rated speed), as in the app.

The verdict table prints value and limit as `sim-cli verdicts` does (four significant digits, no exponent) and
"Save as CSV" writes its lines `check,motor,value,limit,result,unit,source,note` (the last three as in
[`sim-cli verdicts`](user-guide.md)). The table names each limit's source, shows a life above 10^6 h as "> 1e6" with no
margin, and lists the checks that were not judged, with why; the summary counts them and never says all pass then. The margin is the sizing report's: what is left of the
limit, 1 − value / limit, or 1 − limit / value for a check that must stay above its limit (`analysis::utilisation`);
a check passes exactly where it is not below 0, and the page marks one below 10 % in red.

## What a result belongs to

An analysis reads the machine, the config and the path once, when it starts, and all its requests use those: the verdicts
and the scopes of one run are always of the same config, whatever is typed meanwhile. A result whose machine, config or
motion is no longer the page's is dimmed and says so, also one that comes in after a change; back at the earlier config
the mark goes. The 3D view says the same of the run it shows, until Restart. Another machine cancels what runs and clears
every result. (Before 1.2.1 a config typed into the editor left the earlier config's results standing without a word, and
a change during a run gave the verdicts of one config with the scopes of the other.)

## The simple mode

The app's simple mode by the same rules (`sim_components::simple`): the machines by what they are for, the sliders and the
faults each machine offers, and after "Start" the light, the result in plain words, and time, parts an hour, electricity
and accuracy. A rough result of the first round stands there first, never green, until the whole run is judged.
"Make it work" repairs and slows the cycle until every check passes, and puts that setting in at once; then it tries
stronger motors where only the drives fail and the search would take less than two minutes, else a quicker setting,
which takes its place. "Cancel" leaves the first one. On the single axis with its heaviest load at its quickest the first
setting was in after 1.3 s and the better one after 11.7 s (headless Chrome, 24 December 2026).
"Undo this change" goes back. The config behind it is the same as the expert view's.

## Scopes, the form and the share link

"Run sizing check" runs the scopes after the verdicts: the config's cycle once more, recorded over its second pass as
`sim-cli compare` records it, one row a millisecond (a pass of more than 30 s keeps every n-th row, 30,000 at most).
One plot a signal, every motor in its colour. Drag across a scope to zoom into that span, Ctrl + wheel (or a trackpad pinch)
zooms about the pointer, the plain wheel scrolls the page, a double-click or "Reset zoom" shows the whole pass; the pointer's time and every motor's value at it stand in
the corner of each scope. Each pixel column draws the lowest and highest value of its rows, as the time plots do.
With a path instead of the cycle they record the path's run from the start pose, from its start to 0.3 s after its end (as the sizing check runs it); a path that runs longer than 30 s is recorded at every n-th millisecond from the start, n chosen from its duration, so the page never holds every millisecond of it.

The form is request 8 over the config in the editor. A field changed goes to request 9, which writes the value over its
own text in the config (the app's way of saving a config over its file), and the 3D view restarts with it; the sizing
check is run again by hand, and until then its last result stands marked. A part's field takes any name and offers the catalogue's (a gearbox only for a named
motor); empty keeps the config's own values. "Open config…" reads a TOML config into the editor, "Save config" writes
the editor's text as `<machine>.toml`.

The share link is the page's address with a fragment (after `#`, which browsers do not send to a server):
`m=<machine>`, then `set=<path> = <value>` for every value that differs from the machine's default, or, where those
lines do not give the config back (a changed array, such as a cycle segment), `toml=` the whole config deflated and in
base64url; `path=` and `optimal=1` for a path, `simple=1` for the simple mode. The page keeps its address up to date as the config changes, and
"Copy share link" copies it; opening it sets machine, config and path. A machine file opened from disk has no link: its
text is not in the module of the one who opens the link.

## The 3D view, plots and trail

Request 3 sets the machine at rest at its start pose, starts its cycle or path and answers the base step, the box
round the scene to fit the camera to, the motors and the floats per sample. Then `frame(seconds)` runs the simulation on
by that many seconds (whole base steps) and returns a pointer to `frame_len()` 32-bit floats, no JSON:

| floats | what |
| --- | --- |
| 9, the head | simulated time (s), the cycle time (s, the latest whole pass from one start of the cycle to the next; NaN before one), the tool's x, y, z in the scene (m; NaN where the machine has no mapping), the number of parts, of obstacles, of samples, of arrows |
| 24 per part | the mesh (each of size 1 round the origin, a turned one along y: 0 box, 1 cylinder, 3 half a box, cut along y, 4 cable, 5 screw, 6 slotted profile, 7 plate with bolts, 8 motor, 9 round motor, 10 pulley, 11 rod with ball ends, 12 gearbox; a plate of any outline, such as a cam, takes a record per triangle), the 4 × 4 matrix that takes the mesh to the part (column by column, scene coordinates, z up), the colour (red, green, blue in 0..1), how metallic and how rough it is (0..1), the size its bevel, bolts or balls are made in (m) and the pitch of its thread or teeth (m) |
| 24 per obstacle | as a part, mesh 2: the cube drawn see-through, stretched to the obstacle's box; grey, red while a part touches it |
| 24 per arrow | as a part, mesh 13: a force, in the place of the colour its size (N) and the number of its name (request 17); mesh 14: a motor's torque, there the torque (N m), the motor and the angle the arrow goes round the shaft (rad) |
| `sample` per sample | one per millisecond since the last frame: time, the tool's x, y, z, its distance from where the plan has it then (m), then per motor the lowest and highest torque, torque command (N m), speed, speed command (rad/s) and following error (rad) over the base steps of that millisecond |

`frame` refuses a time that is not finite, below 0 or above 60 s: it returns null and leaves the error as the answer
at `out_ptr`. (An infinite time ran the step count up to the largest integer and hung the page.)

The matrix carries the part's shape with its pose: a belt span changes its length as the machine moves, and the number of
belt strips can change from one frame to the next, so the page draws whatever the frame holds. Colours are the desktop
app's (`scene::part_color`; greys near black are lifted, or a dark arm is a hole in the picture), and so are the kinds of
detail: which mesh and which finish a part gets goes by the words of its id.

The page draws with plain WebGL2 written in the page, no library: the parts as bevelled steel, paint, rubber or plastic
under one lamp and a studio's light, on a floor with a grid (its cell stands in the legend: a power of ten), with the
lamp's shadows, softer the farther they fall, and a shade where a part stands close over the floor. Parts of one mesh are
one draw call. A machine of more than 300,000 triangles (60,000 on a touch screen) is drawn with coarser meshes. The page
draws only when something changed: a frame of the machine, the camera, the size, the theme; not while it is hidden,
scrolled out of sight or paused. At most two pixels to one of the page's and three million in all are drawn.

"Forces and torques" shows the app's arrows: the forces over 0.5 N the scene names (belts, rods, cables, joints, guides, the
tool), and round each motor's shaft its torque from 0.01 N m, the way it turns the shaft. They grow with the logarithm of
the value, and what hides one leaves it as a shade. Every value stands under the picture.

The plain wheel scrolls the page (a hint over the view says how to zoom). Mouse: drag turns, Shift + drag or a drag
with the right or middle button pans, Ctrl + wheel (Cmd on a Mac; a trackpad pinch does the same) zooms about the
pointer, the "+" and "−" buttons zoom about the centre, a double-click or "Fit" fits the view again. The picture
widens where the tool leaves the start pose's box, unless the camera was moved. Keys, while the view has the focus: arrows
turn, Shift + arrows pan, "+" and "-" zoom, 0 or Home fits, Space pauses and plays. Touch: a vertical
swipe scrolls the page, a sideways swipe turns the machine about the vertical axis, two fingers pinch to zoom, drag
sideways to pan and drag up or down to tilt (two fingers never scroll the page, and a touch screen has no vertical pan:
tilt in its place). Pause/Play and Restart
(which takes the config, the motion and the path in the editor). The legend shows the simulated time, the cycle time and
the tool position; an orange ball marks the tool. Where the system asks for less motion, the view starts paused and the camera jumps
instead of gliding. Without WebGL2 a message stands in the picture's place, and the plots and analyses run all the same. The trail is the tool's path, one point a millisecond, coloured by its
distance from the plan (the app's "following error" trail) on a fixed scale set on the page: blue at none, yellow at
half, red at the value set (2 mm unless changed), magenta beyond it. The last 40,000 points are kept.

The time plots show the last few seconds of the view's run (the window is set on the page): torque with the torque
command dashed, speed with the speed command dashed, and the following error, one colour per motor. The page draws them
with its own canvas plotter of some hundred lines, no library. Each pixel column draws the lowest and the highest value
of the samples it spans, and each sample holds the lowest and highest over its base steps, so a peak of one base step
stays visible however long the window. The same plotter draws the operating points and the sweep.

## Differences from the native build

WebAssembly starts no threads. The analyses that share the processors natively (error bands, sampled runs, the
catalogue search, the stability margins, the comparison of an effect on and off, the optimiser's candidates) run one
after another there; the code
falls back to one thread whenever `std::thread::available_parallelism` says one or knows none. A search over every motor of a supply therefore takes minutes: a prefix of the article number shortens it, and "Cancel" ends it. The report
runs some twenty cycles (its section on why the cycle takes as long as it does): 133 s on the T-gantry (Chrome, 24
December 2026). Machine files are TOML or JSON. The fit takes
a trace in the simulator's own columns or a vendor export through its mapping file (opened first; a UTF-16 file such as
a CODESYS `.trace` is read by its byte order mark), and fits masses and friction, with the box ticked the stiffness from
the trace's own moves, and from a measured sweep (`frequency_hz`, `gain_rad_s_per_nm`) the load's resonance on the motor
chosen for the sweep.

## Tests

`cargo test -p sim-wasm --release` runs the module's requests natively: every machine listed, the sizing check giving the
same checks, values and cycle time as the analysis and verdict functions of the command line, a config from the page
read as a config file (a misspelt key refused by name), and the C functions handing back JSON. Machine files: those
of `machines/` listed and run, one handed in giving the same sizing check as the built-in copy, a misspelt key refused
with the file and its line. Paths: the sizing check of a path against `analyse_trajectory` of the same planned poses,
time-optimal too, the view standing where a native run of the path stands, an unreadable and an empty path refused.
The frame: refused for an infinite, a NaN, a negative and an over-long time, and running afterwards. For the 3D view:
the frame of every machine against its scene from a native simulation, at the start pose and after 0.5 s of its cycle
(mesh, centre, stretch along each axis and colour of every part, the tool position), two records, a bounding box,
an obstacle's record, the arrows of a force and a torque, the mesh and finish of each kind of part and the camera's mathematics
(the page's own script, run in Node) worked out by hand, the arrows of every machine against its scene's forces and its drives' torques, an obstacle of the config in the frame, the view's cycle time against the
sizing check's, and the samples of 0.5 s (500 at 1 ms, with the highest torque and lowest following error of a native
run step by step). The sizing check's analyze columns against the native analysis, the torque-speed curve's corners by
hand, the sweep against `frequency_sweep`, a trace without the simulator's columns refused, a JSON machine file giving
the sizing check of its TOML text, the scopes of a path running to 0.3 s after its end, the fit of the dataset
`example-synthetic-belt-axis` through its mapping file number for number as `import` and `fit_rigid` (with the stiffness
option as `fit_move_stiffness`), a measured sweep fitted as `fit_sweep` fits it, and the page's texts in both
languages with every English key in German. The workbench: every verdict's margin (one by hand, and a check passing
exactly where its margin is not below 0), the scopes against `record_cycle`'s rows, the form's values, labels and
catalogue names, a change written with every comment of the default kept and refused for an unknown key or another
type, the share link's lines giving the same config back and an array's change making it carry the whole text. The error
bands and the motor search row for row against `verdict_bands` and `catalog::search`, a found motor's lines giving its
result in the sizing check, the report a PDF; the simple mode's sliders at their ends, a fault put in and out, the light,
"Make it work" on a broken machine; every text the page uses in both languages. And
the built `sim_wasm.wasm` run in Node against the native numbers (`the_wasm_build_agrees_with_the_native_numbers`):
verdicts' values, limits and margins, cycle time and the scopes' peak and RMS per signal of the T-gantry and the CoreXY
file, sums and the cycle time to 3e-4, values and margins to 1e-3, peaks to 3e-3; it passes with a note where the module is not built or Node is missing (CI's `wasm` job builds
the module before its tests).

The numerical study row for row against `numerics::study`, of the cycle and of a path; the first pass told before the
answer and never green; the first setting that works told before the better one, both passing.

The study, the rough result and "Make it work" were driven in headless Chrome on 24 December 2026: on the T-gantry the study
took 78 s on a loaded machine with the time left counting down from 59 s, Cancel in it left the check before it, and the next
one ran; on the single axis the first setting stood in the config while the search went on, was replaced by the better one,
stayed after Cancel, and "Undo this change" gave the config asked for back in both cases.

The page was driven through in Chrome 159 on 24 December 2026, on the T-gantry unless named: a config changed while the
sizing check ran gave verdicts and scopes of the config it began with, to the last digit, and stood marked (on the page
of 1.2.0 the scopes were of the changed config, and nothing was marked); Cancel ended the error bands at once and the
next run started; the search over twelve motors, one put in; the report saved; a machine file from the editor, still
known after Cancel; the simple mode in both languages with a torn belt, repaired by "Make it work". With the torn belt and
12 kg that answered after two minutes that nothing holds even at the slowest pace. Not tried: another browser, a phone.

The 3D view was looked at in headless Chrome with software WebGL (SwiftShader) on 26 December 2026: a gantry, an arm, a delta
and a cable robot, light and dark, 1100 and 375 pixels wide, in both languages, with no error in the console. Paused, it
drew nothing in 1 s; playing, the T-gantry ran at real time and made no new buffer in 3 s; turning, panning, zooming at the
pointer, a pinch (all as synthetic events) and the keys moved the camera, and a lost WebGL context came back. Not tried: a
real graphics card, a real phone, another browser.

The page itself was run in headless Chrome (puppeteer-core driving the installed Chrome, 14 November 2026): the
T-gantry's cycle at real time with its plots, the sizing check passing every check with a cycle of 6.080 s; in German,
the CoreXY machine file running a path of a line, an arc and a line with its trail, its sizing check (1.661 s) and a
40-point sweep (22 s). That session did not keep the path, and none of twenty lines and arcs tried on the build of that
day gives 1.661 s. Named: the page's default path moved into the CoreXY's range,

```text
line,0.3,0.2
arc,0.5,0.2,0.4,0.2,cw
line,0.5,0.4
```

passes every check in 1.748 s within the axis limits and 1.641 s time-optimal (21 November 2026, `sim-cli analyze
--machine-file machines/corexy.toml --path FILE [--time-optimal]`, whose numbers the page's sizing check gives, as the
tests above check; on the build of 14 November 1.748 and 1.640 s).
