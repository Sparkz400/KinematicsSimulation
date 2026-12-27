# Python-Modul

`kinematics_sim` steuert den Simulator aus Python: die Maschinen, ihre Konfigurationen, Simulationsläufe, die
Zyklusanalyse, die Prüfurteile mit ihren Fehlerbändern, die Auslegung aus dem Katalog, den Zyklusoptimierer, den
Frequenzgang, das Anpassen und Identifizieren aus gemessenen Traces, die Regelkreisanalysen (Sprung, Bode, Abstimmung,
Stabilitätsreserven, Eigenformen), die Empfindlichkeit, das Nachfahren von Traces, den Vergleich eines Effekts, den
Auslegungsbericht, die Prüfung von Datensätzen und den FMU-Export. Jeder Befehl von `sim-cli` außer `bundle` und
`rerun` ist eine Funktion (`list` heißt `machines`; die [Tabelle der Oberflächen](integrationen.md#welche-oberfläche-was-hat)
nennt alle, und was die Funktionen auslassen, steht am Ende), und sie liefern dieselben Zahlen (die Tests in `crates/sim-py/tests` vergleichen sie). Ergebnisse
kommen als NumPy-Arrays und als Dicts gleich langer Spalten; `pandas.DataFrame(ergebnis)` nimmt jede Tabelle so, wie sie ist.

Quelle: `crates/sim-py` (PyO3 0.30.1, gebaut mit maturin 1.16.0). Das Wheel ist abi3: ein Wheel je Plattform dient jedem
CPython ab 3.10. Die Typ-Stubs und die Markierung `py.typed` liegen im Wheel. Das Extra `kinematics-sim[mcp]` bringt
einen MCP-Server für LLM-Clients ([MCP-Server](../mcp.md), englisch).

## Installieren

```bash
pip install kinematics-sim
```

Auf PyPI liegen die Wheels jeder Release für Windows, Linux (x86-64) und macOS (Apple Silicon), nach 1.2.1 auch für Linux auf ARM64 und macOS auf Intel; das Extra `mcp`
gibt es dort ab 1.1.0. Für den Stand des Repositorys wird das Wheel dort gebaut und installiert:

```bash
pip install maturin==1.16.0
cd crates/sim-py
maturin build --release --out ../../target/wheels
pip install ../../target/wheels/kinematics_sim-*.whl
```

`maturin develop --release` installiert es stattdessen in die aktive virtuelle Umgebung. Für beides ist eine
Rust-Toolchain (1.98.1) nötig. Die CI baut das Wheel für Windows und Linux und hebt es als Artefakt auf.

## Benutzen

```python
import kinematics_sim as ks
import pandas as pd

ks.machines("de")                   # [{"id": "t-gantry", "name": ...}, ...]

cfg = ks.Config("t-gantry")         # die Standardkonfiguration; Config("t-gantry", path="meine.toml") oder text="..."
cfg["mass.payload_kg"]              # 2.0
cfg["mass.payload_kg"] = 3.5        # der Wert unter einem Punkt-Pfad
cfg.set('parts.motor = "1FK2104-5AK"')   # genau wie sim-cli --set: der Wert in TOML-Schreibweise
cfg.to_toml()                       # die Konfiguration als TOML

lauf = pd.DataFrame(ks.run(cfg, cycle=True, time=2.0))  # jedes Signal als Spalte, "time" zuerst
pd.DataFrame(ks.analyze(cfg))                           # eine Zeile je Motor, die Spalten von sim-cli analyze
pd.DataFrame(ks.verdicts(cfg, bands=True))              # eine Zeile je Prüfung und Motor, mit low, high, worst_ok
pd.DataFrame(ks.sizing(cfg, series="1FK2"))             # jeder Katalogmotor auf diesem Zyklus, bestandene zuerst
```

| Funktion | was sie tut | auf der Kommandozeile |
| --- | --- | --- |
| `machines(lang="en")` | die Maschinen der Registrierung, mit Namen auf Englisch oder Deutsch | `sim-cli list` |
| `Config(machine, text=None, path=None)` | die Standardkonfiguration einer Maschine, eine Konfiguration als TOML-Text oder eine Konfigurationsdatei | `--config DATEI` |
| `Config(machine_file=DATEI, text=None, path=None)` | dasselbe für eine Maschine aus einer Maschinendatei ([Maschinendateien](maschinendateien.md)); ein Fehler in der Datei nennt Datei und Zeile | `--machine-file DATEI` |
| `cfg[pfad] = wert`, `cfg.set("pfad = wert")` | ein Wert obendrauf. Ein unter `[parts]` genanntes Teil (`cfg["parts.motor"] = "1FK2104-5AK"`) wirkt wie `--motor` und die anderen Teil-Optionen: alle genannten Teile kommen zusammen aus dem Katalog, und jeder andere gesetzte Wert bleibt über ihren, gleich in welcher Reihenfolge beide gesetzt wurden | `--set`, `--motor` und die anderen Teil-Optionen |
| `signals(cfg)` | `{"id": [...], "unit": [...]}`, die Signale in der Reihenfolge von `run` | der Kopf von `sim-cli run` |
| `label(cfg, key, lang="en")` | der Text eines Meldungsschlüssels für die Maschine, z. B. `"check-motor-thermal"` (was ein Urteil prüft, mit Einheit); ein Schlüssel ohne Text kommt unverändert zurück | die Texte von `sim-app` und dem Bericht |
| `run(cfg, cycle=, move_to=, path=, path_file=, trajectory=, time_optimal=, time=2.0, every=16, disable_at=)` | `{Signal-ID: Array}` über `time` Sekunden, alle `every` Grundschritte abgetastet | `sim-cli run` |
| `analyze(cfg, path=, path_file=, trajectory=, time_optimal=, points=False)` | die Last je Motor über einen Durchlauf des Zyklus oder über eine Bahn; `points=True` fügt je Motor die Arbeitspunkte als (n, 2)-Array aus Drehzahl (rad/s) und Moment (N m) hinzu. Bei Linearmotoren sind es Geschwindigkeit (m/s) und Kraft (N). `torque_unit` und `speed_unit` nennen die Einheiten je Motor | `sim-cli analyze` und die Ausgaben von `--points` und `--breakdown` führen beide Einheiten auch bei festen Spaltennamen mit. |
| `path_notes(cfg, path, path_file=None)` | was über ein lesbares Programm zu wissen ist: ein genannter Werkstückrahmen ohne Lage, Konturen, offene Enden und nicht gelesene Elemente einer Zeichnung | die Hinweise von `sim-cli analyze --path` |
| `verdicts(cfg, bands=False, samples=None, seed=1, worst=False, path=None, path_file=None, time_optimal=False, numerics=False)` | die Prüfungen; mit `bands` ihr kleinster und größter Wert über die `[bounds]` und ob der ungünstigste Fall besteht; mit `samples` N Läufe zwischen den Grenzen und der Anteil, der bestand; mit `bands=True, worst=True` die ungünstigste Ecke je Prüfung: `worst`, `limit`, `worst_ok`, `at_high_bound` und `at_low_bound` (Listen von Parametern) und `runs`; mit `path` (der Text einer Bahndatei oder Roboter-CSV, oder mit `path_file` ein Programm nach der Endung dieses Namens) wird statt des Zyklus der Lauf der Bahn beurteilt; mit `numerics` auch `numerical_error`, `numerical_order` und `undecided` | `sim-cli verdicts [--bands] [--samples N --seed S] [--worst] [--path DATEI [--time-optimal]]` |
| `numerics(cfg, path=None, path_file=None, time_optimal=False)` | wie weit die Numerik jede Größe und Prüfung verfälscht haben kann: `figure`, `motor`, `value`, `limit`, `ok`, `undecided` (der Abstand zur Grenze ist kleiner als der Fehler), `error`, `sampling_error`, `order`, `unit` | `sim-cli numerics` |
| `sizing(cfg, supply=None, vendor=None, series="", gearboxes=None, axes=False, motor_id=None, drives="paired", rank_by="cost", duties=None, path=None, path_file=None, time_optimal=False)` | jeder Katalogmotor auf dem Zyklus der Konfiguration, bestandene und billigste zuerst; `supply` eine Netzspannung des Katalogs (ohne Angabe `"400v"`), `vendor` die eines Herstellers oder `"all"` aller, mit den Spalten `vendor` und `supply`; `drives` `"paired"`, `"neighbours"` oder `"all"`, `rank_by` wie `--rank-by` (`"energy"`, `"cost=1,energy=0.5"`, ...), `duties` ein Lastmix als Liste von `(Config, Gewicht)`, die erste die Konfiguration, auf der gesucht wird. Die Spalten der breiten Tabelle: `rank`, `front`, `cycle_s`, `energy_j`, `thermal_utilisation`, `drive_current_utilisation`, `following_error_m`, `settling_error_m`, `inertia_ratio`, `failing` und `estimated` (Listen), `u_<prüfung>` je Prüfung (NaN, wo ein Kandidat sie nicht hat); mit `path` fährt jeder Kandidat statt des Zyklus die Bahn | `sim-cli search [--drives] [--rank-by] [--config --config --weights] [--path DATEI [--time-optimal]]` |
| `search_parts(cfg, kind)` | jedes Katalogteil einer Art (`coupling` Kupplung, `brake` Bremse, `pinion` Ritzel, `rack` Zahnstange, `valve` Ventil, `cup` Sauger, `ejector` Ejektor, `bearing` Lager, `chain` Kette, `scale` Längenmessgerät, `cable_chain` Energiekette, `buffer` Stoßdämpfer, `screw_bearing` Spindellager, `rope` Drahtseil, `pulley` Zahnriemenscheibe, `safety_device` Schutzeinrichtung, `safety_relay` Sicherheitsschaltgerät) auf diesem Zyklus, die bestandenen zuerst | `sim-cli search --part` |
| `why(cfg, lang="en")` | wohin die Zykluszeit geht (`shares`: `cause`, `segment`, `axis`, `seconds`), wie er steht (`base`), die einzelnen Änderungen, die helfen (`levers`, jede mit dem Zyklus danach und ihrer `config`), und `sentences` | `sim-cli why` |
| `explain(cfg, lang="en")` | die Formeln jeder Prüfung mit den Zahlen dieses Zyklus: `check`, `motor`, `value`, `limit`, `formula` und `limit_formula` (`text`, `numbers`, `terms`), `section`, `lines` | `sim-cli verdicts --explain` |
| `stand(cfg, table=[1.4, 0.6, 0.8], profile="8 80x80")`, `profile_choices(cfg, what="stand")` | die Stäbe des Gestells `members` als Spalten, `weight_kg`, `first_modes_hz` und seine `config`; jedes Profil des Katalogs dort oder als Träger, das leichteste zuerst | `sim-cli stand` |
| `capability(cfg, pose=None, lang="en")` | was die Motoren dort am Werkzeug können: je `quantity` (`velocity`, `acceleration`, `force`, `stiffness`) wie weit entlang `x`, `y`, `z`, das Kleinste (`least`) und Größte (`most`) in irgendeiner Richtung, und `sentences` | `sim-cli capability` |
| `cad(cfg, path, pose=None)` | die Körper der Maschine als STEP-, GLB- oder 3MF-Datei, je nach Endung; Hüllen, keine Fertigungszeichnung | `sim-cli cad` |
| `export(cfg, out, path=None, path_file=None, time_optimal=False, time=None, every=None, lang="en")` | die Maschine, ihr Zyklus oder ihre Ergebnisse für ein anderes Programm, je nach Endung von `out`: Excel, MuJoCo, ROS 2, KRL, RAPID oder G-Code ([Benutzerhandbuch](benutzerhandbuch.md#die-maschine-und-ihr-zyklus-für-andere-programme)); `path` ist der Text eines Wegs oder Programms statt des Zyklus; `ValueError` sagt, was das Format nicht fasst | `sim-cli export` |
| `linearise(cfg, pose=None, friction="none", path=None)` | die Mechanik als lineares Modell um die Ruhelage: `A`, `B`, `C`, `D` als Arrays, `states`, `inputs`, `outputs`, `drives`; `path` schreibt sie als .m oder .py | `sim-cli linearise` |
| `error_budget(cfg)` | woraus der Fehler des Werkzeugs am schlechtesten Halt und im schlechtesten Moment einer Fahrt besteht, je ein dict mit `total`, `rest`, `scatter`, `geometry` (was `[tolerances]` dort ausmachen, eine Standardabweichung, oder `None`) und `bars` (Spalten `cause`, `random`, `value`, `calculated`, `lever`, `factor`, `change`) | `sim-cli error-budget` |
| `learn(cfg, source="encoder", gain=0.7, cutoff_hz=100.0, passes=10, lang="en")` | der Fehler eines wiederholten Zyklus weggelernt: `passes` (Fehler aus Geber, Messsystem und Werkzeug), `best`, `floor`, `factor`, `table`, `verdicts` mit der Korrektur, `sentences` | `sim-cli learn` |
| `aas(cfg, shell, path, binaries=, fmi=2, lang="en")` | die Maschine als Verwaltungsschale mit ihrer FMU; `shell` der Text einer Schalendatei | `sim-cli aas` |
| `line(text, configs=None, folder=".", repeats=None, time_s=None, full_s=None, size=False, lang="en")` | mehrere Maschinen an denselben Bändern, aus dem Text einer Liniendatei: `loss`, `picks_per_min`, `made_per_min` (Mittelwert und die Enden seines 95-%-Bereichs, NaN bei nur einem Lauf), `quick` (`machines` mit ihren Zeitanteilen Arbeit, Störung, blockiert und wartend, Verfügbarkeit und OEE, `belts`, `buffers`, als Spalten), mit `full_s` auch `full` und `clearance_m`; mit `size` die probierten Linien `tried`, je mit `fits` (wahr, falsch oder `None`, wenn die Läufe es nicht entscheiden), und der Text der besten `line`. `configs` gibt Konfigurationen unter den Namen, die der Text als `machine` nennt | `sim-cli line` |
| `cell(text, configs=None, folder=".", time_s=None, report=None, lang="en")` | mehrere Roboter in einem Raum, aus dem Text einer Zellendatei: jeder Zyklus allein und mit dem Warten auf gemeinsame Zonen, der kleinste Abstand zweier Roboter mit dem Zeitpunkt; `rows`, `passed`, `notes` | `sim-cli cell` |
| `urdf_as_machine_file(text, name)` | der Text einer URDF-Datei als der einer Maschinendatei | `sim-cli urdf` |
| `use_catalog(catalog=None, *, extra=None)` | ein anderer Katalogordner und eigene Bauteile darüber; einmal, bevor ein Bauteil gesucht wird | `sim-cli --catalog`, `--catalog-extra` |
| `project_check(project, configs=None, folder=".", offer=None, path=None, lang="en")` | der Text einer Projektdatei: `variants`, jede mit `meets`, `failing_checks`, `requirements` (`value`, `ok`), `price` und `unpriced`; das Angebot für die Variante `offer` nach `path` geschrieben | `sim-cli project check`, `project offer` |
| `safety(config, stops=20, worst=True, bands=0, seed=1, report=None, lang="en")` | der Abstand einer Schutzeinrichtung (ISO 13855): `rows` (quantity, of, value, standard_error, unit, limit, ok, low, high), `passed`, `notes`; `worst`: vom längsten Halt innerhalb der Grenzen; `bands`: so viele Läufe über alles Unsichere ergeben `low` und `high`; `report` schreibt .pdf oder .html | `sim-cli safety` |
| `tolerances(config, poses=20, samples=2000, seed=1, report=None, lang="en")` | wie weit das Werkzeug durch Fertigungs- und Montagetoleranzen danebensteht (`[tolerances]`): Mittel, 95 % und 99,7 % je Pose und über den Arbeitsraum, dazu der Anteil jeder Toleranz, Form wie bei `safety` | `sim-cli tolerances` |
| `stopping(config, category=None, stops=20, worst=True, bands=0, seed=1, report=None, lang="en")` | Zeit und Weg eines Stopps, Form wie bei `safety` | `sim-cli stop --worst` |
| `electrics(config, bands=0, seed=1, report=None, lang="en")` | Motorleitungen, Spannungsabfall, Einspeisung, Schutzschalter, Kurzschluss, Oberschwingungen und Schrankwärme, Form wie bei `safety` | `sim-cli electrics` |
| `supply_networks(config, bands=0, seed=1, report=None, lang="en")` | das Netz und das 24-V-Netz über der Zeit: Einbruch, Ausfall, Kurzschlüsse, Netzteil, Sicherungen, Bremsen, Form wie bei `safety` | `sim-cli networks` |
| `performance_level(config, report=None, lang="en")` | Performance Level der Stoppfunktion (ISO 13849-1:2023), verlangt und erreicht, Form wie bei `safety` | `sim-cli performance` |
| `contact_limits(config, bands=0, seed=1, report=None, lang="en")` | wie schnell das Werkzeug einen Menschen treffen darf, je Körperregion über den Zyklus, und die Zykluszeit, wenn er daran gehalten wird (eine Abschätzung), Form wie bei `safety` | `sim-cli contact` |
| `strength(config, report=None, lang="en")` | Stäbe, Schweißnähte, Schrauben und Gestell unter den Kräften des Zyklus, Form wie bei `safety` | `sim-cli strength` |
| `coupled_margins(config, report=None, lang="en")` | die Stabilität aller Regelkreise zusammen, Form wie bei `safety` | `sim-cli coupled-margins` |
| `left_out(config, lang="en")` | die Effekte der wirklichen Maschine, die die Konfiguration abgeschaltet hat: `effect`, `size`, `unit`, `share` und `text`; NaN, wo sich in Ruhe keine Größe ausrechnen lässt | was `sim-cli verdicts` zuletzt ausgibt |
| `full_physics(config, report=None, lang="en")` | der Zyklus mit allen physikalischen Effekten: jede Zeile hat zusätzlich `before` und `note` | `sim-cli full-physics` |
| `config.named_files()`, `named_files(text)` | die Dateien, die eine Konfiguration nennt (Schlüssel auf `_file`), als (Schlüssel, Name); mit einem TOML-Text, ohne sie zu öffnen | |
| `config.made_with()`, `build()` | worauf ein Ergebnis beruht: `version`, `commit` und `modified` des Programms, die Prüfsummen von Konfiguration und Katalog, `assumed`; jedes Ergebnis einer Konfiguration trägt es als `result.made_with` | `sim-cli --version`, die Datei `<out>.source.toml` |
| `calibration_poses(config, poses=40)`, `calibrate(config, table, known_frame=False, report=None, lang="en")` | die Tabelle der zu messenden Posen; aus der ausgefüllten die echten Maße und Nullpunkte, und `config` damit | `sim-cli calibrate` |
| `measuring_runs(config, folder, lang="en")`, `measure(config, trace_file=, checks=(), map_file=None, report=None, lang="en")` | Messfahrten und Anleitung; wie genau das Modell vor und nach dem Abgleich ist, und `config` mit den abgeglichenen Werten | `sim-cli measure` |
| `cad_solids(path)`, `from_cad(path, plan, machine_file)` | die Körper einer STEP-Datei mit den Achsen ihrer Flächen, mit einer `UserWarning`, wenn die Datei keine Längeneinheit nennt; Maschinendatei und Netze aus dem Text eines Plans | `sim-cli from-cad` |
| `best_order(cfg)`, `best_place(cfg, goal="cycle")` | die beste Reihenfolge `order` mit `ways_before_s`, `ways_after_s` und `proven`; die probierten Lagen `places` als Spalten und die Zeile der besten (`best`); jeweils mit `config` | `sim-cli order`, `sim-cli place` |
| `design(task, machines=None, supply="400v", series="", gearboxes=None, prices=None, quick=False, seed=1, lang="en")` | eine Maschine für eine Aufgabe (der Text einer Aufgabendatei): `proposals` (`lightest`, mit Preisen `cheapest`, `fastest`, `economical`, jeder mit `config`; None, wo nichts sie schafft), `near`, `ruled_out`, `failed`, `sentences` | `sim-cli design` |
| `sweep(cfg, motor=0, from_hz=5.0, to_hz=500.0, count=120, amplitude=None)` | der Frequenzgang vom Moment eines Motors zu seiner Drehzahl: `frequency_hz`, `gain_rad_s_per_nm`, `phase_deg` und `left_out_hz`, die ausgelassenen Frequenzen, wo die Maschine dorthin gedriftet ist, wo ihr Modell keine Antwort hat, oder nie eingeschwungen ist | `sim-cli sweep` |
| `optimise(cfg, runs=40, nominal=False, worst=False, pareto=False, path=None, path_file=None, time_optimal=False)` | ein kürzerer Zyklus, der jedes Prüfurteil besteht: `cycle_s`, `dwell_error_peak_m` und `dwell_angle_error_peak_rad` als (vorher, nachher), `runs`, `changes` (Spalten `setting`, `before`, `after`), `robust` (was die Bänder kosten, oder None), mit `pareto` die Front als Spalten; mit `path` wird statt der Zykluszeit die Zeit der Bahn verkürzt | `sim-cli optimise [--path DATEI [--time-optimal]]` |
| `fit(cfg, trace_file=, map_file=, stiffness=False, stiffness_key=, sweep_file=, sweep_motor=0, amplitude=)` | was ein gemessener Trace oder Frequenzgang über die Konfiguration sagt: `quantity`, `of`, `config`, `fitted`, `standard_error` (NaN, wo die Kommandozeile die Zelle leer lässt), `advice`, was zu ändern ist, und `errors` (siehe unten); wo die Spur die Nutzlast aufnimmt oder ablegt, auch die Zeilen `payload_step_s` und `payload_factor_change` (bei einer Gelenk-Anpassung `payload_step_s`), wie die Kommandozeile sie schreibt | `sim-cli fit` |
| `identify(trace_file=, map_file=, config=, motor=0, from_hz=, to_hz=, step_from=, step_to=, motor_inertia=, sweep_file=)` | der Antriebsstrang eines Motors aus seinem eigenen Trace: `quantity`, `of`, `value`, `standard_error`, `ci95_low`, `ci95_high`, `notes` (was der Trace nicht sagen konnte), `overlay` (gemessene und modellierte Signale mit `time`) und `errors` | `sim-cli identify [--overlay]` |
| `step(cfg, axis_index=0, size=0.001, time=0.5)` | die Antwort einer Achse auf einen Sollwertsprung: `time_s`, `setpoint`, `response` sowie `rise_time_s`, `overshoot`, `settling_time_s` | `sim-cli step` |
| `bode(cfg, axis_index=0, from_hz=1.0, to_hz=200.0, count=40, amplitude=0.0005)` | der Frequenzgang des geschlossenen Lagekreises einer Achse: `frequency_hz`, `gain`, `gain_db`, `phase_deg` | `sim-cli bode` |
| `tuning(cfg, size=0.001, amplitude=0.0005)` | je Achse `rise_time_s`, `overshoot`, `settling_time_s`, `bandwidth_hz` (NaN, wo die Antwort bis 200 Hz über -3 dB bleibt) | `sim-cli tuning` |
| `margins(cfg, bands=False)` | je Lauf und Motor `crossover_hz`, `phase_margin_deg`, `gain_margin_db`, `peak_sensitivity`, `peak_frequency_hz`, `ok` des Drehzahlreglers; `crossover_hz` und `phase_margin_deg` sind NaN, wo der Kreis im Band keinen Durchtritt der Verstärkung hat (nicht messbar; die Befehlszeile lässt die Zellen leer), und `ok` ist dann nur das der Amplitudenreserve | `sim-cli margins [--bands]` |
| `modes(cfg, axis_index=0, points=21)` | die Eigenformen über den Hub einer Achse: `position`, `mode<i>_hz`, `mode<i>_damping` (NaN, wo eine Stelle keine hat) und `mode<i>_small_hz`, wo die Eigenformen der Maschine bei kleiner Amplitude andere sind (die Hysteresesteifigkeit K1 + sigma eines Getriebes, das Delta mit 3 Achsen) | `sim-cli modes` |
| `sensitivity(cfg, delta=0.2, groups=None)` | jeder Parameter an seinem unteren und oberen Wert, stärkster zuerst: `parameter`, `value`, `low`, `high`, die relativen Änderungen von Spitzen- und Effektivmoment und Zykluszeit, die kleinste Riemenspannung | `sim-cli sensitivity [--group G]` |
| `global_sensitivity(cfg, method="morris", samples=None, seed=1, groups=None, results=None)` | alle Werte aus `[bounds]` zugleich, je Ergebnis nach Einfluss geordnet: `result`, `rank`, `parameter` und `mu_star`, `mu`, `sigma` (Morris) oder `first`, `first_low`, `first_high`, `total`, `total_low`, `total_high` (Sobol) | `sim-cli sensitivity --method morris\|sobol` |
| `posterior(cfg, trace_file=, parameters=, map_file=None, walkers=None, steps=200, seed=1, predict=0)` | was eine Aufzeichnung über unsichere Werte sagt, als Wahrscheinlichkeiten; `parameters` gibt jedem Pfad seinen unteren und oberen Wert: `rows` (`parameter`, `config`, `low_5`, `median`, `high_95`, `learned`), `draws`, `effective`, `accepted` und mit `predict` `results` (`result`, `low_5`, `median`, `high_95`, `holds`) | `sim-cli posterior` |
| `replay(cfg, trace_file=, map_file=None)` | die Sollwerte eines Traces durch den Simulator: je Motor Moment und Schleppfehler auseinander (Effektivwert, Spitze) und `overlay`, gemessen und simuliert nebeneinander | `sim-cli replay [--out DATEI]` |
| `compare(cfg, effect=, signals=None)` | der Zyklus mit `effects.<effect>` an und aus: `time`, `<id>.on`, `<id>.off` und `differences` (`signal`, `unit`, `peak_difference`, `rms_difference`) | `sim-cli compare [--differences DATEI]` |
| `report(cfg, path, bands=False, lang="en", numerics=False)` | der Auslegungsbericht als PDF (ein Pfad auf .pdf) oder HTML (.html, .htm); gibt zurück, ob jede Prüfung bestand | `sim-cli report` |
| `check_dataset(path)` | was einen Datensatz-Ordner vom Veröffentlichen abhält, ein Text je Problem; leer: bereit | `sim-cli check-dataset` |
| `fmu(cfg, path, binaries=[...], fmi=2, lang="en")` | die Maschine als FMU nach FMI 2.0 oder 3.0 ([FMI](fmi.md)) mit den genannten sim-fmi-Binärdateien (`cargo build -p sim-fmi --release` baut die dieser Plattform) | `sim-cli fmu [--binary DATEI]` |
| `diagnose(cfg, report=None, lang="en")` | welches Signal die Einträge `[[fault]]` der Konfiguration am besten zeigt und wo darin man hinsehen muss, aus dem Zyklus mit ihnen und ohne sie: `signals`, `place`, `expected`, `sentences`; eine Aufzeichnung wird nicht gelesen | `sim-cli diagnose` |
| `workspace(cfg, z=None, points=61, report=None, lang="en")` | wohin eine Parallelmaschine auf einem Schnitt kommt: `condition` und `acceleration_m_s2` je Knoten (y zuerst), und über den Verfahrbereich `reached_share`, `worst_condition`, `least_acceleration_m_s2` | `sim-cli workspace` |
| `parts(cfg, prices=None, report=None, lang="en")` | die Katalogteile der Konfiguration mit Anzahl, `mass_kg` (NaN, wo unbekannt), dem Geschätzten (`estimated`) und mit dem Text einer Preisliste ihrem `price` und, wo die Liste es hat, `co2_kg`; `total` nennt, wem Masse, Preis oder CO2-Wert fehlt | `sim-cli parts` |
| `transmission(cfg, key="gearbox.ratio", low=None, high=None, count=9, gearboxes=None)` | Übersetzung oder Scheibenradius über einen Bereich, jeder Wert auf dem Zyklus, mit `best` und dem klassischen Wert `classic` (kleinstes Moment je Beschleunigung) | `sim-cli transmission` |
| `compare_kinematics(task, machines, supply=, vendor=, series="", gearboxes=, drives="paired", rank_by="cost")` | eine Aufgabe (Text einer Aufgabendatei) auf mehreren Maschinen (IDs oder Konfigurationen), auf jeder der Katalog durchsucht | `sim-cli compare-kinematics` |
| `tune(cfg, phase_margin_deg=None, gain_margin_db=None, notch=True)` | je Motor die größte Drehzahlverstärkung, die die Reserven an jeder Pose des Zyklus hält, die Sperrfilter und die abgestimmte `config` | `sim-cli tune` |
| `parameters(cfg, family=None)` | die Antriebseinstellungen mit dem zugehörigen SINAMICS-Parameter | `sim-cli parameters` |
| `upgrade_text(text)` | die Datei einer früheren Version, wie diese sie hat, und was sich geändert hat | `sim-cli upgrade` |

`path` und `trajectory` nehmen den Text einer Bahn- oder Trajektoriendatei (Formate: `sim_components::path`), keinen
Dateinamen: `ks.analyze(cfg, path=open("pick.path").read())`. Eine abgelehnte Konfiguration, ein abgelehnter Befehl oder
eine abgelehnte Bahn oder ein abgelehnter Trace löst `ValueError` mit der Meldung des Simulators auf Englisch aus; eine
unbekannte Maschine oder ein mit `cfg[pfad]` gelesener unbekannter Schlüssel `KeyError`; eine Ganzzahl über 64 Bit, mit
`cfg[pfad] = wert` gesetzt, `OverflowError` (die Ganzzahlen von TOML haben 64 Bit; vor dem 14. November 2026 wurde sie
stillschweigend eine Gleitkommazahl). `trace_file`, `map_file` und `sweep_file` nehmen Dateinamen, wie die
Kommandozeile. `run` rechnet höchstens 1e8 Grundschritte und tastet höchstens 2,5e8 Werte ab (2 GB Arrays); ein längerer
Lauf löst sofort `ValueError` aus, statt zu hängen oder den Speicher zu erschöpfen: `every` erhöhen oder in Stücken
rechnen.

Eine Änderung der Konfiguration wird geprüft wie eine Konfigurationsdatei: ein Schlüssel, den die Standardkonfiguration
der Maschine nicht hat, wird mit Namen abgelehnt.

`fit` und `identify` rechnen mehrere Anpassungen, und eine kann nichts finden (ein gemessener Frequenzgang ohne Resonanz,
ein Trace ohne Nachschwingen nach `step_from`, kein Zweimassenmodell). Die Kommandozeile schreibt, was die anderen
fanden, und scheitert dann; diese beiden Funktionen geben zurück, was die anderen fanden, und führen jede Anpassung ohne
Ergebnis in `ergebnis["errors"]` auf (ihre Zeilen fehlen in der Tabelle). Prüfen Sie die Liste: leer heißt, jede
verlangte Anpassung ist da. Was jede Anpassung am Start hindert (eine abgelehnte Konfiguration, eine unlesbare Trace-
oder Frequenzgangdatei), löst weiter `ValueError` aus.

## Fehler

`ks.faults(config)` listet jeden Fehler, den die Maschine annimmt, mit den Spalten `part`, `kind`, `ok` und `reason`
(warum eine Konfiguration ihn nicht annimmt: ein einzuschaltender Effekt, fehlende Konfigurationswerte oder ein nicht
modellierter Ausfall). Eingespeist wird einer über die Konfiguration, wie `--fault` auf der Kommandozeile:

```python
cfg["fault"] = [{"part": "motor.m", "kind": "magnet_loss", "severity": 0.5, "start_s": 0.2, "ramp_s": 0.1}]
```

`ks.fault_run(cfg, cycle=True, time=2.0)` rechnet ihn, und `Sim.fault_report()` berichtet über einen schrittweisen Lauf:
je Fehler die Schwere jetzt (`severity`), `begun` und, wo die Antriebsüberwachung (`effects.drive_monitoring = true`)
nach seinem Beginn auslöste, `detected_by`, `detected_motor` und `detected_after_s`. Der MCP-Server hat dasselbe als
`list_faults`, `inject_fault`, `clear_faults` und `run_with_faults` ([MCP-Server](../mcp.md), englisch).

Fehler eines Teils und einer Art in der Liste (und die von `[maintenance]`) wirken zusammen, gleich in welcher
Reihenfolge. `Sim.inject_fault(part, kind, severity)` speist einen ab jetzt in einen schrittweisen Lauf ein; er ersetzt
den früher so eingespeisten Fehler seines Teils und seiner Art, derselbe Aufruf noch einmal addiert sich also nicht, und
Schwere 0 hebt ihn auf; die eigenen Fehler der Konfiguration bleiben, wie sie sind (`fault[].injected` in der
[Konfigurationsreferenz](../config-reference.md#fault-fault_options-and-fault_law), englisch). Das MCP-`inject_fault`
fügt dagegen der Liste der Sitzung hinzu, wie `--fault`: Seine Fehler wirken zusammen, eine Wiederholung verstärkt also,
und Schwere 0 hebt nichts auf (`clear_faults` schon).

### Datensätze von Fehlern

`ks.fault_dataset(cfg, "ordner", draws=10, severities=[0.5, 1.0])` schreibt beschriftete Aufnahmen, um eine Fehlererkennung zu
trainieren und zu prüfen, dasselbe wie `sim-cli faults MASCHINE --dataset ORDNER` (die Dateien und worauf zu achten ist, stehen im
[Benutzerhandbuch](benutzerhandbuch.md#fehler-und-verschleiß-einspeisen)). Es fährt jeden Fehler aus `cfg["fault"]`, ohne einen jeden, den die
Konfiguration annimmt, auf `draws` Maschinen, die aus den `[bounds]` der Konfiguration gezogen sind. Zurück kommt, wie viele Aufnahmen
es sind (`runs`), wie viele eine gezogene Maschine nicht annahm (`refused`), wie viele den Fehler in keinem Messwert zeigen (`unseen`)
und wie viele Fehlerarten die Konfiguration nicht annimmt (`left_out`).

`crates/sim-py/examples/fault_detection.py` lehrt einen Nächster-Nachbar-Klassifikator, allein mit NumPy, an zwei Dritteln der Maschinen
und prüft ihn an den übrigen: Bei sechs Fehlern und gesunden Maschinen benennt er 79 % von 28 Aufnahmen der Einzelachse richtig, Raten
träfe 14 %. Die starken findet er immer; einen falschen Stromsensor und eine wärmere Wicklung hält er in der Hälfte der Fälle für eine
gesunde Maschine, denn sie ändern die Messwerte weniger, als sich eine Maschine von der nächsten unterscheidet.

## Eigenen Regler prüfen

`ks.Sim(cfg)` ist eine Simulation, die man selbst weiterschaltet, sodass ein in Python geschriebener Regler den Kreis
über die simulierte Mechanik schließt:

```python
sim = ks.Sim(cfg)                      # in Ruhe in der Startpose, Antriebe an, jeder Motor in Lageregelung
out = sim.step(torque=[0.3])           # ein Takt (sim.cycle = profile.setpoint_interval_s) in Momentenregelung, N m je Motor
out = sim.step(velocity=[20.0], time=0.001)   # 1 ms in Drehzahlregelung, rad/s je Motor
out = sim.step(setpoint=[0.5])         # Lageregelung: ein Sollwert je Werkzeugachse, interpoliert wie von einer SPS
out["motor.a.angle"], out["motor.a.speed"], out["motor.a.current"]   # jedes Signal am Ende des Schritts
sim.signals(), sim.time, sim.dt, sim.modes   # ["torque"], ...
sim.analyze()                          # die Spalten von ks.analyze über den Lauf seit dem Start oder reset()
sim.verdicts()                         # die Urteile über diesen Lauf: check, motor, value, limit, ok
sim.stop(1)                            # ein Stopp der Kategorie 1 (0: Moment aus, 2: bremsen und halten); step() führt ihn aus
sim.enable()                           # die Antriebe wieder ein
sim.reset()
```

`ks.Sim(cfg, max_points=100_000)`: Die Betriebspunkte, die `sim.analyze(points=True)` liefert, werden je Motor auf
höchstens `max_points` begrenzt und gleichmäßig über den Lauf ausgedünnt (der erste bleibt), sodass ein Lauf
beliebiger Länge begrenzten Speicher braucht. Jedes Urteil und jede Spalte von `analyze` wird aus jedem
Millisekunden-Takt gezählt, ausgedünnt oder nicht.

Die Betriebsarten sind die eines Servoantriebs: In Momentenregelung ersetzt das eigene Moment den Ausgang des
Drehzahlreglers, in Drehzahlregelung die eigene Drehzahl den des Lagereglers; in beiden durchläuft es weiter
Momentenfilter, Momentengrenze und Totzeit des Antriebs, den Stromregler, die Wicklung und den Zwischenkreis. Ein Moment
über der Grenze wird also begrenzt, und Strom, Spannung und Wicklungstemperatur sind wie echt. Ein Schritt ohne
`torque`, `velocity` und `setpoint` behält Betriebsarten und Sollwerte. Ein Wechsel lässt das Moment nicht springen, wo
die Regler des Antriebs übernehmen (ihr PI beginnt beim zuletzt verlangten Moment); ein Sollwert oder ein anderer Befehl
an die Steuerung wird abgelehnt, solange ein Antrieb nicht in Lageregelung ist, und ein Sollwert setzt jeden Antrieb
wieder in Lageregelung. [FMI-Export](fmi.md#eigener-regler-momenten--und-drehzahlregelung) hat die Einzelheiten; sie sind
dieselben.

`analyze()` und `verdicts()` beurteilen den Lauf des eigenen Reglers, wie `ks.analyze` und `ks.verdicts` den
eingebauten Antrieb im Zyklus beurteilen: Spitzen- und Effektivmoment, thermische Auslastung, Wicklungserwärmung,
Energie und Zwischenkreis, die Prüfungen von Getriebe und Riemen. "cycle_s" ist die gelaufene Zeit. Bahn- und
Folgefehler dort sind gegen den Plan der Steuerung gemessen, der stillsteht, während man selbst regelt: Das Folgen der
eigenen Sollwerte selbst beurteilen.

`crates/sim-py/examples/own_controller.py` ist ein ausgearbeitetes Beispiel: Es misst das Trägheitsmoment am Motor mit
zwei Momenten (2,311e-4 kg m^2 an der Riemenachse; von Hand 6,208 kg mit dem Riemen (0,0198944/5)^2 + 2e-5/25 + 0,43e-4 +
0,423e-4 = 1,844e-4, was es ohne Reibung, Verluste und Riemendehnung liest: die Reibung und das Leerlaufmoment des
Getriebes sind in den beiden Läufen verschieden, und der Riemen dehnt sich), legt einen PD auf den Motorwinkel für 20 Hz aus, rechnet ihn mit 1 kHz auf der Fahrt, die die eingebaute
Kaskade fährt, und gibt Last und nicht bestandene Prüfungen beider Läufe aus. Der PD braucht etwa das Effektivmoment der
Kaskade (0,263 gegen 0,265 N m) und bleibt ohne Integrator 0,007 rad vor dem Ziel an der Führungsreibung stehen.

`sim.readings()` gibt mit denselben Namen, was die Antriebe messen: den Winkel des Gebers mit Rauschen, Strichen und Fehlern, die
gefilterte Drehzahl, den Strom der Stromsensoren. `sim.signals()` hat die wahren Werte, die ein Regler an der echten Maschine nicht hat.
`sim.axes` und `sim.motors` nennen die Bereiche der Achsen und das höchste Moment und die höchste Drehzahl der Motoren, `sim.enabled`
sagt, ob ein Antrieb ausgelöst hat. `cfg.drawn(seed)` ist eine andere Maschine derselben Art: jeder Wert aus `[bounds]` zufällig
zwischen seinen Grenzen gezogen.

## Einen Regler lernen lassen

Mit dem Extra `gym` (`pip install "kinematics-sim[gym]"`) ist jede Maschine eine Umgebung für
[Gymnasium](https://gymnasium.farama.org), die Schnittstelle der gängigen Bibliotheken für bestärkendes Lernen:

```python
import gymnasium
import kinematics_sim.gym

env = gymnasium.make("kinematics_sim/Motion-v0", config="single-axis")   # oder eine ks.Config
obs, info = env.reset(seed=1)
obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
```

Eine Episode ist eine Fahrt, geplant mit den Grenzen der Konfiguration, von der Startlage zu einem zufälligen Ziel innerhalb von `reach`
(0,2: ein Fünftel des Bereichs jeder Achse nach beiden Seiten); `reset(options={"target": [...]})` gibt eines vor. Der gelernte Regler
bewegt die Motoren über ihre Antriebe:

| | je Motor |
| --- | --- |
| Aktion, −1 bis 1 | der Anteil am höchsten Moment (`action="torque"`) oder an der höchsten Drehzahl (`"velocity"`), gehalten für einen `cycle` (Vorgabe: der der Konfiguration) |
| Beobachtung | der Winkel bis zum Sollwert, in Einheiten dessen, was der Motor in 10 ms bei höchster Drehzahl dreht; seine Drehzahl; die Drehzahl des Sollwerts jetzt und einen Schritt weiter; die letzte Aktion |
| Belohnung je Schritt | das Mittel von exp(−(Winkel bis zum Sollwert)²) weniger `effort` (0,05) mal das mittlere Quadrat der Aktion: höchstens 1 |
| Endet vorzeitig | wo ein Antrieb auslöst oder ein Motor mehr als `lost` (20) Einheiten daneben liegt |

Was es von einem Spielzeug unterscheidet: Winkel und Drehzahl sind die Messwerte der Antriebe, nicht die Wahrheit; das Moment geht durch
Grenze, Stromregler, Wicklung und Zwischenkreis des Antriebs; und mit `vary=True` (der Vorgabe) läuft jede Episode auf einer anderen
Maschine aus `[bounds]`, geplant mit der nominalen, sodass der Regler mit dem zu leben lernt, was an der echten Maschine nicht bekannt
ist. Ein Seed gibt dieselbe Episode wieder. Das Modell beweist nicht, dass ein gelernter Regler sicher ist: an der echten Maschine mit kleinem
Moment und kleiner Drehzahl beginnen, mit ihrer eigenen Überwachung eingeschaltet.

`crates/sim-py/examples/learn_motion.py` lernt die Momentenregelung einer Maschine allein mit NumPy (die Kreuzentropie-Methode auf einem
linearen Regler). An der Einzelachse kommt es in fünf Runden von einer Belohnung von 0,40 (Stillstand) auf 0,99 und mehr, auf Maschinen
und mit Zielen, die es nicht gesehen hat.

## Parameterstudien

Jeder lange Aufruf gibt Pythons globale Interpretersperre frei, so dass ein Thread-Pool mehrere auf allen Prozessoren
rechnet:

```python
from concurrent.futures import ThreadPoolExecutor

def peak(mass):
    c = cfg.copy()
    c["mass.payload_kg"] = mass
    return ks.analyze(c)["peak_torque_nm"].max()

with ThreadPoolExecutor() as pool:
    peaks = list(pool.map(peak, [1.0, 2.0, 4.0, 8.0]))
```

`crates/sim-py/examples/parameter_sweep.ipynb` ist ein durchgerechnetes Beispiel: die Nutzlast des T-Portals von 0,5 kg
bis 8 kg, Spitzen- und Effektivmoment, thermische Auslastung und die Prüfurteile je Masse, und die Signale eines Laufs
als DataFrame. Die Testsuite führt es von oben bis unten aus.

## Einen langen Aufruf abbrechen

Ein `Job` zählt die Läufe der Analysen, die in ihm aufgerufen werden, und stoppt sie von einem anderen Thread aus (der
MCP-Server tut das, wenn ein Aufruf die Zeit überschreitet). `job.cancel()` startet keinen neuen Lauf; `job.run` löst
`kinematics_sim.Cancelled` (eine `Exception`) aus, sobald die laufenden Läufe zu Ende sind:

```python
import threading

job = ks.Job()
t = threading.Thread(target=lambda: job.run(lambda: ks.verdicts(cfg, bands=True, samples=2000)))
t.start()
print(job.done, "of", job.total)  # fertige Läufe, bisher geplante Läufe (spätere Stapel kommen dazu)
job.cancel(); t.join()            # job.run in diesem Thread hat ks.Cancelled ausgelöst
```

Jede Funktion, die der Aufruf in diesem Thread aufruft, gehört zum Job; löst sie etwas anderes aus, bleibt ihr Fehler. Ein Job, der vor `run` abgebrochen wird, beendet den ersten Stapel
sofort. Aufrufe ohne Job laufen wie bisher zu Ende.

## Tests

```bash
cargo build -p sim-cli -p sim-fmi --release   # die Tests vergleichen damit
pip install "pytest==9.2.0" pandas matplotlib nbformat nbclient ipykernel
pytest crates/sim-py/tests
```

Die Suite prüft die Maschinenliste, das Lesen, Setzen und Ablehnen von Konfigurationswerten, den TOML-Rundweg, `run`
gegen `sim-cli run` (gleiche Abtastwerte auf 1e-8), `analyze` und `verdicts` gegen die Kommandozeile, dass eine schwerere
Nutzlast mehr Moment braucht, die Reihenfolge der Auslegungstabelle, dass zwei Threads dasselbe Ergebnis bekommen, und
das Notebook. 11 Tests bestehen unter Windows mit CPython 3.14 (13. November 2026). Hinzugekommen am 14. November 2026:
ein Lauf einer Maschinendatei gegen `sim-cli run --machine-file`, ihre Ablehnungen, `sweep`, `optimise`, `fit` und
`identify` gegen die Kommandozeile auf einem Durchlauf des Zyklus, der Überlauf von 2^63 (eins mehr als die größte
64-Bit-Ganzzahl) und die Grenze für `run(time=1e12)`; diese 10 bestehen unter Windows mit CPython 3.14.

Später am selben Tag hinzugekommen, jeweils gegen die Kommandozeile auf einer mitgelieferten Konfiguration: `step`,
`bode`, `tuning`, `margins`, `modes`, `sensitivity`, `replay` (mit Overlay), `compare` (mit Differenzen), `report`
(dasselbe HTML), `check_dataset`, `fmu` (dieselben Bytes der FMU, FMI 2.0 und 3.0), `verdicts` an der ungünstigsten
Ecke, `sizing` eines Motors einer Maschinendatei und nach Hersteller sowie `fit` und `identify` mit einem Frequenzgang
ohne Resonanz (dieselben Zeilen, die die Kommandozeile vor dem Scheitern schreibt, und der Fehler in `errors`); diese 13
bestehen unter Windows mit CPython 3.14 in 19 Minuten, die meiste Zeit für die Suche der ungünstigsten Ecke und die
Auslegung.

## Nicht abgedeckt

Was die Kommandozeile neben ihrer Tabelle auf den Fehlerkanal schreibt (der Abstand einer geplanten Bahn zu Hindernissen,
der thermische Start des gemessenen Durchlaufs, die Picks des Förderbands, Zeit und Zahl der Suche, die Abweichung einer
geplanten Bahn), hat keinen Platz in den Ergebnissen. Die Tabellen `--breakdown` und `--budget` von `analyze`, das TOML des
neuen Zyklus von `optimise` und `--robust` von `search` haben kein Argument. `sim-cli component` und `sim-cli milling` haben keine Funktion: Sie lesen eine Studiendatei. `path=` nimmt den Text; `path_file=` sagt, wie die
Datei heißt, und daran wird ein G-Code-, KRL-, RAPID- oder Roboter-CSV-Programm von einer Bahndatei unterschieden. `fmu`
braucht die genannten sim-fmi-Binärdateien. Fehlermeldungen gibt es nur auf Englisch; die Texte in Ergebnissen kommen in der
Sprache von `lang`.
