# Anbindungen: CAD, FreeCAD, Onshape und der Auslegungsbericht

Der Simulator legt eine Maschine anhand einer Konfigurationsdatei aus. Diese Seite beschreibt, wie Werte aus dem
CAD in diese Datei kommen und wie die Bewertungen als Dokument herauskommen, das ein Kunde unterschreibt. Die
englische Fassung ist [../integrations.md](../integrations.md).

| Teil | Ort | Stand |
|---|---|---|
| STEP → Masse, Schwerpunkt, Trägheit → Konfiguration | `tools/cad/step_mass.py` | fertig, getestet |
| FreeCAD-Makro: Teile markieren, exportieren, Auslegung prüfen | `tools/cad/SimSizing.FCMacro` | fertig, ohne Oberfläche getestet und einmal in der Oberfläche |
| Onshape-Masseneigenschaften → Konfiguration | `tools/cad/onshape_mass.py` | Prototyp: Offline-Weg getestet, API-Weg ungetestet |
| Auslegungsbericht, PDF und HTML | `sim-cli report`, Knopf „Auslegungsbericht…“ in der App | fertig, getestet |

## Woher ein Wert kommt

Jeder Wert einer Konfiguration kann in einem Kommentar direkt darüber sagen, woher er kommt. Jede Zahl einer
mitgelieferten Konfiguration tut es (der Test `every_number_says_where_it_comes_from`):

- `# [catalogue] …` aus einem Herstellerdokument gelesen;
- `# [derived] …` aus gedruckten Werten berechnet, mit der im Kommentar genannten Formel, etwa die Wicklung eines 1FK2;
- `# [estimate] …` nicht veröffentlicht, unsere Schätzung (mit unterem und oberem Wert in `[bounds]`);
- `# [cad] <Quelle>: m=…, COM=(…) m, I_com=[[…]] kg m2` von den Werkzeugen unten aus einem CAD-Modell berechnet;
- `# [chosen] …` eine Entscheidung der Konstruktion: Geometrie, Aufgabe, Grenzen und Verstärkungen der Maschine;
- `# [requirement] …` was von der Maschine verlangt wird, etwa `ratings.required_life_h`: ein Urteil darauf heißt `fixed`;
- das Wort „placeholder“ im Kommentar: ein Platzhalter, bis das Teil gewählt ist.

Eine Markierung gilt für die Schlüssel direkt darunter, bis zu einer Leerzeile oder dem nächsten Kommentar, so dass
eine Gruppe von Werten eine Markierung teilt; eine `[cad]`-Zeile, die die CAD-Werkzeuge je Schlüssel schreiben, gilt
nur für den Schlüssel darunter. Eine Markierung im Kommentar am Ende der Zeile eines Schlüssels gilt für diesen. Eine
Markierung direkt über oder hinter einer Tabellenüberschrift (`[mass]`) gilt für jeden Schlüssel der Tabelle ohne
eigene. Stehen in einem Kommentarblock Markierungen auf mehreren Zeilen, zählt die dem Schlüssel nächste Zeile; nennt
eine Zeile zwei („[catalogue] … its efficiency [estimate]“), werden beide angegeben, und ihr Wortlaut sagt, welcher
Wert welcher ist. Ein Wert in einer Inline-Tabelle (`mass = { … }`) bekommt keine Markierung. Eine
Liste hat eine Markierung, eine Liste von Tabellen (`[[cycle.segment]]`) je Schlüssel alle, die er in der Liste
hat. Der Auslegungsbericht führt jede Eingabe mit ihrer Quelle auf und zählt, wie viele Zahlen der
Konfiguration welche haben (`counts`); neben einem Ergebnis stehen die Anzahlen je Quelle in `<Datei>.source.toml`.

## Rollen: welches Teil wohin gehört

Teile werden mit einer Rolle markiert. Mehrere Teile einer Rolle werden zusammengefasst: Massen addiert, ein
gemeinsamer Schwerpunkt, die Trägheitstensoren mit dem Satz von Steiner dorthin verschoben.

| Maschine | `carriage` | `arm` | `payload` |
|---|---|---|---|
| `t-gantry` | `mass.carriage_kg` | `mass.z_axis_kg` | `mass.payload_kg` |
| `single-axis` | `mass.carriage_kg` | — | `mass.payload_kg` |
| `delta-d3` | `mass.platform_kg` | `mass.upper_arm_kg`, `upper_arm_cg_m`, `upper_arm_inertia_kgm2` | `mass.payload_kg` |

Delta-Oberarm: einen Oberarm so modellieren, dass seine Schulterachse auf der x-Achse des CAD durch den Ursprung
liegt. `upper_arm_cg_m` ist der Abstand seines Schwerpunkts von dieser Achse, `upper_arm_inertia_kgm2` seine
Trägheit um sie.

Geschrieben werden nur Werte in `[mass]`. Der volle Tensor und der Schwerpunkt stehen im `[cad]`-Kommentar; die
Modelle nutzen heute nicht mehr davon (zum Beispiel wird `geometry.z_com_drop_m` des T-Portals nicht aus dem CAD
gesetzt). Zwei Dinge überlassen die Werkzeuge Ihnen: `[bounds]` eines Werts, der nun aus dem CAD kommt, bleiben, wie
sie waren, so dass `--bands` ihn weiter über den Bereich der alten Schätzung variiert (enger fassen oder entfernen);
und die `upper_arm_*`-Werte des Deltas sind der Arm ohne Ellbogenblock, der in `mass.elbow_kg` steht: den
Ellbogenblock nicht markieren, sonst zählt er doppelt.

## (a) STEP-Dateien

OpenCascade kommt von PyPI (`cadquery-ocp`, mit Wheels für Python 3.10 bis 3.14):

```bash
.venv/Scripts/python -m pip install cadquery-ocp
```

```bash
python tools/cad/step_mass.py MODELL.step --map tools/cad/example-map.toml --machine t-gantry --out cad.toml --report
```

```bash
sim-cli verdicts t-gantry --config cad.toml
```

Die Zuordnungsdatei gibt Dichten (`[materials]`, kg/m³; Stahl, Aluminium, Edelstahl, POM und Kohlefaser sind
eingebaut) und Regeln `[[part]]` mit `match` (ein Muster auf den Produktnamen im STEP), `role` und `material`; die
erste passende Regel gilt, nicht zugeordnete Teile werden auf der Fehlerausgabe genannt und nicht gezählt. Die
Längeneinheit der Datei rechnet der Leser in Meter um. `--config` wählt die Ausgangskonfiguration (sonst die
`default.toml` der Maschine); sie muss vollständig sein, und nur die zugeordneten Zeilen in `[mass]` und ihre
`[cad]`-Kommentare ändern sich, jede andere Zeile bleibt Byte für Byte.

Getestet gegen von Hand gerechnete Körper: Quader, Vollzylinder, Hohlrohr, ein Teil abseits des
Ursprungs, eine Datei in Metern und ein Verbund gegen OpenCascades eigenes Ergebnis (`tools/cad/test_cadmass.py`).

## (b) FreeCAD

FreeCAD 1.x: `tools/cad/SimSizing.FCMacro` ausführen (Makro → Makros…, mit dem Makroordner auf `tools/cad`, oder den
ganzen Ordner kopieren). Im Dialog:

1. Teile im Baum wählen und mit Rolle und Werkstoff oder einer Dichte markieren. Die Markierungen sind Eigenschaften
   des Objekts (`SimRole`, `SimMaterial`, `SimDensity`), im Eigenschafteneditor sichtbar und in der `.FCStd`
   gespeichert.
2. Einstellungen: Maschine, das Programm `sim-cli`, die Ausgangskonfiguration und die Ausgabedatei; in FreeCADs
   Parametern (`Macros/SimSizing`) gespeichert.
3. „Export and check“ fasst die markierten Teile je Rolle zusammen (Formen in mm, in SI umgerechnet, jede in ihrer
   globalen Lage), schreibt die Konfiguration mit `[cad]`-Zeilen (Quelle: der Name des Dokuments), ruft
   `sim-cli verdicts` darauf auf und zeigt jede Prüfung mit Wert, Grenze, Reserve und Ergebnis, nicht bestandene rot,
   in einer Tabelle und in der Ausgabeansicht.

Die Logik steht in `tools/cad/simsizing.py` und läuft ohne Oberfläche; `tools/cad/test_freecad_macro.py` führt sie
unter `freecadcmd` an einem markierten Quader und Zylinder aus und vergleicht Massen und Trägheiten mit Handwerten.

Reserve im Makro: `sim-cli verdicts` gibt keine Richtung an. Stimmt „Wert ≤ Grenze“ mit dem Ergebnis überein, ist es
eine Höchstwert-Prüfung mit der Reserve (Grenze − Wert) / Grenze; sonst eine Mindestwert-Prüfung (Lebensdauern,
Riemenlose) mit (Wert − Grenze) / Wert, wie im Auslegungsbericht.

## (c) Onshape: Entwurf und Prototyp

**Ziel.** Wie bei FreeCAD: Massen und Trägheiten markierter Teile in eine Konfiguration und die Bewertungen zurück.

**Wege.**

- *REST-Anbindung (gewählt).* Onshapes Endpunkt `GET /api/v9/partstudios/d/{did}/{w|v|m}/{id}/e/{eid}/massproperties`
  liefert Masse, Volumen, Schwerpunkt und Trägheit eines Part Studios, von Onshape mit den dort zugewiesenen
  Werkstoffen berechnet. Ein kleiner Client liest ihn und schreibt die Konfiguration mit `tools/cad/cadmass.py` wie die
  beiden anderen Werkzeuge. Läuft überall, wo Python läuft, braucht keinen Code in Onshape.
- *FeatureScript-Feature.* Läuft in Onshape und könnte eine Rolle als Attribut an Teile hängen, kann aber den
  Simulator nicht aufrufen, und ob es einen Trägheitstensor auswerten kann, wurde hier nicht geprüft. Später
  zumindest zum Markieren nützlich.
- *Onshape-App mit OAuth im Browser*, die Bewertungen in Onshape zeigt: braucht einen Server und eine
  App-Registrierung; der Schritt nach dem REST-Client.

**Rollen.** Ein Part Studio je Rolle (später ein Teilefilter): der Eintrag `-all-` seiner Masseneigenschaften ist die
Rolle.

**Was bekannt ist.** Aus Onshapes Dokumentation (Part-Studios-Leitfaden, API-Schlüssel-Leitfaden): die Antwort hat
`bodies["-all-"]` mit `mass` (3 Zahlen), `centroid` (9), `inertia` (27), `hasMass` und `massMissingCount`; die Zahlen
passen zu SI-Einheiten (Masse durch Volumen im Beispiel ergibt 7850 kg/m³), und jede Größe scheint ihr Wert gefolgt
von unterer und oberer Schranke zu sein. Anfragen werden mit einem API-Schlüssel signiert: HMAC-SHA256 über Methode,
Nonce, Datum, Content-Type, Pfad und Query, jeweils mit Zeilenumbruch, in Kleinbuchstaben, Base64.

**Was nicht bestätigt ist**, weil es ein Konto und Schlüssel braucht, die dieses Projekt nicht hat: ob der Tensor um
den Schwerpunkt oder um den Ursprung gilt (`--inertia-about centroid|origin`, Vorgabe centroid), die Reihenfolge der
Schranken und ob eine so gebaute Signatur angenommen wird. Ein Teil ohne Werkstoff macht `massMissingCount` ungleich
null; der Prototyp lehnt das ab, statt das Teil wegzulassen.

**Prototyp.** `tools/cad/onshape_mass.py`:

```bash
python tools/cad/onshape_mass.py --machine t-gantry --role carriage=carriage.json --role payload=payload.json --out cad.toml
```

Eine Quelle ist eine gespeicherte massproperties-Antwort (angemeldet im API Explorer von Onshape speichern: geht ohne
Schlüssel) oder eine Part-Studio-URL, abgerufen mit `ONSHAPE_ACCESS_KEY` und `ONSHAPE_SECRET_KEY` (ungetestet).
`tools/cad/test_onshape.py` prüft die Umrechnung an einer Antwort in der Form des dokumentierten Beispiels, beide
Bezugspunkte des Tensors, das Ablehnen von Teilen ohne Werkstoff und die Signatur gegen das dokumentierte Verfahren.

**Zum Fertigstellen, mit Schlüsseln:** einen Stahlquader 100 × 200 × 300 mm abseits des Ursprungs modellieren,
abrufen und mit den Handwerten vergleichen; das klärt Bezugspunkt und Signatur. Danach ein Teilefilter, damit ein
Part Studio alle Rollen enthalten kann.

## (d) Der Auslegungsbericht

```bash
sim-cli report t-gantry --config crates/machine-t-gantry/exct-30.toml --bands --lang de --out bericht.pdf
```

Endet `--out` auf `.pdf`, entsteht ein PDF (A4), bei `.html` oder `.htm` eigenständiges HTML (Diagramme als
eingebettetes SVG; bei Bedarf aus dem Browser drucken); jede andere Endung wird abgelehnt. `--lang de` schreibt ihn deutsch, `--bands` fügt die Fehlerbänder hinzu, und jede
Option der anderen Befehle (`--motor`, `--set`, …) wirkt wie dort. Das Ergebnis (alle bestanden oder wie viele nicht)
steht auf der Fehlerausgabe; der Rückgabewert ist 1, wenn eine Prüfung nicht besteht, wie bei `verdicts`. In der App schreibt „Auslegungsbericht…“ neben
den Knöpfen der Konfigurationsdatei den Bericht der Konfiguration, wie sie gerade ist, mit Fehlerbändern, wenn sie im
Analysebereich angehakt sind.

Inhalt:

1. **Maschine**: Name, Konfigurationsdatei, Datum, Simulatorversion, Zykluszeit und Gesamtergebnis; die in `[parts]`
   benannten Teile und die Werte aus `[mass]` und `[geometry]`, jeder mit seiner Quelle.
2. **Zyklus**: Motormoment und -drehzahl über den gemessenen Durchlauf und die Arbeitspunkte gegen die
   Drehmoment-Drehzahl-Kennlinie des Antriebs.
3. **Bewertungen**: jede Prüfung mit Wert, Grenze, Reserve und Ergebnis; nicht bestandene Zeilen rot. Die Reserve ist
   eins minus die Auslastung der Prüfung (Wert durch Grenze; bei Lebensdauern und Riemenlose Grenze durch Wert),
   negativ heißt überschritten. Die Werte sind die, die `sim-cli verdicts` ausgibt.
4. **Fehlerbänder** (mit `--bands`): je Prüfung der niedrigste und höchste Wert mit jedem begrenzten Parameter auf
   seinen Grenzen und ob der ungünstigste Fall besteht.
5. **Eingaben und ihre Quellen**: jeder Wert des Laufs mit seiner Markierung aus den
   Kommentaren, „Teil in [parts]“, wo ein aus dem Katalog benanntes Teil ihn gebracht hat, „für diesen Lauf gesetzt“, wo
   er von der Datei abweicht (`--set`, ein Teilename auf der Kommandozeile, eine Änderung in der App), „nicht
   angegeben“, wo die Datei nichts sagt.
6. **Freigabe**: erstellt von, geprüft von und abgenommen vom Kunden, jeweils mit Name, Firma, Datum und Unterschrift.

Das PDF schreibt der Simulator selbst (`sim_components::report`), mit den Standardschriften Helvetica und ohne fremde
Bibliothek; Zeichen außerhalb von Latin-1 erscheinen als „?“.

## Welche Oberfläche was hat

Befehlszeile, App, Python-Modul und MCP-Server arbeiten auf demselben Kern, eine Zahl ist also überall dieselbe. Die Tabelle
nennt jeden Befehl von `sim-cli` und wo ihn die anderen haben: in der App die Beschriftung, unter der er steht, in Python die
Funktion, bei MCP das Werkzeug. Ein Strich nennt den Grund, warum es kein Gegenstück gibt. Ein Test hält die Tabelle am Code
(`parity` in `crates/sim-cli/src/help.rs` und `crates/sim-app/src/search_views.rs`): Ein neuer Befehl, eine neue Funktion, ein
neues Werkzeug oder eine neue Untersuchung lässt ihn scheitern, bis sie hier steht.

| `sim-cli` | App | Python | MCP |
|---|---|---|---|
| `list` | „Maschine“ | `machines` | `list_machines`, `describe_machine` |
| `run` | „Bewegung“, „Zyklus aufzeichnen“ | `run`, `signals`, `fault_run` | `signals_of_run`, `run_with_faults` |
| `analyze` | „Zyklus prüfen“ | `analyze`, `path_notes` | `analyze_cycle`, `run_path` |
| `sweep` | „Jeden Motor messen“ | `sweep` | `loop_response` |
| `optimise` | „Zyklus optimieren“ | `optimise` | `optimise_cycle` |
| `search` | „Suchen“, „Andere Bauteile“ | `sizing`, `search_parts` | `find_motor`, `find_part` |
| `transmission` | „Übersetzungsvariation“ | `transmission` | `gear_ratio` |
| `compare-kinematics` | „Kinematikvergleich“ | `compare_kinematics` | `compare_machines` |
| `design` | „Maschine suchen“ | `design` | `design_machine` |
| `why` | „Warum dauert der Zyklus so lange?“ | `why` | `why_this_cycle_time` |
| `order` | „Beste Reihenfolge der Aufträge“ | `best_order` | `best_order_and_place` |
| `place` | „Beste Lage der Aufgabe“ | `best_place` | `best_order_and_place` |
| `stand` | „Gestell und Träger“ | `stand`, `profile_choices` | `stand_and_profiles` |
| `capability` | „Werkzeug kann“ | `capability` | `tool_capability` |
| `cad` | „CAD-Datei…“ | `cad` | `export_cad` |
| `export` | „Für andere Programme…“ | `export` | `export_for` |
| `line` | „Eine Linie aus mehreren Maschinen“ | `line` | `line_of_machines` |
| `cell` | — noch keine Ansicht; die Zellendatei wird von Hand geschrieben | `cell` | `cell_of_robots` |
| `verdicts` | „Zyklus prüfen“ | `verdicts`, `not_judged`, `left_out`, `explain` | `check_sizing`, `explain_checks` |
| `inventory` | — Dateiexport einzelner Eingaben | — vollständige Liste über die CLI | — kein Sammelabruf der Eingaben |
| `component` | — wertet eine Studiendatei aus | — CLI mit der Studiendatei aufrufen | — keine Eingabe für Studiendateien |
| `milling` | — wertet eine Studiendatei aus | — CLI mit der Studiendatei aufrufen | — keine Eingabe für Studiendateien |
| `numerics` | „Zyklus prüfen“, „numerischer Fehler“ | `numerics` | `check_sizing` |
| `uncertainty` | — erfordert ein explizites Kovarianzmodell | — CLI mit den Korrelationen aufrufen | — keine Eingabe für Kovarianzen |
| `posterior` | — rechnet minutenlang an einer Aufzeichnung | `posterior` | — rechnet minutenlang an einer Aufzeichnung |
| `sensitivity` | „Empfindlichkeit“ | `sensitivity`, `global_sensitivity` | `sensitivity` |
| `step` | „Sprungantwort und Frequenzgang messen“ | `step` | `loop_response` |
| `bode` | „Sprungantwort und Frequenzgang messen“ | `bode` | `loop_response` |
| `tuning` | „Sprungantwort und Frequenzgang messen“ | `tuning` | `loop_response` |
| `margins` | „Drehzahlregelkreise messen“ | `margins` | `loop_margins` |
| `coupled-margins` | „Alle Kreise zusammen messen“ | `coupled_margins` | `stability_of_all_loops` |
| `strength` | „Festigkeit berechnen“ | `strength` | `strength_of_parts` |
| `full-physics` | „Mit voller Physik rechnen“ | `full_physics` | `full_physics` |
| `tune` | „Regler abstimmen“ | `tune` | `tune_loops` |
| `modes` | „Eigenfrequenzen über dem Hub“, „Eigenformen in der Lage“ | `modes` | `resonances` |
| `linearise` | „Lineares Modell…“ | `linearise` | `linear_model` |
| `workspace` | „Arbeitsraumkarte“ | `workspace` | `workspace_map` |
| `faults` | „Fehler“ | `faults`, `fault_dataset` | `list_faults`, `inject_fault`, `clear_faults` |
| `diagnose` | „Diagnose“ | `diagnose` | `diagnose_faults` |
| `replay` | „Nachfahren und anpassen“ | `replay` | `replay_recording` |
| `fit` | „Nachfahren und anpassen“, „Riemensteifigkeit anpassen“ | `fit` | `fit_recording` |
| `identify` | „Was der Trace für sich sagt, je Motor“ | `identify` | `identify_drive_train` |
| `check-dataset` | — prüft einen Ordner mit Messungen vor der Veröffentlichung, ein Schritt für ein Skript | `check_dataset` | — wie bei der App; ein Server liest einzelne freigegebene Dateien, keine Ordner |
| `compare` | „Effekt ein und aus“ | `compare` | `effect_on_and_off` |
| `stop` | „Anhaltezeiten berechnen“ | `stopping` | `stopping_time` |
| `accuracy` | „Genauigkeit berechnen“ | `accuracy` | `positioning_accuracy` |
| `error-budget` | „Woher der Fehler kommt“ | `error_budget` | `error_budget` |
| `learn` | „Den Zyklus lernen“ | `learn` | `learn_cycle` |
| `report` | „Auslegungsbericht…“ | `report` | `write_report` |
| `parts` | „Stückliste“ | `parts` | `parts_list` |
| `project` | „Alle Varianten prüfen“ | `project_check` | `check_project` |
| `fmu` | „FMU…“ | `fmu` | `export_fmu` |
| `aas` | „Verwaltungsschale schreiben…“ | `aas` | `export_shell` |
| `parameters` | „Antriebsparameter für die Inbetriebnahme“ | `parameters` | `drive_parameters` |
| `urdf` | „Öffnen…“ | `urdf_as_machine_file` | `create_session` |
| `from-cad` | „Maschine aus einer CAD-Datei“ | `from_cad`, `cad_solids` | — welche Fläche ein Gelenk ist, wird mit dem Auge gewählt |
| `tolerances` | „Posenfehler berechnen“ | `tolerances` | `tolerances` |
| `safety` | „Abstand berechnen“ | `safety` | `safety_distance` |
| `electrics` | „Leitungen und Schrank berechnen“ | `electrics` | `cables_and_cabinet` |
| `networks` | „Versorgungsnetze berechnen“ | `supply_networks` | `supply_networks` |
| `performance` | „Performance Level berechnen“ | `performance_level` | `performance_level` |
| `contact` | „Kontaktgeschwindigkeiten berechnen“ | `contact_limits` | `contact_limits` |
| `calibrate` | „Geometrie bestimmen“ | `calibrate`, `calibration_poses` | `calibrate_geometry` |
| `measure` | „Abgleichen und prüfen“ | `measure`, `measuring_runs` | `measure_machine` |
| `upgrade` | „Öffnen…“ | `upgrade_text` | `create_session` |
| `bundle` | — hält eine Befehlszeile mit ihren Dateien fest, und ein Fenster hat keine | — ein Skript hält sich selbst fest; es kann sim-cli aufrufen | — ein Gespräch hat keine Befehlszeile; `made_with` sagt, worauf ein Ergebnis beruht |
| `rerun` | — wie bei `bundle` | — wie bei `bundle` | — wie bei `bundle` |

Was kein eigener Befehl ist:

| Was | App | Python | MCP | `sim-cli` |
|---|---|---|---|---|
| Konfigurationen im Speicher des Programms | „Konfigurationsdatei“ | `Config`, `label`, `named_files`, `use_catalog` | `get_config`, `set_config_values`, `config_diff`, `list_sessions` | — liest eine Konfigurationsdatei und nimmt `--set` |
| Womit ein Ergebnis entstand | „Auslegungsbericht…“ | `build` | `made_with` | — steht im Kopf jedes Berichts |
| Eine Simulation Schritt für Schritt, mit eigenem Regler | — ihre Antriebe haben den eingebauten Regler; die FMU nimmt einen von außen | `Sim` | — ein Schritt dauert Mikrosekunden, ein Aufruf Millisekunden | — die FMU von `fmu` nimmt einen |
| Eine lange Rechnung gezählt und abgebrochen | „Abbrechen“ | `Job` | — der Client bricht einen Aufruf ab, und der Fortschritt kommt von selbst | — Strg+C |
| Karten von Moment und Schleppfehler über kurze Bewegungen | „Karten von Drehmoment und Schleppfehler“ | — ein Bild zum Ansehen; jeder Knoten ist ein `run` mit `move_to` | — wie bei Python, mit `signals_of_run` | — wie bei Python, mit `run --move` |
| Ein Weg um die Hindernisse, für sich | „Weg drumherum suchen“ | — `optimise` sucht zuerst einen, wo eine Bewegung ihn braucht | — wie bei Python, mit `optimise_cycle` | — wie bei Python |
| Neue Maschine per Dialog, gezeichnete Maschinen, Lektionen, der einfache Modus, Filme und Bilder | „Neue Maschine…“, „Schaltplan…“ | — nur in einem Fenster sinnvoll; eine Maschinendatei ist Text | — wie bei Python | — wie bei Python |

## Tests

```bash
cargo test -p sim-components report
```

```bash
cargo test -p sim-cli --test cli report
```

```bash
SIM_CLI=target/release/sim-cli.exe .venv/Scripts/python -m unittest discover tools/cad
```

Die Python-Tests überspringen, was sie nicht ausführen können (kein OpenCascade, kein FreeCAD, kein `sim-cli`, das
die aktuellen Konfigurationen liest), und sagen warum. `FREECADCMD` nennt `freecadcmd`, wo es nicht von selbst
gefunden wird.
