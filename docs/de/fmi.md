# FMI-Export

`sim-cli fmu` schreibt eine Maschine mit ihrer Konfiguration als FMU (Functional Mock-up Unit) für FMI 2.0 Co-Simulation (die Vorgabe) oder FMI 3.0 Co-Simulation. Beide kommen aus einer Binärdatei, `sim_fmi` (`crates/sim-fmi`), die die C-Funktionen `fmi2*` und `fmi3*` nebeneinander exportiert. Die FMU rechnet dieselbe Simulation wie `sim-cli run`: Antriebe, Regler, jeden eingeschalteten Effekt. Das [Benutzerhandbuch](benutzerhandbuch.md#das-modell-in-simulink--modelica-über-fmi-nutzen) erklärt die Schritte, die Sollwerteingänge und die Parameter; diese Seite ergänzt die beiden Versionen, den FMU-Zustand, die Ableitungen, das fehlende Model Exchange, die Prüfung und den Import in andere Werkzeuge.

## Eine FMU schreiben

```sh
cargo build --release -p sim-fmi -p sim-cli
sim-cli fmu t-gantry --out t-gantry.fmu              # FMI 2.0 Co-Simulation
sim-cli fmu t-gantry --fmi 3 --out t-gantry-3.fmu    # FMI 3.0 Co-Simulation
```

`--fmi` nimmt `2` oder `3`; alles andere wird abgelehnt. `--binary DATEI` nennt die Binärdateien wie bisher. Die Binärdateien kommen in diese Ordner:

| Binärdatei | FMI 2.0 | FMI 3.0 |
| --- | --- | --- |
| `sim_fmi.dll` | `binaries/win64/sim_fmi.dll` | `binaries/x86_64-windows/sim_fmi.dll` (oder `aarch64-windows`) |
| `libsim_fmi.so` | `binaries/linux64/sim_fmi.so` | `binaries/x86_64-linux/sim_fmi.so` (oder `aarch64-linux`) |
| `libsim_fmi.dylib` | `binaries/darwin64/sim_fmi.dylib` | `binaries/x86_64-darwin/sim_fmi.dylib` oder `binaries/aarch64-darwin/sim_fmi.dylib` |

Für FMI 3.0 wird die Architektur aus dem Kopf der Binärdatei gelesen (dem Maschinenfeld einer PE-Datei, `e_machine` einer ELF-Datei, `cputype` einer 64-Bit-Mach-O-Datei). Eine universelle (fat) Mach-O-Datei, wie das macOS-Paket sie hat, wird zerlegt: Der Teil jeder Architektur kommt in seinen eigenen Ordner. Eine Datei ohne einen solchen Kopf wird abgelehnt.

**In der App**: Der Knopf FMU… (Reiter Konfigurationsdatei) schreibt die Maschine, wie sie auf dem Schirm steht. Das Fenster nennt Maschine und Konfiguration, fragt nach FMI 2.0 oder 3.0 und listet Eingänge, Ausgänge und Parameter; eine FMU trägt immer alle, und das importierende Programm wählt aus. Sie wird im Hintergrund geschrieben, lässt sich abbrechen (es bleibt keine halbe Datei) und meldet, wo die Datei liegt. Die Bibliothek `sim_fmi` kommt aus dem Ordner des Programms, wohin Installer und Pakete sie legen, oder bei einem Entwicklungsstand aus dem Build-Ordner; fehlt sie, sagt die Meldung, welche Datei wohin gehört. Aus demselben Fenster geht die Maschine als [Verwaltungsschale](integrationen.md) mit der FMU darin hinaus.

## Variablen

Die Variablen sind in beiden Versionen dieselben; nur die Typnamen unterscheiden sich. Die Wertreferenz einer Variablen ist ihr Platz in der Liste.

| Variable | Typ FMI 2.0 | Typ FMI 3.0 | Kausalität | Variabilität |
| --- | --- | --- | --- | --- |
| `time` | Real | Float64 | independent | continuous |
| jedes andere Signal (`axis.x.position`, `motor.a.torque`, ...) | Real | Float64 | output | continuous |
| `command.setpoint.<Achs-ID>` | Real | Float64 | input | continuous |
| `command.enable` | Boolean | Boolean | input | discrete |
| `command.stop_category` | String | String | input | discrete |
| `command.fault` | String | String | input | discrete |
| `command.cycle` | Boolean | Boolean | input | discrete |
| `command.target.<Achs-ID>` | Real | Float64 | input | continuous |
| `command.move` | Boolean | Boolean | input | discrete |
| `command.path`, `command.path_file`, `command.trajectory_file` | String | String | input | discrete |
| `command.run_path` | Boolean | Boolean | input | discrete |
| `command.mode.<Motor-ID>` | String | String | input | discrete |
| `command.torque.<Motor-ID>`, `command.velocity.<Motor-ID>` | Real | Float64 | input | continuous |
| `time_optimal` | Boolean | Boolean | parameter | fixed |
| `machine`, `config_file` | String | String | parameter | fixed |
| `effects.<Name>` | Boolean | Boolean | parameter | fixed |

Eine FMU einer Maschinendatei (`sim-cli fmu --machine-file DATEI`) trägt die Datei als `resources/machine.toml` mit und baut ihre Maschine beim Instanziieren daraus, in beiden Versionen; ihr Parameter `machine` ist die Maschinen-id der Datei.

Eine FMU liest eine Datei, die eine Konfiguration nennt (`arm.urdf_file`, `cam.table_file`), dort, wo ihr Importeur läuft, nicht aus ihren Ressourcen; `sim-cli fmu` weist daher eine Konfiguration ab, die eine andere als eine eingebaute (`builtin:...`) oder keine nennt.

Jede Variable vom Typ Real / Float64 nennt ihre Einheit, und die Modellbeschreibung führt sie als Einheitendefinitionen auf. Ein Ausgang trägt die Einheit seines Signals; `command.setpoint.<Achs-ID>` und `command.target.<Achs-ID>` die der Achse (m oder rad); `command.torque.<Motor-ID>` und `command.velocity.<Motor-ID>` die der eigenen Signale `motor.<id>.torque` und `motor.<id>.speed` des Motors: N m und rad/s an einem rotatorischen Motor, N und m/s an einem Linearmotor (der Linearmotorachse, der Moverstrecke), wo auch die Signale für Moment und Drehzahl des Motors in N und m/s sind.

Die Ausgänge sind alle Signale der Simulation (`Sim::signal_infos`), erzeugt, nie je Maschine aufgezählt: Ein Signal, das der Simulator hinzubekommt (das Überlastabbild der Antriebe oder die Gehäusetemperatur eines Motors, sobald sie Signale sind), ist ein Ausgang jeder danach exportierten FMU, ohne Änderung hier.

### Zyklus, Fahrten und Bahnen

Neben den Sollwerten befehlen drei Auslöseeingänge die Maschine, wie `sim-cli run --cycle`, `--move` und `--path` es tun. Ein Auslöser wirkt an dem Kommunikationszeitpunkt, an dem er sich seit dem letzten geändert hat; der Befehl, den er gibt, wird unter `logEvents` protokolliert.

| Eingang | Wann er wirkt | Befehl |
| --- | --- | --- |
| `command.cycle` | wird true / wird false | startet den konfigurierten Zyklus / hält ihn am Ende seines Segments an |
| `command.move` | wird true | fährt zu `command.target.<Achs-ID>` (Start: die Startpose) |
| `command.run_path` | wird true | plant die Bahn ab der Stelle, an der die Maschine steht, innerhalb der Achsgrenzen (mit `time_optimal` so schnell, wie die Motoren erlauben), und fährt sie; oder fährt die Posen von `command.trajectory_file` |

Die Bahn ist der Text einer Bahndatei ([Benutzerhandbuch](benutzerhandbuch.md)) in `command.path` oder die in `command.path_file` genannte Datei, die Vorrang hat, wenn sie nicht leer ist; eine Datei wird nach ihrer Endung gelesen wie von `sim-cli run --path` (G-Code, KRL, RAPID, Roboterbewegungen als CSV, sonst eine Bahndatei), ein Programm mit Vorschüben Lauf für Lauf geplant. Der Parameter `time_optimal` (Vorgabe false) plant die Bahn wie `--time-optimal`: so schnell, wie Motormoment und Riemen erlauben, statt innerhalb der Achsgrenzen. `command.trajectory_file` nennt eine Trajektoriendatei (je Zeile die Zeit und je Achse eine Position, wie `sim-cli run --trajectory` sie liest); ist sie nicht leer, fährt `command.run_path` ihre Posen statt einer Bahn. Beides stimmt Bit für Bit mit der Kommandozeile überein (`crates/sim-fmi/tests/fmi.rs` und über fmpy gegen `sim-cli run --path DATEI --time-optimal` in `tools/check_fmu.py`). Eine Bahn, die sich nicht lesen oder planen lässt, und ein Befehl, den der Regler ablehnt (Antriebe aus, Ziel außerhalb des Bereichs), ergibt `fmi2Warning` / `fmi3Warning` mit dem Grund, und die Maschine macht weiter wie zuvor. Das `program.orientation_speed_rad_s` der Konfiguration wird gelesen, wenn die Simulation gebaut wird: Ein Wert, der nicht über 0 liegt, wird dort abgelehnt, mit `fmi2Error` / `fmi3Error` beim Verlassen der Initialisierung, nicht erst beim ersten `command.run_path`. Ein Sollwerteingang übernimmt, einmal gesetzt, die Achsen, sobald er vom Sollwert abweicht, dem der Regler folgt, und ersetzt so einen Zyklus, eine Fahrt oder eine Bahn im nächsten Schritt: Die Maschine entweder über Sollwerte oder über Auslöser führen.

Eine Zeichenkette, die `fmi2SetString` / `fmi3SetString` übergeben wird und kein gültiges UTF-8 ist, wird mit `fmi2Error` / `fmi3Error` abgelehnt, der Wert bleibt, wie er war. Der Ressourcenordner wird aus `fmuResourceLocation` als `file:`-URI (`file:///dir`, `file://localhost/dir`, `file:/dir`, Prozentcodes werden aufgelöst; `file://server/share/dir` ist unter Windows der Netzwerkpfad `\\server\share\dir`) oder als einfacher Pfad gelesen. Booleans und Strings werden wie Reals ab dem Initialisierungsmodus gelesen.

In FMI 3.0 steht der Startwert eines Strings in einem Element `<Start value="..."/>`, wie das Schema von FMI 3.0 es verlangt. Die Modellstruktur führt jeden Ausgang als Ausgang und als Anfangsunbekannte. Die Ausgänge tragen `dependencies=""`: Kein Ausgang hängt direkt von einem Eingang ab, weil ein Sollwert die Ausgänge erst über den nächsten Kommunikationsschritt erreicht. Die Anfangsunbekannten tragen keine Abhängigkeitsliste; sie dürfen also von jedem Parameter abhängen.

### Eigener Regler: Momenten- und Drehzahlregelung

Der eigene Regler des Importeurs schließt den Kreis über die Betriebsarten eines Antriebs, wie ein echter Servoantrieb sie bietet. Je Motor ist `command.mode.<Motor-ID>` `"position"` (der Startwert: der Plan der Steuerung über Lage- und Drehzahlregler des Antriebs, wie oben), `"velocity"` (der Drehzahlregler folgt `command.velocity.<Motor-ID>`, rad/s am Motor; der Lageregler ist umgangen) oder `"torque"` (`command.torque.<Motor-ID>`, N m am Motor, ersetzt den Ausgang des Drehzahlreglers; beide Regler sind umgangen). Der Sollwert gilt über den Kommunikationsschritt. Er durchläuft weiter Momentenfilter, Sperrfilter, Momentengrenze und Totzeit, den Stromregler, die Wicklung und den Zwischenkreis; Strom-, Spannungs- und thermische Grenzen bleiben also wahr. Winkel, Drehzahl, Strom und Moment des Motors sind Ausgänge (`motor.<id>.angle`, `.speed`, `.current`, `.torque`, `.torque_command`). Ein anderer Text ergibt eine Warnung, und die Betriebsart bleibt.

- Die Betriebsart wechselt an dem Kommunikationszeitpunkt, an dem der Eingang von der des Antriebs abweicht. Ein Wechsel lässt das Moment nicht springen, wo die Regler des Antriebs übernehmen: Der Integrator des PI-Drehzahlreglers wird so gesetzt, dass er das zuletzt verlangte Moment verlangt (stoßfreie Umschaltung); in Momentenregelung wird er gehalten. In die Momentenregelung wirkt das Moment des Importeurs sofort.
- Außerhalb der Lageregelung folgt der Lagesollwert des Antriebs der gemessenen Lage (Schleppfehler 0, wie im Nachführbetrieb eines Antriebs). Solange ein Antrieb nicht in Lageregelung ist, lehnt die Steuerung Zyklus, Fahrt, Bahn und Sollwerte ab (`error-outside-mode`); aus der Lageregelung heraus geht es nicht, während eine Fahrt, ein Zyklus oder eine Bahn läuft (`error-busy`). Ein Antrieb, der in die Lageregelung zurückkehrt, nimmt den Plan mit: Der Plan steht in Ruhe dort, wo die Motoren stehen, und bei Drehzahl bringt der Lageregler den Motor dorthin zurück.
- `command.enable` auf false und wieder auf true setzt jeden Antrieb in Lageregelung; die Betriebsarteingänge holen sie im nächsten Schritt wieder heraus.
- `command.stop_category` sagt, wie `command.enable` auf false die Antriebe anhält: `"0"` (Startwert) nimmt das Moment sofort weg, wie bisher; `"1"` bremst jeden Antrieb an seiner Schnellhalterampe und schaltet ihn dann ab; `"2"` bremst die geplante Bewegung ab und hält mit Moment (siehe [Stops](modellreferenz.md#halte)). Es ist die letzte Variable, die Wertreferenzen der anderen bleiben, wie sie waren.
- `command.fault` speist ab dem nächsten Kommunikationspunkt einen Fehler ein: `TEIL:ART[:SCHWERE[:START_S]]` (Schwere 1, wo sie fehlt, der Beginn jetzt), Teile und Arten wie in `sim-cli faults`; ein neuer Text ist ein neuer Fehler, derselbe Text noch einmal nicht. Einen Fehler, den die Maschine nicht annehmen kann, meldet das Log als Warnung, und nichts ändert sich. Ein gespeicherter FMU-Zustand (`fmi2GetFMUstate`) trägt die Fehler, mit denen die Simulation läuft, die der Konfiguration und die eingespeisten, mit ihren Startzeiten: ein Zustand, der auf eine andere Instanz gesetzt wird, hat sie auch. Es ist die letzte Variable, die Wertreferenzen der anderen bleiben, wie sie waren. Ein eingespeister Fehler ersetzt den eingespeisten Fehler desselben Teils und derselben Art, der vor ihm begann, ab seinem Beginn (Schwere 0 hebt ihn auf; einer, der früher beginnen soll, hebt keinen noch kommenden auf); die eigenen Fehler der Konfiguration bleiben und wirken mit ihm zusammen. `START_S` ist in s auf der Uhr des Importeurs, die bei der Startzeit von `fmi2SetupExperiment` / `fmi3EnterInitializationMode` beginnt; ein `START_S` vor diesem Start zählt als dieser Start: Der Fehler wirkt sofort, außer ein eingespeister Fehler seines Teils und seiner Art mit späterem Beginn wirkt.
- Ein Lauf in Momenten- und Drehzahlregelung ergibt Bit für Bit die Signale einer einfachen Simulation in denselben Betriebsarten mit denselben Sollwerten (`crates/sim-fmi/tests/fmi.rs`, jede Maschine). Die Lageregelung ist unverändert: Die Bit-für-Bit-Prüfungen für Sollwerte, Fahrten und Bahnen bestehen wie zuvor.

Die Modellbeschreibung von FMI 3.0 hat `instantiationToken`, wo FMI 2.0 `guid` hat; beide sind ein Hash der Modellbeschreibung. Die FMU für FMI 2.0 und die für FMI 3.0 derselben Maschine und Konfiguration haben also verschiedene Kennungen und lehnen die Instanziierung und die FMU-Zustände der jeweils anderen ab.

## Fähigkeiten

| Attribut der Modellbeschreibung | FMI 2.0 | FMI 3.0 |
| --- | --- | --- |
| Co-Simulation | ja | ja |
| Model Exchange, Scheduled Execution | nein | nein |
| `canHandleVariableCommunicationStepSize` | true | true |
| `fixedInternalStepSize` | (nicht in FMI 2.0) | `sim.dt_s`, zum Beispiel 6.25e-05 |
| `canGetAndSetFMUstate` / `canGetAndSetFMUState` | true | true |
| `canSerializeFMUstate` / `canSerializeFMUState` | true | true |
| `providesDirectionalDerivative` / `providesDirectionalDerivatives` | true | true |
| `providesAdjointDerivatives` | (nicht in FMI 2.0) | true |
| `hasEventMode` | (nicht in FMI 2.0) | false |
| `canInterpolateInputs`, `maxOutputDerivativeOrder` | false, 0 | (nicht verwendet), 0 |

Funktionen von FMI 3.0, die etwas brauchen, was diese FMU nicht hat, geben `fmi3Error` mit einer Meldung zurück: Event Mode (`fmi3EnterEventMode`, `fmi3EnterStepMode`, `fmi3UpdateDiscreteStates`), Configuration Mode, Takte (Clocks) mit ihren Intervallen und Verschiebungen, Ausgangsableitungen, `fmi3GetVariableDependencies` (die Modellbeschreibung enthält die Abhängigkeiten) und jede Funktion von Model Exchange. `fmi3InstantiateModelExchange` und `fmi3InstantiateScheduledExecution` melden den Grund und geben null zurück. Get- und Set-Funktionen von Typen, von denen die FMU keine Variablen hat (Float32, die Ganzzahltypen, Binary, Clock), lehnen jede Wertreferenz ab und nehmen eine leere Liste an. `fmi3DoStep` meldet `eventHandlingNeeded`, `terminateSimulation` und `earlyReturn` immer als false und `lastSuccessfulTime` als die Zeit, bei der die Simulation steht (nach einem abgelehnten Schritt die Zeit davor).

## FMU-Zustand

`fmi2GetFMUstate` / `fmi3GetFMUState` kopieren den Zustand einer Instanz; `fmi2SetFMUstate` / `fmi3SetFMUState` stellen ihn wieder her; die Funktionen zum Freigeben, zur Größe, zum Serialisieren und Deserialisieren tun, was der Standard sagt.

Was ein Zustand enthält: den Modus der Instanz, die Startzeit, jeden Wert, den der Importeur gesetzt hat (Eingänge und Parameter), die Auslöser, wie der letzte Schritt sie sah, und im Schrittmodus eine Momentaufnahme der Simulation mit ihren Ausgängen (`Sim::snapshot`: der integrierte Zustand, der Regler mit seinen Antrieben, Regelkreisen, Filtern, Wicklungen, Wärme- und Überlastabbildern, die Wärme der Bauteile und das Hindernisprotokoll; alles außer der Maschine, die die Parameter neu bauen).

Beim Setzen eines Zustands wird die Maschine aus seinen Parametern gebaut und die Momentaufnahme in sie zurückgespielt: so lange, wie das Bauen der Maschine dauert, wie weit der Zustand auch vom Start entfernt ist. Ein serialisierter Zustand trägt die Momentaufnahme als Bytes, so dass ein deserialisierter ebenso schnell gesetzt wird, auf derselben oder einer anderen Instanz. Beides ergibt Bit für Bit die Signale der gespeicherten Simulation: auf jeder registrierten Maschine und jeder Maschinendatei aus `machines/` mit laufendem Zyklus (`crates/sim-fmi/tests/fmi.rs`, `tests/fmi3.rs` und über fmpy in `tools/check_fmu.py`).

Alles wird gebaut, bevor die Instanz geändert wird: Ein Zustand, der sich nicht setzen lässt (seine `config_file` ist weg, eine Konfiguration wird jetzt abgelehnt), wird mit `fmi2Error` / `fmi3Error` abgelehnt, und die Instanz macht weiter, wo sie war.

Grenzen:

- Ein serialisierter Zustand wächst nicht mit den Schritten seit der Initialisierung; seine Größe ist die der Momentaufnahme (Zustand der Maschine, Regler mit Plan und Antrieben), einige Kilobyte, mehr, solange eine Bahn oder ein Zyklus mit vielen Punkten läuft.
- Ist `config_file` gesetzt, liest das Setzen eines Zustands diese Datei erneut. Eine seit dem Zustand auf der Platte geänderte Datei ergibt eine andere Simulation oder eine Ablehnung, wenn ihre Signale abweichen.
- Ein serialisierter Zustand wird gegen die GUID oder das Instanziierungs-Token der FMU und die Zahl ihrer Variablen geprüft; ein Zustand einer anderen FMU, ein abgeschnittener Zustand, einer mit überzähligen Bytes oder einer, dessen Prüfsumme nicht stimmt (ein gekipptes Byte), wird mit `fmi2Error` / `fmi3Error` abgelehnt, ebenso einer, dessen Startzeit oder Ausgangszeit keine Zahl ist, dessen Ausgänge nicht je Signal einer sind, dessen gesetzte Werte nicht den Typ ihrer Variablen haben oder dessen Momentaufnahme nicht zu dieser Maschine gehört (ihre Vektoren sind nicht so lang wie die der Maschine). Ein Zustand wird beim Deserialisieren und noch einmal beim Setzen geprüft, bevor an der Instanz etwas geändert wird. Die Zahlen der Momentaufnahme werden mit allen Bits geschrieben, so dass die nächsten Schritte auf derselben Binärdatei Bit für Bit die der gespeicherten Simulation sind; eine Binärdatei, die mit einem anderen Compiler oder für eine andere Plattform gebaut ist, rechnet ab dem Zustand mit ihren eigenen Gleitkommaergebnissen.
- Das serialisierte Format: der Text `sim-fmi state 12` und ein Null-Byte, die Version der FMU (`1.2.1`), die GUID, der Modus, die Startzeit, die drei Auslöser, der Text von `command.fault`, den die Simulation zuletzt bekam, und die gesetzten Werte, Little-Endian, dann die Ausgänge beim Zustand und die Momentaufnahme, wie `postcard` 1 sie schreibt (das Datenmodell von serde, Feld für Feld in der Reihenfolge der Deklaration), die Fehler der Simulation als TOML-Text (leer, wo es keine gibt), und zuletzt die CRC-32 aller Bytes davor als vier Bytes. Ihr Aufbau folgt den Typen des Simulators, also setzt nur die Version der FMU einen Zustand, die ihn gespeichert hat: einer anderen Version die Zustände des Formats 11 (ohne den Greifer als bewegten Körper, ohne das, was ein Greifer loslässt, und mit einer kürzeren Liste des Gebrochenen), 10 (ohne die Fehler von Wicklungen, Umrichtern und Schaltern), 9 (ohne Werkstück und Kraftregelung), 8 (ohne das Verrutschte), 7 (ohne den zuletzt gegebenen Text von `command.fault`), 6 (ohne die Fehler selbst), 5 (ohne Fehlerzustand), 4 (ohne Prüfsumme) und 3 (ein Aufbau der Momentaufnahme von vor dem 25. November 2026) und die wiederholten der Formate 2 (14. November 2026) und 1 (davor) werden mit `fmi2Error` / `fmi3Error` und einer Meldung abgelehnt, die Version oder Format nennt.

## Log-Kategorien

Die Modellbeschreibung deklariert `logEvents` (die Befehle der Auslöser, gesetzte FMU-Zustände), `logStatusWarning` (abgelehnte Befehle, nicht planbare Bahnen), `logStatusError` (abgelehnte Aufrufe) und `logAll`. Eine Instanz, die mit `loggingOn` false angelegt wurde, meldet Warnungen und Fehler; mit true auch die Ereignisse. `fmi2SetDebugLogging` / `fmi3SetDebugLogging` schalten die genannten Kategorien ein oder aus, alle, wenn sie keine oder `logAll` nennen; eine unbekannte Kategorie wird mit einem Fehler abgelehnt und ändert nichts. Meldungen von FMI 2.0 gehen als Formatzeichenkette an den Logger, mit jedem `%` verdoppelt, sodass ein Logger, der formatiert, und einer, der sie unverändert ausgibt, beide den Text zeigen.

## Richtungs- und adjungierte Ableitungen

`fmi2GetDirectionalDerivative`, `fmi3GetDirectionalDerivative` und `fmi3GetAdjointDerivative` nehmen Ausgänge (Real / Float64, Kausalität output) als Unbekannte und Sollwerteingänge als Bekannte an, im Initialization Mode und im Step Mode, und geben für jeden Eintrag null zurück. Das ist die genaue Antwort, kein Platzhalter: In Co-Simulation ist die Ableitung die partielle Ableitung der Ausgänge am aktuellen Kommunikationszeitpunkt nach den Eingängen an diesem Zeitpunkt. Die Ausgänge sind die Signale am Ende des letzten Schritts; ein neuer Sollwert geht zu Beginn des nächsten Schritts an den Regler. Einen Eingang zu setzen ändert also keinen Ausgang, bevor `DoStep` läuft, und jede partielle Ableitung ist null. Die Tests prüfen das gegen eine von Hand gebildete finite Differenz: Sie setzen einen Sollwert um 1e-4 m höher, lesen jeden Ausgang erneut und finden die Differenz null.

Was diese Funktionen nicht liefern, ist die Empfindlichkeit der Ausgänge nach dem nächsten Schritt gegenüber den Eingängen (wie weit sich die Achse in einem Schritt je Meter Sollwert bewegt). Der FMI-Standard definiert diese Größe für Co-Simulation nicht, also wird sie unter diesen Funktionsnamen nicht angeboten. Ein Importeur, der sie braucht, kann einen FMU-Zustand nehmen, mit zwei Eingangswerten schrittweise rechnen und den Zustand wiederherstellen.

Jede andere Referenz (ein Eingang als Unbekannte, ein Ausgang oder Parameter als Bekannte, `time`) wird mit `fmi2Error` / `fmi3Error` abgelehnt.

## Warum es kein Model Exchange gibt

Model Exchange übergibt die stetigen Zustände der FMU und ihre Ableitungen dem Integrator des Importeurs. Für diesen Simulator wäre das nur mit diesen Teilen richtig:

1. Stetige Zustände: der mechanische Zustand der Maschine und je Antrieb der Wicklungsstrom und die drei Energieintegrale des Schritts (`Sim::advance_with_windings` integriert sie zusammen als einen Vektor).
2. Ein Zeitereignis bei jedem Grundschritt `sim.dt_s` (62,5 µs in den mitgelieferten Konfigurationen): Dort tastet der Regler die Motoren ab, rechnet seine Kaskadenregelkreise und die Sollwertinterpolation und setzt die Wicklungsspannungen, die dann über den Schritt gehalten werden. Integratoren, Filter, Interpolator, Antriebszustände, Zwischenkreis- und Bremswiderstandslogik des Reglers sind diskrete Zustände, die sich nur bei diesen Ereignissen ändern.
3. Weitere Sprünge bei denselben Ereignissen: `Machine::after_step` ändert den Zustand nach jedem Schritt (ein Zahnsprung des Riemens ändert die Drehzahl einer Riemenscheibe auf einmal), die Bauteiltemperaturen werden mit der genauen Lösung eines über den Schritt gehaltenen Verzögerungsglieds erster Ordnung fortgeschrieben, und das Umschalten der Nutzlast ändert die Maschine.

Punkt 2 allein bedeutet 16 000 Ereignisse je simulierter Sekunde. Der Integrator des Importeurs startet nach jedem Ereignis neu, also macht ein Löser mit variabler Schrittweite nie einen Schritt länger als 62,5 µs und behandelt dazu bei jedem ein Ereignis; Model Exchange wäre langsamer als Co-Simulation und brächte nichts dafür. Die Ergebnisse wichen auch von `sim-cli run` und von der FMU für Co-Simulation ab, weil der Integrator des Importeurs das Runge-Kutta-Verfahren vierter Ordnung mit fester Schrittweite und Teilschritten ersetzt, das der Simulator verwendet und das die Tests Bit für Bit vergleichen. Schließlich brauchen die Punkte 1 bis 3 die inneren Zustände des Reglers und der Simulation, die `sim-components` privat hält; sie zu öffnen änderte die Schnittstellen `Sim` und `Machine`, gegen die die Maschinen-Crates geschrieben sind. Aus diesen Gründen bietet dieser Export in beiden FMI-Versionen nur Co-Simulation.

## Prüfung

Durchgeführt unter Windows 11 x86_64 am 13. November 2026 mit der Binärdatei aus `cargo build --release -p sim-fmi -p sim-cli`. Die FMUs waren die Standardkonfigurationen von `t-gantry` und `single-axis` und `t-gantry` mit `crates/machine-t-gantry/exct-30.toml`, jeweils für FMI 2.0 und FMI 3.0.

Rust-Tests (`cargo test -p sim-fmi -p sim-cli --release`): die Funktionen von FMI 2.0 und FMI 3.0 so aufgerufen, wie ein Importeur sie aufruft; die Signale jeder Maschine Bit für Bit gleich einer einfachen `Sim` mit denselben Sollwerten und mit derselben Fahrt und Bahn über die Auslöseeingänge; der FMU-Zustand Bit für Bit wiederhergestellt auf derselben Instanz (aus seiner Momentaufnahme, auf jeder Maschine mit laufendem Zyklus) und, serialisiert mit seiner Momentaufnahme, auf einer zweiten Instanz; eine zeitoptimale Bahn über `command.path_file` und die Posen von `command.trajectory_file` so, wie `Sim::plan_path` und `Command::Trajectory` sie fahren; Zustände eines anderen Formats oder einer anderen Version als solche abgelehnt; ein Zustand, der sich nicht setzen lässt, lässt die Instanz weiterlaufen; die Log-Kategorien geschaltet; Ableitungen gegen die finite Differenz von Hand; Ablehnungen.

fmpy 0.3.32 mit numpy 2.3.4 unter Python 3.13.17, aus PyPI in eine virtuelle Umgebung installiert:

```sh
python -m venv .venv
.venv/Scripts/python -m pip install fmpy==0.3.32 numpy==2.3.4
.venv/Scripts/python tools/check_fmu.py target/release/sim-cli.exe t-gantry-3.fmu t-gantry
.venv/Scripts/fmpy validate t-gantry-3.fmu
.venv/Scripts/fmpy simulate t-gantry-3.fmu --stop-time 0.1 --output-file sim3.csv
```

`tools/check_fmu.py` prüft die FMU mit dem Validator von fmpy (das XSD der FMI-Version der FMU, Variablennamen, Modellstruktur, Startwerte, Kausalität und Variabilität, Einheiten), simuliert sie mit fmpy 1 s lang im Standardschritt, vergleicht jeden Ausgang mit `sim-cli run` und nimmt dann über die Anbindung der C-Funktionen in fmpy nach 5 Schritten einen FMU-Zustand, prüft, dass die 7 Schritte danach auf derselben Instanz und serialisiert auf einer zweiten Bit für Bit wiederkommen, und prüft, dass Richtungsableitung und finite Differenz null sind; dann eine Fahrt und eine zeitoptimale Bahn über die Eingänge gegen die Befehlszeile (Teile 4 und 5, unten). Ergebnis für alle sechs FMUs:

```
FMU state: restored bit for bit, serialized 360 bytes and restored bit for bit; directional derivative and finite difference zero
t-gantry  (FMI 2.0): 0 validator problems, 96 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
FMU state: restored bit for bit, serialized 306 bytes and restored bit for bit; directional derivative and finite difference zero
single-axis  (FMI 2.0): 0 validator problems, 51 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
FMU state: restored bit for bit, serialized 358 bytes and restored bit for bit; directional derivative and finite difference zero
t-gantry crates/machine-t-gantry/exct-30.toml (FMI 2.0): 0 validator problems, 94 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
FMU state: restored bit for bit, serialized 360 bytes and restored bit for bit; directional derivative and finite difference zero
t-gantry  (FMI 3.0): 0 validator problems, 96 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
FMU state: restored bit for bit, serialized 306 bytes and restored bit for bit; directional derivative and finite difference zero
single-axis  (FMI 3.0): 0 validator problems, 51 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
FMU state: restored bit for bit, serialized 358 bytes and restored bit for bit; directional derivative and finite difference zero
t-gantry crates/machine-t-gantry/exct-30.toml (FMI 3.0): 0 validator problems, 94 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
```

Die größte Abweichung von 5e-10 ist die Rundung der 9 Stellen, die `sim-cli run` ausgibt. `fmpy validate` gab "No problems found." aus, und `fmpy simulate` lief ohne Fehler.

OMSimulator 3.0.0.post198 (das Co-Simulationswerkzeug von OpenModelica), aus PyPI in eine zweite virtuelle Umgebung installiert:

```sh
python -m pip install OMSimulator==3.0.0.post198
python -m OMSimulator --validate t-gantry-3.fmu
python -m OMSimulator t-gantry-3.fmu --stopTime 1.0 --resultFile oms-3.csv
```

Es meldete "t-gantry-2.fmu conforms to the FMI-2.0 schema" und "t-gantry-3.fmu conforms to the FMI-3.0 schema" und simulierte beide 1 s lang im Standardschritt von 0,01 s. Seine 101 Zeilen aller 96 Ausgänge weichen für beide Versionen um höchstens 5,0e-10 vom Spitzenwert des jeweiligen Signals von `sim-cli run` ab.

Am 14. November 2026 bekam `tools/check_fmu.py` einen vierten Teil: die erste Achse, über `command.target.*` und `command.move` 10 mm verfahren, gegen `sim-cli run --move`, mit eingeschaltetem `logEvents` (eine Meldung) und danach allen Kategorien aus (keine Meldung). Derselbe Aufbau, fmpy 0.3.32, numpy 2.2.6, Python 3.14.3; die FMUs nach FMI 2.0 von `t-gantry`, `single-axis` und `t-gantry` mit `exct-30.toml` und die FMU nach FMI 3.0 von `machines/h-bot.toml` (wie in CI):

```
FMU state: restored bit for bit, serialized 417 bytes and restored bit for bit; directional derivative and finite difference zero
move input: worst 4.5e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
t-gantry  (FMI 2.0): 0 validator problems, 96 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
move input: worst 4.5e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
single-axis  (FMI 2.0): 0 validator problems, 51 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
move input: worst 4.5e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
t-gantry crates/machine-t-gantry/exct-30.toml (FMI 2.0): 0 validator problems, 94 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
FMU state: restored bit for bit, serialized 407 bytes and restored bit for bit; directional derivative and finite difference zero
move input: worst 4.5e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
machines/h-bot.toml  (FMI 3.0): 0 validator problems, 90 outputs, 101 rows, worst 4.9e-10 (motor.b.torque_rest): ok
```

Später am 14. November 2026 kam ein fünfter Teil hinzu (die Ausgaben hier stammen von diesem Tag; die Anzahlen vom 17. November stehen im Lauf danach): dasselbe Ziel als Pfaddatei über `command.path_file` und `command.run_path` mit dem Parameter `time_optimal`, gegen `sim-cli run --path DATEI --time-optimal`; und der serialisierte Zustand enthält nun die Momentaufnahme (Format 3). Derselbe Aufbau:

```
FMU state: restored bit for bit, serialized 3840 bytes and restored bit for bit; directional derivative and finite difference zero
move input: worst 4.5e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
time-optimal path input: worst 4.5e-10 against sim-cli run --path --time-optimal
t-gantry  (FMI 2.0): 0 validator problems, 102 outputs, 101 rows, worst 4.9e-10 (axis.z.friction_load_scale): ok
FMU state: restored bit for bit, serialized 2244 bytes and restored bit for bit; directional derivative and finite difference zero
move input: worst 4.5e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
time-optimal path input: worst 4.5e-10 against sim-cli run --path --time-optimal
single-axis  (FMI 2.0): 0 validator problems, 54 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
FMU state: restored bit for bit, serialized 3750 bytes and restored bit for bit; directional derivative and finite difference zero
move input: worst 4.5e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
time-optimal path input: worst 4.5e-10 against sim-cli run --path --time-optimal
machines/h-bot.toml  (FMI 3.0): 0 validator problems, 96 outputs, 101 rows, worst 4.9e-10 (motor.b.torque): ok
```

Am 17. November 2026, mit den FMUs des letzten Builds dieses Tages, exportiert mit `sim-cli fmu` (fmpy 0.3.32, numpy 2.5.4, Python 3.14.3; die FMUs nach FMI 2.0 von `t-gantry`, `single-axis` und `t-gantry` mit `exct-30.toml`, die nach FMI 3.0 von `machines/h-bot.toml` und `t-gantry`), bestehen alle fünf Teile. Es sind jetzt 115 Ausgänge beim T-Portal, 61 bei der Einzelachse, 113 bei der EXCT-30 und 110 beim H-Bot, und 18, 13, 18 und 18 Eingänge (je Achse ein Sollwert und ein Ziel, je Motor eine Betriebsart, ein Moment und eine Drehzahl, und acht weitere):

```
FMU state: restored bit for bit, serialized 5246 bytes and restored bit for bit; directional derivative and finite difference zero
move input: worst 4.5e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
time-optimal path input: worst 4.5e-10 against sim-cli run --path --time-optimal
t-gantry  (FMI 2.0): 0 validator problems, 115 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
FMU state: restored bit for bit, serialized 3043 bytes and restored bit for bit; directional derivative and finite difference zero
move input: worst 4.7e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
time-optimal path input: worst 4.5e-10 against sim-cli run --path --time-optimal
single-axis  (FMI 2.0): 0 validator problems, 61 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
FMU state: restored bit for bit, serialized 8569 bytes and restored bit for bit; directional derivative and finite difference zero
move input: worst 4.6e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
time-optimal path input: worst 4.5e-10 against sim-cli run --path --time-optimal
t-gantry crates/machine-t-gantry/exct-30.toml (FMI 2.0): 0 validator problems, 113 outputs, 101 rows, worst 5.0e-10 (axis.z.friction_load_scale): ok
FMU state: restored bit for bit, serialized 5145 bytes and restored bit for bit; directional derivative and finite difference zero
move input: worst 4.5e-10 against sim-cli run --move; log categories: one logEvents message, none with logging off
time-optimal path input: worst 4.5e-10 against sim-cli run --path --time-optimal
machines/h-bot.toml  (FMI 3.0): 0 validator problems, 110 outputs, 101 rows, worst 4.9e-10 (motor.b.torque_command): ok
t-gantry  (FMI 3.0): 0 validator problems, 115 outputs, 101 rows, worst 5.0e-10 (axis.x.position): ok
```

Die Ausgaben von davor bleiben, wie sie waren: Ihre Anzahlen sind die der damaligen FMUs.

Nicht ausgeführt: `fmusim` der Modelica Association (Reference-FMUs) und der FMU Compliance Checker. Keines von beiden ist in einem Paketverzeichnis veröffentlicht: `pip index versions` findet keine Distribution namens `fmusim`, `reference-fmus`, `fmi-compliance-checker` oder `fmucheck`, und conda ist hier nicht installiert. Beide werden als Binärdateien in GitHub-Releases verteilt, die nicht heruntergeladen wurden.

## Import in andere Werkzeuge

Der Import in Simulink und Dymola wurde hier **nicht geprüft**: Keines der beiden stand zur Verfügung. OpenModelica 1.27.1 stand zur Verfügung (siehe seinen Abschnitt). Die Schritte folgen den dokumentierten Menüs der Werkzeuge. In jedem Werkzeug muss der Kommunikationsschritt ein ganzzahliges Vielfaches von `sim.dt_s` sein (62,5 µs in den mitgelieferten Konfigurationen); den Standardschritt der FMU nehmen, `profile.setpoint_interval_s` (10 ms), außer dieses Intervall wird in der Konfiguration geändert.

### Simulink

Simulink importiert FMUs für FMI 2.0 Co-Simulation mit dem FMU-Block; MathWorks führt den Import von FMI 3.0 Co-Simulation ab R2023b (die Versionshinweise des eigenen Release prüfen).

1. Die FMU schreiben (`sim-cli fmu t-gantry --out t-gantry.fmu` oder mit `--fmi 3`).
2. Im Library Browser Simulink Extras > FMU Import öffnen und den FMU-Block ins Modell ziehen (oder auf die Arbeitsfläche klicken, `FMU` tippen und den Block wählen).
3. Den Block öffnen und als FMU-Namen die `.fmu`-Datei angeben. Der Block zeigt `command.setpoint.<Achse>` und `command.enable` als Eingangsports und die gewählten Ausgänge als Ausgangsports.
4. Die Kommunikationsschrittweite des Blocks auf 0,01 s setzen (oder ein anderes ganzzahliges Vielfaches von `sim.dt_s`) und einen Löser mit fester Schrittweite verwenden, dessen Schritt sie teilt.
5. Im Parameterreiter bei Bedarf `config_file` oder die Schalter `effects.<Name>` setzen; nach der Initialisierung sind sie fest.
6. Die Sollwerteingänge mit dem Regler- oder SPS-Modell verbinden und starten.

### OpenModelica

Geprüft mit OpenModelica 1.27.1 (64 Bit, Windows) am 14. November 2026. OpenModelica rechnet diese FMUs mit OMSimulator, seinem Co-Simulationswerkzeug, nicht als Modelica-Blöcke:

- **OMSimulator 2.1.3, das mit OpenModelica 1.27.1 kommt**, rechnete die FMUs nach FMI 2.0 des T-Portals, des Delta D3 und der H-Bot-Maschinendatei 1 s lang im Standardschritt von 0,01 s (`OMSimulator t-gantry.fmu --stopTime=1.0 --stepSize=0.01 --resultFile=result.csv`). Jeder Ausgang stimmt mit `sim-cli run` bis auf 5,0e-10 seines Höchstwerts überein, die Rundung der 9 Stellen der Befehlszeile. Diese Version lehnt FMI 3.0 ab („unsupported FMI version“); OMSimulator 3.0 (aus PyPI, oben) rechnet beide.
- **OMEdits File > Import > FMU** (`importFMU` des Compilers) macht nur aus FMUs für FMI 2.0 **Model Exchange** Modelica-Blöcke; diese Co-Simulation-FMUs lehnt es ab („Only FMI 2.0 ModelExchange is supported“), und dieser Export hat kein Model Exchange (siehe [warum](#warum-es-kein-model-exchange-gibt)).
- FMIL, die FMI-Bibliothek von OpenModelica und anderen Werkzeugen, meldete beim Lesen der Beschreibung nach FMI 2.0 einen Fehler: Sie verlangt einen Startwert an der unabhängigen Variable `time`, den der Standard dort verbietet. Seit dem 14. November lässt die Beschreibung nach FMI 2.0 `time` weg (der Standard nimmt sie dann stillschweigend an; ihre Wertreferenz antwortet weiter), und FMIL liest sie ohne Meldung. Die Beschreibung nach FMI 3.0 führt sie auf.

In OMEdit öffnet File > New SSP Model ein OMSimulator-Modell, dem die FMU als Komponente hinzugefügt und mit anderen FMUs verbunden wird.

### Dymola

Dymola importiert FMUs für FMI 2.0; für den Import von FMI 3.0 die Dokumentation der eigenen Dymola-Version prüfen.

1. File > Import > FMU..., die `.fmu`-Datei wählen.
2. Im Importdialog Co-Simulation wählen (diese FMU hat keinen Teil für Model Exchange) und bestätigen. Dymola erzeugt einen Modelica-Block, der die FMU aufruft.
3. Den Block in ein Modell ziehen, die Sollwerteingänge verbinden und mit einem Ausgabeintervall simulieren, das ein ganzzahliges Vielfaches des Kommunikationsschritts ist.
