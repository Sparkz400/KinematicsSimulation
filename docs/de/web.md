# Der Simulator im Browser (WebAssembly): 3D-Ansicht, Verläufe und Auslegungsprüfung

Kern, Maschinen, Maschinendateien, Katalog und Analyse lassen sich für `wasm32-unknown-unknown` bauen. `crates/sim-wasm`
stellt sie über einige C-ABI-Funktionen bereit, und `crates/sim-wasm/web/index.html` ist eine statische Seite, die das
Modul lädt: eine Maschine wählen (eingebaut, eine der Maschinendateien aus `machines/` oder eine TOML- oder JSON-Maschinendatei,
geöffnet oder in den Editor eingefügt), ihre Konfiguration bearbeiten, ihren Zyklus oder einen Pfad fahren, und die
Seite zeigt die Maschine in 3D mit ihren Hindernissen und der Spur des Werkzeugs, Zeitverläufe von Moment, Drehzahl und
Schleppfehler je Motor und eine Auslegungsprüfung mit jedem Prüfurteil, jeder Spalte von `sim-cli analyze` und den
Arbeitspunkten über der Drehmoment-Drehzahl-Kennlinie. Dazu ein Frequenzgang und eine Anpassung von Massen und Reibung
an eine gemessene Aufzeichnung, die Fehlerbänder, die Motorsuche im Katalog und der Auslegungsbericht als PDF. Ein
Umschalter oben führt in die einfache Ansicht der App mit wenigen Schiebereglern und einer Ampel. Nichts verlässt den Browser; ein Server muss nur zwei Dateien ausliefern. Die Seite ist
deutsch und englisch (Umschalter oben; zuerst die Sprache des Browsers).

Sie ist die Werkbank ohne Installation: jede eingebaute Maschine und jede Maschinendatei aus `machines/` in der Auswahl;
ein Formular über der Konfiguration (Motor, Einspeisung, Getriebe, Antrieb, Riemen und Achse aus dem Katalog, Massen und
Nutzlast, die Profilgrenzen der Achsen, die Verstärkungen des Drehzahlreglers und hinter einem Filter jede andere Zahl),
das eine Änderung in das TOML der Konfiguration selbst schreibt und deren Kommentare behält; die Konfiguration als
TOML-Datei gespeichert und aus einer geöffnet; die Tabelle der Prüfurteile von `sim-cli verdicts` mit der Reserve jeder
Prüfung; Scopes von Lage, Drehzahl, Moment, Strom, Schleppfehler und Übertemperatur der Wicklung je Motor über einen
Durchlauf des Zyklus oder den Lauf eines Pfads, mit Zoom und den Werten unter dem Zeiger; und ein Link zum Teilen, der
die geänderten Werte im Fragment der URL trägt.

**Live-Seite:** https://sparkz400.github.io/KinematicsSimulation/, aus `main` vom Workflow
[`pages.yml`](../../.github/workflows/pages.yml) gebaut, wenn eine Version veröffentlicht wird, und von Hand.

## Bauen und öffnen

```bash
rustup target add wasm32-unknown-unknown
cargo build -p sim-wasm --profile wasm --target wasm32-unknown-unknown
cp target/wasm32-unknown-unknown/wasm/sim_wasm.wasm crates/sim-wasm/web/
python -m http.server 8765 -d crates/sim-wasm/web
```

Dann http://localhost:8765/ öffnen. Browser laden WebAssembly nur über HTTP, nicht aus einer `file://`-Seite; jeder
statische Dateiserver genügt. Zum Veröffentlichen `index.html` und `sim_wasm.wasm` auf einen beliebigen statischen Host
kopieren. Der CI-Job `wasm` baut beides und hebt es als Artefakt `sizing-page` auf; `pages.yml` baut es ebenso und
veröffentlicht es auf GitHub Pages.

Das Profil `wasm` (Wurzel-`Cargo.toml`) ist das Release-Profil mit Link-Time-Optimierung und einer Codegen-Einheit: am
T-Portal etwa 5 % schneller und 10 % kleiner als `--release` (14. November 2026). Kein wasm-bindgen, kein wasm-opt und
keine JavaScript-Werkzeuge; `cargo` ist das einzige Bauwerkzeug. Das Modul hat 15.265.665 Byte (26. Dezember 2026,
mit den eingebauten Maschinendateien und dem Katalog; die Seite übersetzt es einmal für ihre drei Worker).

## Geschwindigkeit

Die Seite übersetzt das Modul einmal und lässt es in drei Web Workern laufen, damit sie bedienbar bleibt: einer rechnet die
3D-Ansicht, einer beantwortet, was die Seite beim Bedienen fragt (Texte, Formular, Schieberegler), einer rechnet die
Analysen, eine nach der anderen. Jeder Worker hat seine eigene Instanz und damit seine eigenen Maschinendateien; die Seite
gibt eine geöffnete Datei allen dreien. „Abbrechen“ beendet den Worker der Analysen, woran er auch rechnet, und startet
einen neuen mit denselben Maschinendateien. Das Modul
importiert drei Funktionen: `env.now()`, die Uhr der Seite in Sekunden seit 1970 für das Datum im Nachweis eines
Ergebnisses, `env.early(ptr, len)`, was eine Anfrage vor ihrer Antwort zu sagen hat (JSON, siehe unten), und `env.progress(sekunden, läufe, von)`, das es während einer Anfrage aufruft, alle 0,5 s simulierter Maschinenzeit, mit der
Zahl der fertigen und der geplanten Läufe (Suche, Fehlerbänder) (`sim_components::analysis::on_step` zählt die Grundschritte); der Worker schickt das an die Seite, die
„Auslegung: bisher 12.0 s Maschinenzeit simuliert“ zeigt und danach dasselbe für die Scopes. Es ist simulierte Zeit,
kein Anteil: Der Warmstart rechnet Durchläufe, bis die Erwärmungen stehen, die Gesamtzeit ist vorher nicht bekannt. Auf
dem T-Portal brauchten die beiden Anfragen der Seite in Chrome 11,8 s (13. Dezember 2026), während ein 50-ms-Takt der
Seite weiterlief (240 von 240). Der Worker der
Ansicht beantwortet eine Anfrage nach der anderen mit der ganzen seit der letzten geschuldeten Simulationszeit (höchstens
0,25 s, sodass eine für Echtzeit zu langsame Maschine zurückfällt, statt Arbeit aufzustauen), und gibt das Bild als
übertragene Kopie zurück.

Gemessen am 14. November 2026 auf dem Entwicklungsrechner, während andere Builds liefen: Die Standardkonfiguration des
T-Portals rechnet 10 s in 0,70 s Prozessorzeit im Modul (Node 24, dasselbe wasm), etwa 14-fache Echtzeit mit den Proben
der Verläufe; das Modul aus dem Release-Profil ohne LTO brauchte 0,86 bis 1,05 s. Im kopflosen Chrome (Software-WebGL)
lief die Seite das T-Portal mit 1,01-facher Echtzeit, die Auslegungsprüfung daneben brauchte 4,0 s. Das frühere Drittel
der Echtzeit ließ sich nicht nachstellen: Das Modul selbst war auch damals etwa zehnmal schneller als Echtzeit; was die
Seite im Hauptthread darum tat (die Prüfung blockierte ihn, jedes Bild wartete auf den Schritt), liegt jetzt in Workern.

## Anfragen

Die Seite schreibt eine Anfrage in den Speicher aus `alloc`, ruft `call(kind, ptr, len)` und liest die Antwort, JSON, aus
`out_ptr()` und `out_len()`; `call` gibt 0 für ein Ergebnis zurück und 1 für `{"error": "..."}` mit der Meldung des
Simulators.

Eine Anfrage hat Zeilen: die Maschine, die Sprache (`en`, `de`) mit Optionen dahinter, durch Leerzeichen getrennt, dann
die Konfiguration als TOML (leer: die Standardkonfiguration), und nach einer Zeile `---` der Text, den eine Option nennt
(ein Pfad, eine Aufzeichnung). Eine Maschine ist eine eingebaute ID (`t-gantry`), eine Maschinendatei aus `machines/` im
Modul (`file:corexy.toml`) oder eine von der Seite übergebene (`upload:<Dateiname>`).

| Anfrage | Zeilen | Antwort (JSON) |
| --- | --- | --- |
| 0 | Sprache | jede Maschine: `[{"id", "name", "file", "of"}]`, die eingebauten (mit `use`, `plain` und `what`: Gruppe, schlichter Name und Satz ihrer Karte in der einfachen Ansicht), dann die Maschinendateien unter ihrem eigenen `[machine]`-Namen (übersetzt, wo der Name ein Übersetzungsschlüssel ist, sonst wie die Datei ihn schreibt); `of` ist die eingebaute Maschine, deren Namen eine Datei trägt (die Seite schreibt „Dateiform der eingebauten Maschine“ dazu), sonst null |
| 1 | Maschine | `{"config"}`: die Standardkonfiguration (einer Maschinendatei: die Datei) |
| 2 | Maschine, Sprache und Optionen, Konfiguration | die Auslegungsprüfung: `machine`, `cycle_s`, `tripped`, `warnings`, die maschinenweiten Spalten von `sim-cli analyze`, `motors` (jede Spalte je Motor von `sim-cli analyze` unter ihrem Namen, `points` die Arbeitspunkte, `curve` der Umriss der Spitzenkennlinie, `s1` der Dauerbetrieb), `verdicts` (Prüfung, Beschriftung, Motor, Wert, Grenze, Reserve, ok, `undecided`), `numerics` (null: nicht geprüft; mit der Option `numerics` die Zeilen von `sim-cli numerics`: `id`, `label`, `motor`, `unit`, `value`, `error`, `sampling_error`, `order`, `undecided`) und bei einem Zyklus `simple`: das Ergebnis in den Worten der einfachen Ansicht (`light`, `sentences`, `estimates`, `figures`). Vorab: `{"rough"}`, `simple` allein aus dem ersten Durchlauf, und mit `numerics` `{"run_s"}`, die vom eigenen Lauf simulierten Sekunden |
| 3 | Maschine, Sprache und Optionen, Konfiguration | startet die 3D-Ansicht: `{"dt_s", "low", "high", "motors", "sample"}`: Grundschritt, die Ecken des Quaders um die Szene in der Startpose, die Motoren und die Zahlen je Probe |
| 4 | Dateiname, Sprache, Maschinendatei (TOML, oder JSON nach der Endung `.json` des Namens) | `{"id", "name", "config"}`: die Datei geprüft wie von `sim-cli --machine-file` (ein Fehler nennt Datei und Zeile; eine JSON-Datei wird zuerst in TOML gewandelt wie von `sim_machines::load_file`) |
| 5 | Maschine, Sprache und Optionen, Konfiguration | `{"motor", "amplitude_nm", "points": [[Frequenz Hz, Verstärkung rad/s je N m, Phase °]], "note"}` wie `sim-cli sweep`; `note` nennt die ausgelassenen Frequenzen (die Maschine ist dorthin gedriftet, wo ihr Modell keine Antwort hat, oder nie eingeschwungen), leer, wo keine war |
| 6 | Maschine, Sprache und Optionen, Konfiguration, `---`, Aufzeichnung, eine Zeile `%%%`, Zuordnungsdatei, eine Zeile `%%%`, gemessener Frequenzgang (jedes darf leer sein, nicht Aufzeichnung und Frequenzgang zugleich) | `{"rows": [[Größe, von, Konfiguration, angepasst, Standardfehler]], "advice", "units"}` wie `sim-cli fit`: die Aufzeichnung in den Spalten des Simulators oder über die Zuordnungsdatei (`--map`); Option `stiffness` (`stiffness-key=` für einen anderen Schlüssel als den der Riemen) wie `--stiffness`; der Frequenzgang mit `motor=K`, `amplitude=NM` wie `--sweep` |
| 7 | Sprache, dann Übersetzungsschlüssel, einer je Zeile | `{Schlüssel: Text}`: die Texte der Seite (`crates/sim-wasm/i18n/*.ftl`) und diese Schlüssel aus den Übersetzungen des Simulators |
| 8 | Maschine, Sprache, Konfiguration | das Formular: `params` (`path`, `group`, `label`, `value` als TOML-Text: jede Zahl außer `[effects]` und `[bounds]`, beschriftet wie im Parameterbereich der App) und `parts` (`key`, `value`, `options`: die Einspeisungen, die Motoren der Einspeisung der Konfiguration, die Getriebe, die an den genannten Motor passen, die Antriebe der Einspeisung, die Riemenachsen) |
| 9 | Maschine, Sprache, Konfiguration, `---`, Zeilen `Pfad = Wert` | `{"config", "changed", "compact"}`: die Werte über ihren eigenen Text in der Konfiguration gesetzt (Kommentare und Anordnung bleiben; ein unbekannter Schlüssel oder ein anderer Typ wird abgelehnt, wie `Config::set_text` ihn ablehnt), jeder Wert, der von der Vorgabe der Maschine abweicht, als Zeile `Pfad = Wert`, und ob diese Zeilen auf der Vorgabe die Konfiguration wiedergeben |
| 10 | Maschine, Sprache, Konfiguration | die Scopes: `step_s`, `time`, `signals` (`id`, `label`, `unit`) und je Motor `data`, ein Feld je Signal: `angle`, `speed`, `torque`, `current`, `following_error`, `winding_temperature` eines Durchlaufs des Zyklus, wie `record_cycle` (`sim-cli compare`) ihn aufhebt, oder mit der Option `path` des Laufs eines Pfads aus dem Stillstand bis 0,3 s nach seinem Ende, einmal je Millisekunde, 6 signifikante Stellen |
| 11 | Dateiname, Sprache, ihr Text | `{"text", "notes"}`: eine Konfiguration oder Maschinendatei einer früheren Version, wie diese sie liest (`sim_core::upgrade`), und eine Zeile zu allem, was dafür geändert wurde |
| 12 | Maschine, Sprache, Konfiguration | die Fehlerbänder des Zyklus der Konfiguration wie `sim-cli verdicts --bands`: `summary`, `all_pass`, `rows` (`check`, `label`, `motor`, `low`, `high`, `limit` kleinste und größte Grenze, `ok` des schlimmsten Falls, `share` der bestandenen Läufe, %); ohne `[bounds]` abgelehnt |
| 13 | Maschine, Sprache und Optionen, Konfiguration | die Motoren des Katalogs am Zyklus der Konfiguration, gereiht wie von `sim-cli search`: `rows` (`motor`, `gearbox`, `drive`, `supply`, `mass`, `cost`, `ok`, `check` die knappste Prüfung oder warum nicht gerechnet wurde, `share` Wert durch Grenze, `set` die Zeilen, die die Teile mit Anfrage 9 in die Konfiguration schreiben) |
| 14 | Maschine, Sprache und Optionen, Konfiguration | `{"pdf"}`: der Bericht von `sim-cli report` in base64 |
| 15 | Maschine, Sprache, Konfiguration, `---`, eine Änderung oder nichts | was die einfache Ansicht von einer Konfiguration zeigt: `config` ihr Text, `dials` (`slider`, `label`, `hint`, `unit`, `value`, `min`, `max`, `decimals`), `faults` (`label`, `on`), `hidden` die Werte, die beide nicht zeigen. Die Änderung: `start` (eine Konfiguration, die noch die der Maschine ist, wird die, mit der diese Ansicht beginnt), `dial N WERT`, `fault N on` oder `off` |
| 16 | Maschine, Sprache, Konfiguration | „Mach, dass es klappt“: `{"config", "lines"}`, eine Einstellung, die jede Prüfung besteht, und was dafür geändert wurde; `config` ist null, wo keine gefunden wurde, mit dem, was stattdessen zu ändern ist. Vorab in derselben Form: die erste Einstellung, die klappt, während nach einer besseren gesucht wird |
| 17 | Maschine, Sprache | die Namen der bisherigen Kräfte der Ansicht in der Reihenfolge der Nummern, die ihre Pfeile tragen: `["Riemenkraft", …]` |

Optionen: `path` fährt den Pfad nach `---` (Format: `sim_components::path`, die Datei von `sim-cli --path`) ab der
Startpose statt des Zyklus, in den Achsgrenzen oder mit `time-optimal` so schnell, wie die Motoren können (Anfragen 2
und 3); Anfrage 2 warnt wie `sim-cli`, wo der geplante Pfad von den gegebenen Geraden und Bögen abweicht. `motor=K`,
`from=HZ`, `to=HZ`, `count=N`, `amplitude=NM` stellen den Frequenzgang wie bei `sim-cli sweep` ein (die Seite fragt 40
Punkte statt 120 an: jeder ist ein eigener Lauf). `series=ANFANG` beschränkt Anfrage 13 auf Artikelnummern, die so
beginnen, `supply=NAME` nimmt diese Einspeisung statt der der Konfiguration, `supply=all` jede. `bands` nimmt die
Fehlerbänder in den Bericht auf (Anfrage 14), `numerics` den numerischen Fehler jeder Größe und Prüfung in die
Auslegungsprüfung und den Bericht (Anfragen 2 und 14).

## Was gerechnet wird

Dieselbe Rechnung wie `sim-cli verdicts` und `sim-cli analyze` für den Zyklus der Konfiguration oder den Pfad: ein
Durchlauf, gemessen, nachdem die Maschine in den Zyklus eingeschwungen ist, oder der Pfad einmal durchgefahren,
beurteilt gegen die Motor- und Antriebsdaten und die `[ratings]` der Konfiguration, mit jeder Spalte, die
`sim-cli analyze` schreibt (Gehäuseerwärmung, Überlast des Antriebs, Effektiv- und Spitzenstrom, Energien,
Zwischenkreis, Lebensdauern, Riemenspannung, Bahn- und Folgefehler, Änderung beim Warmstart). Fehlerbänder, Motorsuche und Bericht gelten dem Zyklus der Konfiguration, auch wo ein Pfad gewählt ist. Was die Seite nicht
gibt: `--breakdown` und `--budget` von `analyze` (die Effektansichten; die Seite rechnet ohne sie, wie `verdicts`), die
Stichproben und die schlimmste Ecke von `verdicts` und die weiteren Optionen der Suche (Getriebereihen, Achsen, Preise,
Lastgemische).

Unter den Prüfurteilen sagt die Seite, dass der numerische Fehler nicht geprüft ist. Mit dem Haken bei „numerischer
Fehler“ rechnet die Auslegungsprüfung den Zyklus oder den Pfad fünfmal mehr (mit dem Schritt, seiner Hälfte und seinem
Viertel und einmal an jedem zweiten Schritt abgelesen:
[wie weit die Numerik eine Größe falsch haben kann](modellreferenz.md#wie-weit-die-numerik-eine-größe-verfälscht-haben-kann)) und zeigt Fehler und Ordnung jeder Größe
und Prüfung wie `sim-cli numerics`; eine Prüfung, die um weniger als ihren Fehler besteht, steht als unentschieden da, und
die Zusammenfassung nennt sie nicht bestanden. Nacheinander ist das das 13- bis 26-Fache der Prozessorzeit der Prüfung
allein (24. Dezember 2026, Node 24: 44 s zu 2,6 s am T-Portal, 4,6 zu 0,3 s an der Einzelachse, 7,7 zu 0,4 s am Delta, 14,5 zu
1,1 s am SCARA, 33 zu 1,3 s an der CoreXY-Datei). Die Restzeit steht neben dem Knopf, aus dem bisher Gerechneten geschätzt,
ein Lauf mit einem Viertel des Schritts wie vier mit dem ganzen gezählt; „Abbrechen“ beendet es und lässt das Ergebnis davor
stehen.

Eine Größe, deren Effekt aus ist, zeigt „–“ (null in der Antwort), nicht die 0, die die Analyse darin lässt: die
Erwärmung des Gehäuses ohne `effects.motor_thermal_nodes`, die Überlast des Antriebs ohne `effects.drive_overload`,
Energie und mittlere Leistung des Bremswiderstands und die Spitzenspannung im Zwischenkreis ohne `effects.dc_link`, das
ins Netz Zurückgespeiste ohne `effects.regenerative_supply`, der Bahnfehler beim Verfolgen im Zyklus und der Fehler im
Verweilen auf einer Bahn (wie in der Tabelle der App). Die Fehler des Werkzeugorts (in m) sind „–“ an einer Maschine
ohne Achse in m, die Fehler seiner Drehung (in rad) an einer ohne Achse in rad. Eine 0, die bleibt, ist gemessen: ein
Bremswiderstand, der nie zuschaltete, ein Riemen, der nie durchhing.

Die Zahlen stimmen mit denen der Kommandozeile auf drei bis vier gültige Stellen überein, nicht bitgenau: WebAssembly
rechnet `sin`, `exp` und Ähnliches mit Rusts libm, der native Build mit der Mathematikbibliothek der Plattform, und die
Simulation verstärkt die Unterschiede im letzten Bit. Ein
gemessenes Beispiel: 0,4600761 N m Spitzenmoment im Browser gegen 0,4601061 N m aus `sim-cli`. Ein Urteil nahe an seiner
Grenze kann deshalb anders ausfallen. Unter `[parts]` genannte Teile kommen aus dem eingebauten Katalog.

Die Arbeitspunkte sind die der Analyse (Motordrehzahl und -moment, einmal je Millisekunde), über dem Umriss von
`DriveParams::torque_curve` (Spitzenmoment von Motor und Antrieb in beide Richtungen, an den Ecken und 40 Drehzahlen
dazwischen, damit sich eine Kennlinie mit Feldschwächung krümmt) und dem S1-Kasten (Bemessungsmoment bis zur
Bemessungsdrehzahl), wie in der App.

Die Tabelle der Prüfurteile gibt Wert und Grenze aus wie `sim-cli verdicts` (vier signifikante Stellen, kein Exponent),
und „Als CSV speichern“ schreibt dessen Zeilen `check,motor,value,limit,result,unit,source,note` (die letzten drei wie
bei [`sim-cli verdicts`](benutzerhandbuch.md)). Die Tabelle nennt die Quelle jeder Grenze, zeigt eine Lebensdauer über
10^6 h als „> 1e6“ ohne Reserve und führt die Prüfungen auf, die nicht beurteilt wurden, mit dem Grund; die
Zusammenfassung zählt sie und sagt dann nie, alles sei bestanden. Die Reserve ist die des Auslegungsberichts: was von der
Grenze übrig ist, 1 − Wert / Grenze, oder 1 − Grenze / Wert bei einer Prüfung, die über ihrer Grenze bleiben muss
(`analysis::utilisation`); eine Prüfung besteht genau dort, wo sie nicht unter 0 liegt, und eine unter 10 % kennzeichnet
die Seite rot.

## Wozu ein Ergebnis gehört

Eine Analyse liest Maschine, Konfiguration und Pfad einmal, wenn sie beginnt, und alle ihre Anfragen nehmen diese: Die
Prüfurteile und die Scopes eines Laufs gelten immer derselben Konfiguration, was auch inzwischen getippt wird. Ein
Ergebnis, dessen Maschine, Konfiguration oder Bewegung nicht mehr die der Seite ist, wird blass und sagt es, auch eines,
das erst nach der Änderung eintrifft; zurück bei der früheren Konfiguration verschwindet der Hinweis. Die 3D-Ansicht sagt
dasselbe von ihrem Lauf, bis zum Neustart. Eine andere Maschine bricht ab, was läuft, und löscht jedes Ergebnis. (Vor
1.2.1 ließ eine im Editor getippte Konfiguration die Ergebnisse der früheren wortlos stehen, und eine Änderung während
eines Laufs gab die Prüfurteile der einen mit den Scopes der anderen Konfiguration.)

## Die einfache Ansicht

Die einfache Ansicht der App nach denselben Regeln (`sim_components::simple`): die Maschinen nach ihrem Zweck, die
Schieberegler und Fehler, die jede Maschine anbietet, und nach „Start“ die Ampel, das Ergebnis in einfachen Worten, Zeit,
Teile je Stunde, Strom und Genauigkeit. Zuerst steht dort ein grobes Ergebnis der ersten Runde, nie grün, bis der ganze
Lauf beurteilt ist. „Mach, dass es klappt“ repariert und verlangsamt den Zyklus, bis jede Prüfung bestanden ist, und setzt
diese Einstellung sofort ein; dann probiert es stärkere Motoren, wo nur die Antriebe versagen und die Suche keine zwei Minuten
brauchte, sonst eine schnellere Einstellung, die an ihre Stelle tritt. „Abbrechen“ lässt die erste stehen. An der Einzelachse
mit der schwersten Last bei der kürzesten Zeit war die erste Einstellung nach 1,3 s da, die bessere nach 11,7 s (kopfloses
Chrome, 24. Dezember 2026). Die Änderung lässt sich rückgängig machen. Die Konfiguration
dahinter ist dieselbe wie in der Expertenansicht.

## Scopes, das Formular und der Link zum Teilen

„Auslegung prüfen“ rechnet nach den Prüfurteilen die Scopes: den Zyklus der Konfiguration noch einmal, über seinen
zweiten Durchlauf aufgezeichnet wie von `sim-cli compare`, eine Zeile je Millisekunde (ein Durchlauf von mehr als 30 s
behält jede n-te Zeile, höchstens 30.000). Ein Diagramm je Signal, jeder Motor in seiner Farbe. Ziehen über einen Scope
vergrößert diesen Abschnitt, Strg + Mausrad (oder eine Pinch-Geste auf dem Trackpad) zoomt um den Zeiger, das einfache
Mausrad scrollt die Seite, ein Doppelklick oder „Zoom zurücksetzen“ zeigt den ganzen Durchlauf; die Zeit am Zeiger und
der Wert jedes Motors dort stehen in der Ecke jedes Scopes. Jede Pixelspalte zeichnet den kleinsten und größten Wert
ihrer Zeilen, wie die Zeitverläufe. Mit einem Pfad statt des Zyklus zeichnen sie den Lauf des Pfads aus der Startpose
auf, von seinem Anfang bis 0,3 s nach seinem Ende (wie die Auslegungsprüfung ihn rechnet); ein Pfad, der länger als 30 s
läuft, wird vom Anfang an in jeder n-ten Millisekunde aufgezeichnet, n aus seiner Dauer gewählt, sodass die Seite nie
jede Millisekunde davon hält.

Das Formular ist Anfrage 8 über der Konfiguration im Editor. Ein geändertes Feld geht an Anfrage 9, die den Wert über
seinen eigenen Text in der Konfiguration schreibt (so speichert auch die App eine Konfiguration über ihre Datei), und die
3D-Ansicht startet damit neu; die Auslegungsprüfung wird von Hand noch einmal gerechnet, und bis dahin bleibt ihr letztes
Ergebnis mit Hinweis stehen. Das Feld eines Teils nimmt jeden
Namen und bietet die des Katalogs an (ein Getriebe nur zu einem genannten Motor); leer behält es die eigenen Werte der
Konfiguration. „Konfiguration öffnen…“ liest eine TOML-Konfiguration in den Editor, „Konfiguration speichern“ schreibt den
Text des Editors als `<Maschine>.toml`.

Der Link zum Teilen ist die Adresse der Seite mit einem Fragment (hinter `#`, das Browser nicht an einen Server
schicken): `m=<Maschine>`, dann `set=<Pfad> = <Wert>` für jeden Wert, der von der Vorgabe der Maschine abweicht, oder, wo
diese Zeilen die Konfiguration nicht wiedergeben (ein geändertes Feld von Werten, etwa ein Zyklusabschnitt), `toml=` die
ganze Konfiguration, mit Deflate gepackt und in base64url; `path=` und `optimal=1` für einen Pfad, `simple=1` für die einfache Ansicht. Die Seite hält ihre
Adresse aktuell, während sich die Konfiguration ändert, und „Link zum Teilen kopieren“ kopiert sie; wer ihn öffnet, bekommt
Maschine, Konfiguration und Pfad gesetzt. Eine von der Platte geöffnete Maschinendatei hat keinen Link: Ihr Text ist nicht
im Modul dessen, der den Link öffnet.

## 3D-Ansicht, Verläufe und Spur

Anfrage 3 stellt die Maschine ruhend in ihre Startpose, startet Zyklus oder Pfad und antwortet Grundschritt, Quader um die
Szene für die Kamera, die Motoren und die Zahlen je Probe. Dann rechnet `frame(seconds)` die Simulation um so viele
Sekunden weiter (ganze Grundschritte) und gibt einen Zeiger auf `frame_len()` 32-Bit-Gleitkommazahlen zurück, kein JSON:

| Zahlen | was |
| --- | --- |
| 9, der Kopf | Simulationszeit (s), Zykluszeit (s, der letzte ganze Durchlauf von einem Beginn des Zyklus bis zum nächsten; NaN vor dem ersten), x, y, z des Werkzeugs in der Szene (m; NaN, wo die Maschine keine Abbildung hat), Anzahl der Teile, der Hindernisse, der Proben, der Pfeile |
| 24 je Teil | das Netz (jedes von der Größe 1 um den Ursprung, runde entlang y: 0 Quader, 1 Zylinder, 3 halber Quader, entlang y geschnitten, 4 Kabel, 5 Spindel, 6 Nutenprofil, 7 Platte mit Schrauben, 8 Motor, 9 runder Motor, 10 Riemenscheibe, 11 Stange mit Kugelköpfen, 12 Getriebe; eine Platte beliebigen Umrisses, etwa eine Kurvenscheibe, braucht einen Eintrag je Dreieck), die 4×4-Matrix, die das Netz auf das Teil bringt (spaltenweise, Szenenkoordinaten, z nach oben), die Farbe (Rot, Grün, Blau in 0..1), wie metallisch und wie rau es ist (0..1), das Maß seiner Fase, Schrauben oder Kugeln (m) und die Steigung seines Gewindes oder die Teilung seiner Zähne (m) |
| 24 je Hindernis | wie ein Teil, Netz 2: der Würfel durchscheinend, auf den Quader des Hindernisses gestreckt; grau, rot, solange ein Teil es berührt |
| 24 je Pfeil | wie ein Teil, Netz 13: eine Kraft, an der Stelle der Farbe ihre Größe (N) und die Nummer ihres Namens (Anfrage 17); Netz 14: das Moment eines Motors, dort das Moment (N m), der Motor und der Winkel, um den der Pfeil um die Welle geht (rad) |
| `sample` je Probe | eine je Millisekunde seit dem letzten Bild: Zeit, x, y, z des Werkzeugs, sein Abstand von der Planposition (m), dann je Motor kleinster und größter Wert von Moment, Momentensollwert (N m), Drehzahl, Drehzahlsollwert (rad/s) und Schleppfehler (rad) über die Grundschritte dieser Millisekunde |

`frame` lehnt eine Zeit ab, die nicht endlich, kleiner als 0 oder größer als 60 s ist: Es gibt null zurück und lässt den
Fehler als Antwort bei `out_ptr`. (Eine unendliche Zeit trieb die Schrittzahl bis zur größten Ganzzahl und hängte die
Seite auf.)

Die Matrix trägt die Form des Teils mit seiner Lage: Ein Riementrum ändert seine Länge, während die Maschine fährt, und
die Zahl der Riemenstreifen kann sich von einem Bild zum nächsten ändern; die Seite zeichnet also, was das Bild enthält.
Die Farben sind die der Desktop-App (`scene::part_color`; Grautöne nahe Schwarz sind aufgehellt, sonst ist ein dunkler Arm ein
Loch im Bild), ebenso die Arten der Details: Welches Netz und welche Oberfläche ein Teil bekommt, sagen die Wörter seiner Kennung.

Die Seite zeichnet mit WebGL2 ohne Bibliothek: die Teile als gefasten Stahl, Lack, Gummi oder Kunststoff unter einer Lampe
und dem Licht eines Studios, auf einem Boden mit Raster (die Weite steht in der Legende: eine Zehnerpotenz), mit den Schatten
der Lampe, weicher, je weiter sie fallen, und einer Abdunklung, wo ein Teil dicht über dem Boden steht. Teile eines Netzes
sind ein Zeichenaufruf. Eine Maschine mit mehr als 300.000 Dreiecken (60.000 auf dem Touchscreen) wird mit gröberen Netzen
gezeichnet. Die Seite zeichnet nur, wenn sich etwas geändert hat: ein Bild der Maschine, die Kamera, die Größe, das
Farbschema; nicht, solange sie verdeckt, aus dem Blick gescrollt oder angehalten ist. Gezeichnet werden höchstens zwei Pixel
auf einen der Seite und drei Millionen insgesamt.

„Kräfte und Drehmomente“ zeigt die Pfeile der App: die Kräfte über 0,5 N, die die Szene nennt (Riemen, Stangen, Seile,
Gelenke, Führungen, Werkzeug), und um jede Motorwelle ihr Drehmoment ab 0,01 N m, in der Richtung, in der es die Welle dreht.
Sie wachsen mit dem Logarithmus des Werts, und was einen verdeckt, lässt ihn durchscheinen. Jeder Wert steht unter dem Bild.

Das einfache Mausrad scrollt die Seite (ein Hinweis über der Ansicht sagt, wie man zoomt). Maus: Ziehen dreht,
Umschalt + Ziehen oder Ziehen mit rechter oder mittlerer Taste verschiebt, Strg + Mausrad (auf dem Mac Cmd; eine
Pinch-Geste auf dem Trackpad wirkt ebenso) zoomt um den Zeiger, die Tasten „+“ und „−“ zoomen um die Mitte, ein
Doppelklick oder „Einpassen“ passt die Ansicht neu ein. Das Bild
wird weiter, wo das Werkzeug den Quader der Startpose verlässt, solange die Kamera nicht bewegt wurde. Tasten, solange die
Ansicht den Fokus hat: Pfeile drehen, Umschalt + Pfeile verschieben, „+“ und „-“ zoomen, 0 oder Pos1 passt ein, die Leertaste
hält an und fährt fort. Touch: Senkrechtes Wischen scrollt die Seite, seitliches Wischen
dreht die Maschine um die Hochachse, zwei Finger zoomen (Pinch), verschieben seitlich und kippen
die Ansicht beim Ziehen nach oben oder unten (zwei Finger scrollen die Seite nie; ein senkrechtes Verschieben gibt es auf dem Touchscreen nicht mehr, an seiner
Stelle wird gekippt). Anhalten/Weiter und Neustart (mit
Konfiguration, Bewegung und Pfad aus dem Editor). Die Legende zeigt Simulationszeit, Zykluszeit und Werkzeugposition;
eine orangefarbene Kugel markiert das Werkzeug. Wünscht das System weniger Bewegung, startet die Ansicht angehalten, und die
Kamera springt, statt zu gleiten. Ohne WebGL2 steht an der Stelle des Bildes eine Meldung; Verläufe und Analysen laufen trotzdem. Die Spur ist der Weg des Werkzeugs, ein Punkt je Millisekunde, gefärbt
nach seinem Abstand von der Planposition (die Spur „Schleppfehler“ der App) auf einer festen, auf der Seite eingestellten Skala: blau bei keinem, gelb bei
der Hälfte, rot beim eingestellten Wert (2 mm, solange nicht geändert), magenta darüber. Die letzten 40.000 Punkte
bleiben.

Die Zeitverläufe zeigen die letzten Sekunden des Laufs der Ansicht (das Fenster ist einstellbar): Moment mit
gestricheltem Momentensollwert, Drehzahl mit gestricheltem Drehzahlsollwert und den Schleppfehler, eine Farbe je Motor.
Ein eigener Canvas-Plotter von etwa hundert Zeilen zeichnet sie, ohne Bibliothek. Jede Pixelspalte zeichnet den
kleinsten und größten Wert der Proben, die sie überdeckt, und jede Probe hält den kleinsten und größten über ihre
Grundschritte, sodass die Spitze eines einzelnen Grundschritts bei jedem Zeitfenster sichtbar bleibt. Derselbe Plotter
zeichnet Arbeitspunkte und Frequenzgang.

## Unterschiede zum nativen Programm

WebAssembly startet keine Threads. Die Analysen, die nativ die Prozessoren teilen (Fehlerbänder, Stichprobenläufe, die
Katalogsuche, die Stabilitätsreserven, der Vergleich eines Effekts an und aus, die Kandidaten des Optimierers), laufen
dort nacheinander; der Code nimmt einen einzigen Thread, wo `std::thread::available_parallelism` einen nennt oder keinen
kennt. Eine Suche über alle Motoren einer Einspeisung dauert darum Minuten: Ein Anfang der Artikelnummer verkürzt sie, und
„Abbrechen“ beendet sie. Der Bericht rechnet rund zwanzig Zyklen (sein Abschnitt dazu, warum der Zyklus so lange
dauert): 133 s am T-Portal (Chrome, 24. Dezember 2026). Maschinendateien sind TOML oder JSON. Die Anpassung nimmt eine
Aufzeichnung in den Spalten des Simulators oder einen Herstellerexport über seine Zuordnungsdatei (zuerst öffnen; eine
UTF-16-Datei wie ein CODESYS-`.trace` wird nach ihrer Bytereihenfolgemarke gelesen) und passt Massen und Reibung an, mit
dem angekreuzten Feld die Steifigkeit aus den eigenen Fahrten der Aufzeichnung und aus einem gemessenen Frequenzgang
(`frequency_hz`, `gain_rad_s_per_nm`) die Resonanz der Last am für den Frequenzgang gewählten Motor.

## Tests

`cargo test -p sim-wasm --release` rechnet die Anfragen des Moduls nativ: jede Maschine aufgeführt, die Auslegungsprüfung
mit denselben Prüfungen, Werten und derselben Zykluszeit wie die Analyse- und Prüffunktionen der Befehlszeile, eine
Konfiguration von der Seite wie eine Konfigurationsdatei gelesen (ein falsch geschriebener Schlüssel mit Namen
abgelehnt) und die C-Funktionen, die JSON zurückgeben. Maschinendateien: die aus `machines/` aufgeführt und
gerechnet, eine übergebene mit derselben Auslegungsprüfung wie die eingebaute Kopie, ein falsch geschriebener Schlüssel
mit Datei und Zeile abgelehnt. Pfade: die Auslegungsprüfung eines Pfads gegen `analyse_trajectory` derselben geplanten
Posen, auch zeitoptimal, die Ansicht steht, wo ein nativer Lauf des Pfads steht, ein unlesbarer und ein leerer Pfad
abgelehnt. Das Bild: für eine unendliche, eine NaN-, eine negative und eine zu lange Zeit abgelehnt und danach wieder
laufend. Für die 3D-Ansicht: das Bild jeder Maschine gegen ihre Szene aus einer nativen Simulation, in der Startpose und
nach 0,5 s ihres Zyklus (Netz, Mitte, Streckung entlang jeder Achse und Farbe jedes Teils, die Werkzeugposition), zwei
Datensätze, ein Begrenzungsquader, der Datensatz eines Hindernisses, die Pfeile einer Kraft und eines Moments, Netz und
Oberfläche jeder Art von Teil und die Mathematik der Kamera (das eigene Skript der Seite, in Node) von Hand gerechnet, die
Pfeile jeder Maschine gegen die Kräfte ihrer Szene und die Momente ihrer Antriebe, ein Hindernis der
Konfiguration im Bild, die Zykluszeit der Ansicht gegen die der Auslegungsprüfung und die Proben von 0,5 s (500 bei 1 ms,
mit dem größten Moment und dem kleinsten Schleppfehler eines nativen Laufs Schritt für Schritt). Die Spalten von
`analyze` der Auslegungsprüfung gegen die native Analyse, die Ecken der Drehmoment-Drehzahl-Kennlinie von Hand, der
Frequenzgang gegen `frequency_sweep`, eine Aufzeichnung ohne die Spalten des Simulators abgelehnt, eine
JSON-Maschinendatei mit der Auslegungsprüfung ihres TOML-Texts, die Scopes eines Pfads bis 0,3 s nach seinem Ende, die
Anpassung des Datensatzes `example-synthetic-belt-axis` über seine Zuordnungsdatei Zahl für Zahl wie `import` und
`fit_rigid` (mit der Option für die Steifigkeit wie `fit_move_stiffness`), ein gemessener Frequenzgang angepasst, wie
`fit_sweep` ihn anpasst, und die Texte der Seite in beiden Sprachen mit jedem englischen Schlüssel auf Deutsch. Die
Werkbank: die Reserve jedes Prüfurteils (eine von Hand, und eine Prüfung besteht genau dort, wo ihre Reserve nicht unter
0 liegt), die Scopes gegen die Zeilen von `record_cycle`, Werte, Beschriftungen und Katalognamen des Formulars, eine
Änderung mit jedem erhaltenen Kommentar der Vorgabe geschrieben und bei unbekanntem Schlüssel oder anderem Typ
abgelehnt, die Zeilen des Links zum Teilen, die dieselbe Konfiguration wiedergeben, und die Änderung eines Felds von Werten, durch die er den ganzen Text trägt. Die Fehlerbänder und die Motorsuche Zeile für
Zeile gegen `verdict_bands` und `catalog::search`, die Zeilen eines gefundenen Motors mit seinem Ergebnis in der
Auslegungsprüfung, der Bericht ein PDF; die Schieberegler der einfachen Ansicht an ihren Enden, ein Fehler hinein und
heraus, die Ampel, „Mach, dass es klappt“ an einer defekten Maschine; jeder Text der Seite in beiden Sprachen. Und das gebaute `sim_wasm.wasm` in Node gegen die nativen Zahlen gerechnet
(`the_wasm_build_agrees_with_the_native_numbers`): Werte, Grenzen und Reserven der Prüfurteile, Zykluszeit und die
Spitzen- und Effektivwerte der Scopes je Signal am T-Portal und an der CoreXY-Datei, Effektivwerte und Zykluszeit auf 3e-4, Werte und Reserven auf 1e-3, Spitzen auf 3e-3; er besteht mit
einem Hinweis, wo das Modul nicht gebaut ist oder Node fehlt (der CI-Job `wasm` baut das Modul vor seinen Tests).

Der numerische Fehler Zeile für Zeile gegen `numerics::study`, am Zyklus und an einem Pfad; der erste Durchlauf vor der
Antwort gemeldet und nie grün; die erste Einstellung, die klappt, vor der besseren gemeldet, beide bestehen.

Der numerische Fehler, das grobe Ergebnis und „Mach, dass es klappt“ liefen am 24. Dezember 2026 im kopflosen Chrome: Am
T-Portal dauerte die Prüfung 78 s auf einem ausgelasteten Rechner, die Restzeit zählte von 59 s herunter, „Abbrechen“ darin
ließ die Prüfung davor stehen, und die nächste lief; an der Einzelachse stand die erste Einstellung in der Konfiguration,
während weitergesucht wurde, wurde durch die bessere ersetzt, blieb nach „Abbrechen“ stehen, und „Änderung zurücknehmen“ gab in
beiden Fällen die verlangte Konfiguration zurück.

Die Seite wurde am 24. Dezember 2026 in Chrome 159 durchgespielt, am T-Portal, wo nichts anderes steht: Eine
Konfiguration, geändert, während die Auslegungsprüfung lief, gab Prüfurteile und Scopes der Konfiguration vom Beginn, bis
zur letzten Stelle, und stand mit Hinweis da (auf der Seite von 1.2.0 waren die Scopes von der geänderten, und kein
Hinweis stand da); „Abbrechen“ beendete die Fehlerbänder sofort, und der nächste Lauf begann; die Suche über zwölf
Motoren, einer eingesetzt; der Bericht gespeichert; eine Maschinendatei aus dem Editor, nach „Abbrechen“ noch bekannt; die
einfache Ansicht in beiden Sprachen mit gerissenem Riemen, repariert von „Mach, dass es klappt“. Mit gerissenem Riemen und
12 kg antwortete das nach zwei Minuten, dass auch beim langsamsten Tempo nicht alles hält. Nicht probiert: ein anderer
Browser, ein Telefon.

Die 3D-Ansicht wurde am 26. Dezember 2026 im kopflosen Chrome mit Software-WebGL (SwiftShader) angesehen: ein Portal, ein Arm,
ein Delta und ein Seilroboter, hell und dunkel, 1100 und 375 Pixel breit, in beiden Sprachen, ohne Fehler in der Konsole.
Angehalten zeichnete sie in 1 s nichts; laufend hielt das T-Portal Echtzeit und legte in 3 s keinen neuen Puffer an; Drehen,
Verschieben, Zoomen am Zeiger, eine Pinch-Geste (alle als künstliche Ereignisse) und die Tasten bewegten die Kamera, und ein
verlorener WebGL-Kontext kam zurück. Nicht probiert: eine echte Grafikkarte, ein echtes Telefon, ein anderer Browser.

Die Seite selbst lief im kopflosen Chrome (puppeteer-core mit dem installierten Chrome, 14. November 2026): das T-Portal
in Echtzeit mit seinen Verläufen, die Prüfung bestanden bei 6,080 s Zyklus; auf Deutsch die CoreXY-Maschinendatei mit
einem Pfad aus Gerade, Bogen und Gerade samt Spur, ihre Prüfung (1,661 s) und ein Frequenzgang mit 40 Punkten (22 s).
Den Pfad hat diese Sitzung nicht festgehalten, und keiner von zwanzig mit Geraden und Bögen auf dem Stand jenes Tages
versuchten gibt 1,661 s. Benannt: der voreingestellte Pfad der Seite, in den Bereich des CoreXY verschoben,

```text
line,0.3,0.2
arc,0.5,0.2,0.4,0.2,cw
line,0.5,0.4
```

besteht jede Prüfung in 1,748 s in den Achsgrenzen und 1,641 s zeitoptimal (21. November 2026, `sim-cli analyze
--machine-file machines/corexy.toml --path DATEI [--time-optimal]`, deren Zahlen die Prüfung der Seite gibt, wie die
Tests oben prüfen; auf dem Stand vom 14. November 1,748 und 1,640 s).
