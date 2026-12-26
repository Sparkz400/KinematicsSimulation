# Nachtrag zu den 41 Arbeitspunkten vom 26. Dezember 2026

Ausgangspunkt ist [der Prüfplan](pruefplan-2026-12-26.md). Die Nummern beziehen sich auf die
ursprüngliche Liste. Der [Ablauf im Handbuch](../de/benutzerhandbuch.md#wellenlasten-kraftpfade-und-numerische-nachweise)
verwendet ein synthetisches Lastbeispiel. Die Erweiterungen sind optional. Für eine konkrete
Maschine braucht es die tatsächliche Topologie, Parameter, Kalibrierung und Messungen unter
den vorgesehenen Betriebsbedingungen.

## Eingaben und Nachweis

| Nr. | Umsetzung und Nachprüfung |
| --- | --- |
| 001 | `python tools/inventory.py > register.jsonl` erfasst Konfigurationswerte, Katalogfelder, Anmerkungen und numerische Rust-Literale mit Fundstellen. Die Literale schließen Testwerte und Programmkonstanten ein. Eine Fundstelle ist ein Prüfkandidat. |
| 002 | Quellen und Verfahren pro Katalogfeld, Kennzeichnung von Datensätzen, Entwurfsannahmen, Voreinstellungen und Beispielen. Unbekannte TOML-Klassen führen zum Fehler. Eine Dateikategorie belegt keine Messung. |
| 003 | `verdicts --evidence` trennt Prüfergebnis, unsichere Eingaben, numerische Auflösung und experimentellen Nachweis. Die App und der Bericht zeigen die Methode. Unsichere Eingaben werden für den gesamten Lauf ausgewiesen. |
| 004 | Physikalische Eingabegrenzen und zusätzliche deklarierte Kalibrierbereiche nach der Katalogauflösung. Die Last prüft Zustand und Bereich auch in Zwischenstufen. |
| 005 | `run --errors` vergleicht jeden ausgegebenen Wert mit drei zeitgleichen Rechnungen. Die Zyklusanalyse vergleicht Schrittweiten und Abtastung für Kennzahlen und Prüfungen. Die Entscheidung zwischen Richardson, Streuung, unverändert und unaufgelöst ist sichtbar. Andere Studien und Grafikwerte erhalten dadurch keine Fehlergarantie. |
| 016 | Das CLI-Archiv speichert Eingabeprüfsummen, einen festen Berichtszeitpunkt und getrennte Ergebnisdateien. `rerun` erkennt fehlende, zusätzliche und geänderte Ergebnisse. Reine CRLF/LF-Unterschiede sind zulässig. Dateien müssen innerhalb des Projektbaums liegen. |
| 017 | `inventory --missing` funktioniert vor dem Modellaufbau, meldet auch Lücken in numerischen Vektoren und vergleicht mit der Vorlage. Individuelle optionale Lasten verlangen alle zugehörigen Eingaben beim Modellaufbau. |

## Bewegung und Energie

Alle folgenden Lasten sind an der gleichen mechanischen Schnittstelle angeschlossen.
Die Verschiebung ist zunächst der Radius mal der Änderung des Motorwinkels. Die Ableitung
nach dem Winkel multipliziert die Gegenkraft zum Motormoment. Die Integration umfasst
die Wellenarbeit bei eingeschaltetem und abgeschaltetem Regler. Der Leistungsfluss über
diese Grenze ist Teil der Zyklusbilanz. Eine unabhängige Energiebilanz des gesamten
thermischen und hydraulischen Umfelds würde auch dessen Quellen und Senken erfordern.

| Nr. | Modell, Annahme und Prüfgröße |
| --- | --- |
| 019 | Der Reibgrenzwert fällt mit einer Gaußfunktion der Geschwindigkeit von der Haft- zur Gleitkraft. Ein viskoser Anteil kommt hinzu. |
| 020 | Die elastische Vorverschiebung speichert Energie. Die stationäre Gleitkraft und die Verlustleistung bei Umkehr sind handgerechnet. Das Modell erlaubt Mikrobewegungen. |
| 021 | Halbspiel pro Flanke plus Verschleißtiefe. Der Speicher der Hysterese ändert sich bei Kontakt mit dem Relativweg. Eine abgehobene Flanke zieht nicht. |
| 022 | Periodische Steifigkeit über dem Eingangsweg. Die Ableitung der Federenergie enthält zusätzlich den Gradienten der Steifigkeit. |
| 023 | Zwei nur auf Zug wirksame Trume und eine transversale Sinusmode. Die Längenzunahme in Kleinwinkeln beträgt π² y²/(4 L). |
| 024 | Die modale Ersatzsteifigkeit ist die Biegesteifigkeit plus Torsionssteifigkeit geteilt durch das Quadrat des Hebels. |
| 025 | Jede zusätzliche Mode hat Masse, Steifigkeit, Dämpfung und Beteiligung. Die Gegenkraft folgt derselben Beteiligung. |
| 026 | Zwei orthogonale Drehachsen bei konstanter Spindeldrehzahl und kleinen Winkeln. Die schiefsymmetrische Kreuzkopplung hat in Summe null Leistung. |
| 027 | Lineare Temperaturkoeffizienten für Steifigkeit und Widerstand, beide positiv im angegebenen Bereich. |
| 028 | Zwei Wärmekapazitäten mit Leitwert und Wärmeabgabe an die Umgebung. Die innere Übertragung fällt aus der Summe heraus. |
| 029 | Lastabhängige Normalkraft und stetige Richtungsumkehr der Lagerreibung. |
| 030 | Generator mit Induktivität, Gegenkraft, Kupfer-, Bürsten- und Wirbelstromverlusten sowie separat abgegebener Lastenergie. |
| 031 | Eine Kammer mit p′ = B (Q − A v)/V. Für Gas gilt B = n p, für Flüssigkeit ein konstanter Kompressionsmodul. Das Ventil hat einen linearen Leitwert. |
| 032 | Greiframpe mit zeitabhängigem Eingriff, elastischem Grenzkraftmodell und eigener Werkstückmasse. Der Schlupf zieht die elastische Verformung ab. |
| 034 | Beidseitige einseitig wirkende Anschläge mit Eindringtiefe hoch 3/2. Der Geschwindigkeitsanteil kann keine Zugkraft erzeugen. |
| 035 | Versatz, Winkelfehler und Exzentrizität verändern Weg und Hebel. Die Konfiguration gibt eine Realisierung vor. |
| 036 | Archard-Abtrag wächst mit Last und Gleitweg. Der Schädigungsindex summiert Lastanteile pro Teilungsweg. Die Referenzzyklen müssen zur tatsächlichen Lastgeschichte passen. |
| 038 | [Analytische Tests](../../crates/sim-components/src/coupling/tests.rs) und [Integrationstests](../../crates/sim-machines/tests/coupling.rs) prüfen Grenzfälle, Schrittweite, Gegenwirkung, Energie, Zustandsrückkehr und Felder. |

## Darstellung, Betrieb und Schnittstellen

| Nr. | Umsetzung und Nachprüfung |
| --- | --- |
| 062 | Geordnete Bauteilvorkommen tragen den signierten Serienkraftpfad. Unterbrechungen durch ausgeblendete Teile werden nicht überbrückt. |
| 064 | Wärmeleitung entlang der Bogenlänge. Bei 20 W/m, 0,5 m und k A = 0,05 W m/K ergeben sich bei gleichen Endtemperaturen 12,5 K Überhöhung in der Mitte. |
| 076 | `tools/render-check.ps1` trennt Vorbereitung, GPU-Wartezeit und laufende Bildzeiten. Zwölf redundante Zeichnungen vor dem Zeitfenster verfälschten die frühere Wartemessung. |
| 077 | Im Zeitversuch wird vor der Messung ein Bild eingereiht. Die adaptive App verschiebt eine höhere Standbildauflösung bis nach der Kamerabewegung. |
| 078 | Die App beobachtet die Warteschlange der Grafikprogramme und hält wiederverwendbare Grafikressourcen bereit. |
| 081 | Ausgeblendete Teile überspringen weitere Material- und Transformationsarbeit. Das betrifft die Sichtbarkeit im Modell. Es ist keine vollständige geometrische Verdeckungsanalyse. |
| 082 | Indizes ersetzen wiederholtes Zählen. Der Cache verdrängt die am längsten ungenutzten Geometrien bei 256 Einträgen oder 64 MiB berechneter Pufferkapazität. Aktive Objekte und GPU-Speicher zählen separat. |
| 084 | Gemeinsam belegte Dateisperren begrenzen native Analysearbeiter. Bei fehlendem Zugriff bleibt ein lokaler Arbeiter. Die Begrenzung betrifft kooperierende Prozesse. |
| 086 | `pictures::compute::stress_field_against_the_cpu` vergleicht einen GPU-Prototyp mit der Rechnung in doppelter Genauigkeit einschließlich Rücklesen. |
| 087 | Wiederverwendete Integrationsfaktoren, spezialisierte kleine Gleichungssysteme, ausgelassene Arbeit bei fehlenden Lasten und inaktiver Bahnaufzeichnung. |
| 089 | `tools/soak.ps1` und `tools/soak_report.py` verfolgen Ressourcen, Pufferkapazitäten und wiederholten Anstieg je Maschine nach der Aufwärmrunde. |
| 091 | Weiterverwendung der bereits aufgebauten Maschine, sofern die Abstimmung keine Eingaben geändert hat. |
| 097 | STEP-Gruppen über zusammenhängende Körpervorkommen, auch bei Namensgleichheit. Ebenen müssen überlappende Dreiecke mit positiver Fläche und entgegengesetzte Normalen haben. |
| 098 | Gemeinsame Achsen, mögliche Überschneidungen und mögliche axiale Anschläge mit anklickbaren Flächen. Mehrdeutige Passungen erfordern eine Entscheidung. |
| 104 | `python tools/check_interfaces.py APP CLI LIBRARY` vergleicht die App-Ausgabe des Beispiels `channel_trace` mit CLI, Python und den über FMPy geladenen FMI-Versionen 2 und 3. Alle Programme aus demselben Stand bauen. |
| 107 | `python tools/check_docs.py` prüft auch ergänzende Sprachdateien, Leertexte, fehlende literale Schlüssel und Platzhalter. Fachliche Sprachqualität und externe Freitexte bleiben eine redaktionelle Aufgabe. |

## Lokale Stichproben

Die Zeiten beziehen sich auf das optimierte Profil `quick` auf einem Windows-Rechner.
Die Hintergrundlast schwankte. Die Zahlen sind keine garantierten Laufzeiten oder
Nachweise für andere Grafikkarten.

- `cargo test --profile quick -p sim-machines --test throughput -- --ignored --nocapture`
  vergleicht sieben Läufe je Maschine über eine simulierte Sekunde. Die Prüfsummen der
  Endwerte blieben vor und nach den Optimierungen gleich.
- `pictures::compute::stress_field_against_the_cpu` maß im Median von neun Durchläufen
  bei 64² Punkten 26,7 µs auf der CPU und 60,9 µs auf der GPU. Bei 512² waren es 2,096 ms
  und 0,266 ms, bei 1024² 8,30 ms und 0,615 ms. Die größte absolute Differenz im gewählten
  Spannungsfeld betrug 0,0000162 Pa. Für die Ergebnisrechnung bleibt die CPU maßgeblich.
- `tools/render-check.ps1` mit `-Adaptive -Frames 600 -Subjects 't-gantry,hexapod'`
  prüfte vier Ansichten in einem Fenster mit 3840 × 2160 Pixeln. Die tatsächliche
  Zeichenfläche bei laufender Bewegung betrug 3140 × 1858. Von 2400 Bildern lag eines
  über 16,67 ms, mit 16,99 ms. Das 99. Perzentil je Ansicht lag zwischen 5,65 und
  6,76 ms. Die Wartezeit für bereits eingereihte GPU-Arbeit lag bei 0,68 bis 3,57 ms.
  Einschließlich Kamerafahrt dauerte die längste Vorbereitung 723,39 ms.
  Der frühere Aufbau mit zwölf unmittelbar eingereihten Zeichnungen wartete bis zu
  1588,64 ms auf die GPU. Der geänderte Messaufbau und die Auflösung verhindern einen
  direkten Geschwindigkeitsvergleich.
- Der Bildvergleich prüfte 118 Referenzansichten. Für die Zusatzansicht das Beispiel aus
  dem Handbuch als `SIM_PICTURES_CONFIG` angeben, `SIM_PICTURES_OF=single-axis`,
  `SIM_PICTURES_AT=0.6` und `SIM_PICTURES_SHOW=axial;warmth;high` setzen.
- `tools/check_interfaces.py` verglich für die 37 registrierten Maschinen insgesamt
  5859 Kanäle an je 16 Zeitpunkten des Zyklusstarts. Der kurze Vergleich prüft
  die Schnittstellen, keine vollständigen Langzeittrajektorien.

| Maschine | Aufbau vorher / nachher in ms | Simulierte Sekunde vorher / nachher in ms |
| --- | --- | --- |
| Regalbediengerät | 17,64 / 12,40 | 72,09 / 59,35 |
| Palettierer | 55,07 / 39,42 | 301,48 / 264,68 |
| Doppel-SCARA | 49,16 / 33,21 | 422,36 / 340,09 |
| Hexapod | 3,03 / 2,12 | 216,73 / 197,85 |

### Speicherbeobachtung

Beim Wechsel dieser ersten drei Maschinen über vier Runden von je 50 Sekunden pro Maschine
zählte der Test in 604,57 Sekunden 6206 Bilder. Alle zwölf Analysen waren beim Ablesen
fertig. Für jede Maschine wurde die Differenz zwischen der zweiten und vierten Runde
gebildet. Der Median betrug +67,6 MiB private Prozessbelegung und +54,1 MiB residenter
Speicher. Die entsprechenden Mediane für Cacheeinträge, Pufferbytes, Bilder und Materialien
blieben gleich, für Meshes und Handles sanken sie um eins bzw. zwei. Die Hintergrundlast
durch Builds und Tests war hoch. Für das wechselnde Szenario bleibt die Zuordnung der
zusätzlichen Prozessbelegung zu Allokationen und Treiberpools offen.

Eine Gegenprobe mit demselben Testprogramm und dem Regalbediengerät ohne Wechsel lief
360 Sekunden und zeichnete 4150 Bilder. Am Ende war die Historie mit 60000 Werten pro
Kanal gefüllt. In den Zeitfenstern 90–180, 180–270 und 270–360 Sekunden betrug der Median
des privaten Prozessspeichers 1633,44, 1640,60 und 1642,94 MiB. Der kleinere Anstieg
von 9,5 MiB über die drei Fenster grenzt die weitere Suche ein. Die unterschiedliche
Dauer, die Maschinen und die parallelen Prozesse lassen keinen Kausalschluss zu.
