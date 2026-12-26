# Prüfplan für Auslegung, Messdaten und Darstellung

Der [Nachtrag zu den 41 Arbeitspunkten](nachtrag-41.md) beschreibt die späteren Erweiterungen, Messungen und verbleibenden Grenzen.

Stand 26. Dezember 2026. Die erste Bestandsaufnahme und die erste Grafikmessung unten beziehen sich auf
`main` bei `807883b2`. Die Fortsetzung auf `engineering-validation` baut auf `3566ef1d` auf. Dieser Stand
enthält den vollständigen Dateistand von `perfekt` bei `2f01d00e`. Die [Roadmap](../../ROADMAP.md) und die
[bekannten Annahmen](estimates-and-open-items.md) gelten weiterhin. Die Tests ersetzen keine Maschinenfreigabe.

## Welche Aussagen die Messungen tragen

Der [ISW-Prüfstand](../../datasets/isw-ball-screw-axis/README.md) ist eine Kugelgewindetriebachse.
Die drei Fahrten stammen von derselben Maschine. Das S-Profil diente der Anpassung. Der Sinus und die
Konstantfahrt prüfen die Übertragbarkeit auf andere Bewegungen. Die beiden Sinuszeilen verwenden dieselbe Fahrt.

| Auswertung | Paare | Spitze gemessen in Nm | RMS des Fehlers in Nm | RMS relativ | Maximalfehler relativ |
|---|---:|---:|---:|---:|---:|
| S-Profil | 6.219 | 8,072 | 0,368 | 4,56 % | 27,23 % |
| Sinus gesamt | 20.999 | 34,158 | 0,709 | 2,08 % | 71,85 % |
| Sinus 0,1 bis 19,9 s einschließlich | 19.801 | 3,519 | 0,461 | 13,11 % | 34,11 % |
| Konstantfahrt | 15.107 | 14,633 | 0,896 | 6,12 % | 24,93 % |

Für jedes Zeitfenster gilt e = simuliertes minus gemessenes Drehmoment. RMS = √(Σe²/N).
Beide Prozentangaben beziehen sich auf max |M gemessen| im selben Fenster. Die hohen Start- und Endspitzen
vergrößern beim Sinus den Nenner. Deshalb ist die kleinere relative RMS-Zahl der Gesamtfahrt kein Beleg
für bessere Übereinstimmung im stationären Teil. Absolute und relative Fehler immer gemeinsam zeigen.

Über die letzten 100 Zeilen der Konstantfahrt beträgt der Mittelwert +2,255 Nm gemessen und −1,113 Nm
simuliert. Die erste berechnete Eigenfrequenz bleibt bei 137,025 Hz über den abgefragten Positionen.
Die [dokumentierten Messwerte](../validation.md#against-measured-data) liegen bei 123 bis 134 Hz.
Keine Anpassung an die Prüfaufzeichnungen vorgenommen.

Reproduktion im Repository mit PowerShell, Ausgabe in einen neuen Ordner im temporären Verzeichnis.

```powershell
cargo build --release --locked -p sim-cli
$d = "datasets/isw-ball-screw-axis"
$out = New-Item -ItemType Directory -Path (Join-Path $env:TEMP ([guid]::NewGuid().ToString()))
foreach ($name in "s-profile-v300","sine-a100-v100","constant-speed-v100") {
    target/release/sim-cli.exe replay screw-axis --config "$d/machine.toml" --map "$d/map.toml" --trace "$d/$name.csv" --out "$out/$name.csv"
}
target/release/sim-cli.exe modes screw-axis --config "$d/machine.toml"
```

## Grafikmessung

Windows, optimiertes Profil `quick`, Qualität `high`, Fenster 2.560 × 1.440, gespeicherte 3D-Ansicht
3.720 × 2.276 durch zweifache Auflösung je Achse im verfügbaren Ausschnitt. Abgewartetes GPU-Ende je Bild,
60 Aufwärmbilder und 600 Messbilder pro Perspektive. Die Messung enthält die Aktualisierung der App.
Der Test läuft ohne Fensterpräsentation und protokolliert Warnungen zum fehlenden nativen Fenster.
Ein Durchlauf, kein Vorher-nachher-Vergleich. Das Budget von 16,67 ms ist ein gewähltes Ziel für 60 Hz.

| Maschine und Ansicht bei hoher Qualität | Median ms | p95 ms | p99 ms | Maximum ms | Über 1/60 s |
|---|---:|---:|---:|---:|---:|
| T-Portal vorn | 11,08 | 16,88 | 18,16 | 21,67 | 34/600 |
| T-Portal hinten | 12,24 | 15,91 | 17,78 | 18,58 | 19/600 |
| Hexapod vorn | 14,57 | 17,07 | 19,16 | 20,52 | 46/600 |
| Hexapod hinten | 15,35 | 17,74 | 19,41 | 20,59 | 114/600 |

| Maschine und Ansicht bei mittlerer Qualität | Median ms | p95 ms | p99 ms | Maximum ms | Über 1/60 s |
|---|---:|---:|---:|---:|---:|
| T-Portal vorn | 7,33 | 8,51 | 9,01 | 10,00 | 0/600 |
| T-Portal hinten | 7,44 | 8,95 | 9,34 | 10,07 | 0/600 |
| Hexapod vorn | 8,88 | 13,67 | 14,16 | 15,26 | 0/600 |
| Hexapod hinten | 13,41 | 14,98 | 16,77 | 18,24 | 7/600 |

Für den zweiten Durchlauf `SIM_PICTURES_SHOW` auf `medium` setzen und einen eigenen Ausgabeordner wählen.
Die mittlere Stufe lässt unter anderem die Bodenspiegelung und die doppelte Auflösung weg. Die Messungen
erfolgten nacheinander, ohne Synchronisation der Bewegungsphase. Das sind Anhaltspunkte für die Wahl der
Qualität auf diesem Rechner. Für einen Leistungstest mit Freigabegrenzen mehrere Läufe abwechselnd messen.

Die Perzentile sind die kleinsten Zeiten, die mindestens 95 bzw. 99 Prozent der Bilder abdecken.
Die vier Einzelbilder zeigen beim Portal eine je nach Blickwinkel schwer sichtbare Werkzeugspur und beim
Hexapod mehrere sich in der Projektion überdeckende Streben. Bewegungsqualität separat im Film prüfen.

```powershell
$env:SIM_PICTURES = (New-Item -ItemType Directory -Path (Join-Path $env:TEMP ([guid]::NewGuid().ToString()))).FullName
$env:SIM_PICTURES_OF = "t-gantry,hexapod"
$env:SIM_PICTURES_SHOW = "high"
$env:SIM_PICTURES_FRAMES = "600"
cargo nextest run --cargo-profile quick -p sim-app -p sim-components --run-ignored only --no-capture -E 'test(=pictures::every_machine_from_two_sides)'
```

## Geänderte Auswertung

- Die Messlinien integrieren stückweise linear in einem Durchgang ohne zusätzlichen Puffer für das Intervall.
  Ein lokaler Einzeltest von `Measure::of` mit `rustc -O` ergab im Median 321,4 µs vorher und 111,1 µs nachher.
  Dabei waren 60.000 Punkte [i/1000, sin(0,006 i)] mit i ab null vorab gespeichert. Die Messlinien standen bei
  0,0005 und 59,9985 s. Nach einer Aufwärmrunde folgten zehn abwechselnd angeordnete Paare zu je 100 Aufrufen.
  Integral und Effektivwert stimmten auf 10⁻¹² überein. Das misst nur die Berechnung einer Kurve.
- Bei einem nicht endlichen Wert bleibt die Messung über die Lücke leer. Der Plot und die gespeicherte
  Kurve brechen dort ab. Die Fensterstatistik ohne Messlinien bezieht sich auf die endlichen Werte.
- Bei unterschiedlich langen, bereits zeitlich ausgerichteten Spalten zählen nur Wertepaare.
  Der Fehlervergleich in `trace::difference` liefert für fehlende Überdeckung oder ungültige Differenzen NaN.
- Betriebspunkte werden aus den Extremen beider Koordinaten ausgewählt. Die zugehörigen Paare bleiben erhalten.
  Bei den Parametergrenzen geschieht die Auswahl im Hintergrund je Lauf. Die Hüllkurve nutzt alle Abtastungen.
- Der Grafiktest mittelt bei gerader Anzahl die beiden mittleren Bildzeiten und meldet auch p99, Maximum und
  Budgetüberschreitungen. Die Modellgleichungen und die voreingestellte Grafikqualität blieben unverändert.

## Nachprüfung mit dem eingebundenen Stand von perfekt

Die unabhängige Auswertung braucht Python ab 3.11 und das gebaute Programm. Sie liest das
[Prüfprotokoll](../../datasets/isw-ball-screw-axis/validation.toml) und berechnet die Fehler aus den
exportierten Spalten erneut. Das simulierte Signal stammt weiterhin aus demselben Modell.

```powershell
$neuerOrdner = Join-Path $env:TEMP ([guid]::NewGuid().ToString())
python tools/test_validate_replay.py
python tools/validate_replay.py datasets/isw-ball-screw-axis --cli target/quick/sim-cli.exe --lang de --plots $neuerOrdner
target/quick/sim-cli.exe modes screw-axis --config datasets/isw-ball-screw-axis/machine.toml
target/quick/sim-cli.exe stop rack-axis --category 0 --points 5
```

| Aufnahme | Rohzeilen | Ende abzüglich Sollzeit bei 1 ms | Vergleichspaare | Mittlerer Momentenfehler in Nm |
|---|---:|---:|---:|---:|
| S-Profil | 6.221 | −30 µs | 6.219 | +0,084 |
| Sinus | 21.000 | +280 µs | 20.999 | +0,066 |
| Konstantfahrt | 15.109 | −189 µs | 15.107 | −0,202 |

Der neue Ordner enthält 21 eigenständige SVG-Dateien. Die erste Zahl steht für die Fahrt in der
Protokollreihenfolge, die zweite für die Messspalte im Overlay (1 Drehmoment, 3 Drehzahl, 5 Schleppfehler).
`full` zeigt alle Paare, `window` das festgelegte Zeitfenster und `tail` die letzten 100 Paare.
Das obere Diagramm hat eine gemeinsame Skala für Messung und Modell. Das untere zeigt die Differenz auf
derselben Zeitachse. Der Kreis markiert den größten Betrag, die Beschriftung behält das Vorzeichen.
Erstes und letztes Wertepaar sowie Minimum und Maximum jeder Zeichengruppe bleiben in zeitlicher Folge
erhalten. Die Statistik verwendet alle Messpaare des jeweiligen Intervalls.

Die Rohabstände betragen 999 bis 1.001 µs. Das 1-ms-Raster im Overlay entsteht nach der Zeitzuordnung.
Die ersten Tabellenwerte für RMS, die Abweichung im letzten Abschnitt und die erste Modellfrequenz wurden
reproduziert. Über die letzten 100 Zeilen der **Rohdatei** der Konstantfahrt liegen der LDD-Kraftsollwert
bei −23,376 N und die gemessene Mutterkraft bei +70,159 N im Mittel. Die Geschwindigkeit erreicht im Betrag
0,134 mm/s. Diese Zeilen sind kein kontrollierter Halteversuch. Der Vergleich am Ende des **Overlays** hat
einen mittleren Momentenfehler von −3,368 Nm. Eine Korrektur aus diesen Prüfdaten wäre keine unabhängige Prüfung.

### T-Portal

Für die gezielte Prüfung in einer Kopie von `crates/machine-t-gantry/default.toml` und `conveyor.toml`
im Abschnitt `[bounds]` nur `belt.damping_n_s_m = [50.0, 200.0]` belassen. Beide Dateien jeweils mit
`sim-cli margins t-gantry --config DATEI --all-poses` und zusätzlich mit
`--set drive.velocity_kp_nm_s_rad=0.031` prüfen. Für `analyze` und `verdicts` dieselben Varianten mit den
unveränderten Originaldateien nachrechnen. Die Winkel sind die kleinsten über den untersuchten Satz, die
Wegfehler gehören zum nominellen Zyklus. Die Einstellung 0,031 ist ein Versuchswert.

| Variante | Verstärkung in Nm·s/rad | Phase | Verstärkungsreserve | Bahnfehler Spitze | Nachführfehler Spitze |
|---|---:|---:|---:|---:|---:|
| Standard | 0,037 | 31,71° | 7,46 dB | 0,1226 mm | 0,1883 mm |
| Standard | 0,031 | 36,16° | 8,99 dB | 0,1225 mm | 0,1876 mm |
| Förderband | 0,033 | 34,62° | 8,45 dB | 0,5795 mm | 0,6881 mm |
| Förderband | 0,031 | 36,16° | 8,99 dB | 0,5786 mm | 0,6905 mm |

Kritisch ist Motor A bei [0,1 m, 0,05 m] mit 50 Ns/m und abgeschalteter Motor- und Führungsreibung.
Beide Ausgangsvarianten verfehlen das Ziel 35° und liefern Status 1. Der Versuchswert erfüllt es in dieser
Teilprüfung. Die Zykluszeiten bleiben 6,08 s bzw. 5,00 s. Alle vier nominellen `verdicts`-Aufrufe lieferten
Status 0. Das schließt ungeprüfte Kriterien ein. Weitere Parametergrenzen und ihr Zusammenwirken sind offen.
Daher unveränderte Standardwerte.

### Stopp und Antriebsgrenzen

Bei der Zahnstangenachse bleibt der Getriebevergleich ohne passende Notstoppangabe offen. Die CSV trennt
die Abtriebsspitze vom Zeitpunkt relativ zum Befehl. Die Auslegung darf einen leeren Befund nicht als
Zustimmung lesen. Der Test für das NRK050-02-3 prüft 22,50 und 22,51 Nm gegen 22,50 Nm sowie fehlende Daten.
Bei der vertikalen Testachse ergibt die Haltestromrechnung 4 · 9,81 · 0,0198944 / (5 · 0,45) ≈ 0,347 A.
Bei 0,361 A reichen 2 % Zuschlag, 5 % sind zu viel. Der geplante Zyklus wird im elastischen Modell geprüft.

### Bildzeit und Qualität im integrierten Stand

Mit dem optimierten Profil `quick`, realer GPU, 60 Aufwärmbildern und synchronem Warten auf die GPU pro Bild.
Die Fenstergröße im Test lässt sich mit `SIM_PICTURES_WINDOW` getrennt von der Exportgröße wählen.
Der erste Kontrolllauf bei 2.560 × 1.440 mit Sollbahn umfasste 7.200 Bilder (je 600 für vier Perspektiven und
drei Einstellungen). Alle blieben im Budget. Die Automatik musste dort nicht eingreifen. Die nachfolgenden
4K-Werte stammen aus einem eigenen Durchlauf mit Sollbahn, Durchsicht und den beiden Umschaltschwellen vor
der getrennten Erfassung der GPU-Wartezeit beim Aufbau.

| 3.840 × 2.160, automatisch | Median ms | p95 ms | p99 ms | Maximum ms | Über 1/60 s | Längste Folge | Am Ende reduziert |
|---|---:|---:|---:|---:|---:|---:|---|
| T-Portal vorn | 12,25 | 15,34 | 16,45 | 21,15 | 3/600 | 1 | nein |
| T-Portal hinten | 13,25 | 14,71 | 17,15 | 17,74 | 10/600 | 5 | nein |
| Hexapod vorn | 13,12 | 16,68 | 18,25 | 18,93 | 31/600 | 30 | ja |
| Hexapod hinten | 13,23 | 14,44 | 16,61 | 17,72 | 6/600 | 1 | nein |

50 von 2.400 Bildern überschritten das Budget. Die absolute Differenz zwischen vergangener Zeit und
Simulationsfortschritt am Ende der vier Abschnitte betrug höchstens 7,7 ms. Der 3D-Ausschnitt im ruhenden
Bild hatte 4.710 × 2.787 Pixel. Die zweite App-Instanz des Tests meldet einen bereits initialisierten Logger.
Beide Perspektiven beider Maschinen wurden gerendert. Ein separater Lauf mit fester hoher Qualität hatte
bei der Rückansicht des Portals 487 Überschreitungen. Die Bewegungsphasen und Rechnerlast sind nicht
identisch. Aus dem Unterschied lässt sich kein Beschleunigungsfaktor ableiten.

Die automatische Stufe reagiert auf zwölf Bilder in Folge über 18,33 ms oder mindestens 24 der letzten
30 Bilder über 17,5 ms. Sie bleibt bis zur Pause auf Mittel. Die Monitorpräsentation und die Zeit zwischen
Eingabe und sichtbarer Antwort liegen außerhalb dieser Messung.

### Abschließender Test ohne PNG-Aufnahme

Der Test wartet nach der Kamerafahrt auf die GPU und weist diese Zeit getrennt aus. Dann folgen
60 Aufwärmbilder und die eigentliche Messung. Die Automatik ignoriert das Zeitintervall vor dem ersten
bewegten Bild. Die Tabelle nennt die Wartezeit für bereits eingereichte GPU-Arbeit vor dem Start, die
Zahl später Aufwärmbilder und die Kennzahlen für die folgenden 600 (4K) bzw. 300 (5K) Bilder.
Die Umschaltung ist als erstes Bild mit reduzierter Qualität ab Beginn der Aufwärmphase gezählt.

| Fenster und Ansicht | GPU vor Start ms | Spät beim Aufwärmen | Umschaltung beim Aufwärmen | Median ms | p95 ms | p99 ms | Maximum ms | Spät im Messlauf | Am Ende reduziert |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 4K T-Portal vorn | 84,36 | 0/60 | – | 12,41 | 14,10 | 16,05 | 16,26 | 0/600 | nein |
| 4K T-Portal hinten | 967,02 | 1/60 | – | 12,95 | 13,96 | 16,60 | 16,83 | 6/600 | nein |
| 4K Hexapod vorn | 94,56 | 0/60 | – | 13,08 | 16,54 | 18,17 | 18,66 | 30/600 | nein |
| 4K Hexapod hinten | 700,22 | 1/60 | – | 13,21 | 14,74 | 20,47 | 47,85 | 14/600 | nein |
| 5K T-Portal vorn | 192,00 | 14/60 | 13 | 5,86 | 6,99 | 7,94 | 10,88 | 0/300 | ja |
| 5K T-Portal hinten | 2123,75 | 14/60 | 14 | 6,52 | 7,69 | 8,50 | 9,42 | 0/300 | ja |

Bei 5K erreichte die Aufwärmphase bis zu 38,11 ms pro Bild. Ein früherer Durchlauf mit PNG-Erfassung
zeigte beim Wechsel zur zweiten Ansicht 7,19 s reine Wartezeit vor dem Start, ohne PNG waren es 2,32 s.
Die separate Erfassung verhindert, dass diese Arbeit der ersten Bewegung zugerechnet wird. Die Wartezeit
selbst ist damit weiterhin ein offenes Leistungsproblem. Für die Wiederholung im Grafikbefehl oben
`SIM_PICTURES_SHOW=high;adaptive;planned;xray`, `SIM_PICTURES_TIMING_ONLY=1` und
`SIM_PICTURES_WINDOW=3840x2160` wählen. Für 5K nur das Portal und 300 Messbilder bei 5120x2880 wählen.

### Umfang der Prüfung

390 ausgewählte Rust-Tests über 127 Testprogramme, darunter Stoppstudien aller 37 registrierten Maschinen und ein Vollständigkeitstest, liefen
erfolgreich. Weitere 3.485 Tests waren von dieser Auswahl ausgenommen. Nach der letzten Korrektur des
Startintervalls liefen die fünf gezielten Grafik- und Zeitmessungstests erneut. Weitere Prüfungen umfassten
GPU-Bild- und Filmexport, acht Vergleiche der Python-Bindung mit der CLI und sieben unabhängige Tests der
Messauswertung. Beim T-Portal stimmen die 72 Ergebnisse der reduzierten Standardprüfung in Python und CLI
überein. Alle 72 sind stabil, zwei verfehlen die Einstellziele. Es wurde keine vollständige Plattformmatrix
oder Fertigungsabnahme durchgeführt.

## Priorisierte Arbeiten und Abnahmekriterien

Die dritte Spalte trennt erledigte Arbeiten und verbleibende Prüfungen. Eine erfolgreich ausgeführte numerische Prüfung belegt die geprüfte
Eigenschaft im jeweiligen Modell. Für Aussagen über eine bestimmte Maschine sind zusätzliche Messungen erforderlich.

### 1. Falsche Entwarnungen vermeiden

| Arbeit | Abnahme | Stand im Arbeitsbranch |
|---|---|---|
| Abgebrochene Zyklen und leere Vergleiche kennzeichnen | Ein vor dem Messdurchlauf ausgelöster Antriebsfehler liefert keine scheinbare Übereinstimmung von null. | Umgesetzt. Abbruch, abgelehntes Greifen und fehlende Überdeckung liefern einen Fehler. Regressionstests mit Antriebsfehler und leeren Zeitfenstern. |
| Zeitachsen von Vergleichen prüfen | Verschobene, ungleich abgetastete und verkürzte Reihen haben eine ausgewiesene Überdeckung. Kein stilles Auffüllen am Rand. | Umgesetzt. Streng monotone Uhren, gemeinsame Zeitspanne und Interpolation auf dem ersten Raster. CLI meldet Überdeckung, Python liefert die passenden Zeitpunkte. |
| Gültigkeitsbereich je Ergebnis ausgeben | Fehlende Daten, deaktivierte Effekte, Extrapolation und ungeprüfte Grenzen bleiben in App, CLI, Python und Bericht sichtbar. | Teilweise. Einheiten, Vergleichsdeckung und ungeprüfte Stopplasten sind sichtbar. Kein einheitlicher Nachweis aller abgeschalteten Effekte je Ergebnis. |
| Toleranzen von Modellparametern trennen | Eine gelockerte Anforderung ändert die Bewertung, niemals die simulierte Bewegung. | Für Replay umgesetzt. Die Grenzen werden unabhängig von der Rechnung ausgewertet. Für gemischte Maschinen ist mindestens eine Grenze je Antriebsart erforderlich. |
| Stopp und Zyklus getrennt bewerten | Je Antrieb die tatsächliche Lastspitze beim Stopp mit dem passenden Herstellergrenzwert vergleichen. Fehlende Grenzwerte offen lassen. | Im Modell umgesetzt, soweit Abtriebssignal und passender Notstoppwert vorliegen. Getrennte Bewertung und Test mit Überlast. Kein Ersatz durch einen Zykluswert. |
| Stoppfälle über den Zyklus variieren | Geschwindigkeit, Richtung, Last und Bremsverzögerung am ungünstigsten Startpunkt reproduzierbar ausgeben. | Erweitert. Pro Auslöser Achsgeschwindigkeit, Lastanteil, erster Bremseingriff und Spitzenzeit. Längster und weitester Fall getrennt. Das Maximum über gleichzeitig variierte Lasten und Toleranzen bleibt offen. |
| Reglerreserven über Position und Parametergrenzen suchen | Schwache Dämpfung, schmale Resonanzen und kritische Posen aus den [offenen Punkten](TODO.md) gezielt wiederfinden. | Umgesetzt für diskrete Posen und Einzelgrenzen. Beide kritischen T-Portal-Fälle reproduziert. Für extrem schmale Resonanzen bleibt eine Nachmessung nötig. |
| Zeitoptimale Bahn nachrechnen | Den gesamten Vorschlag mit elastischem Modell, Einschwingen, Erwärmung und allen maschinenspezifischen Grenzen prüfen. | Erweitert. Ein vertikaler Referenzfall braucht die 2-%-Reserve und läuft im elastischen Modell mit Erwärmung durch. Keine universelle Optimalitätsgarantie. |

### 2. Messung und Physik

| Arbeit | Abnahme | Stand im Arbeitsbranch |
|---|---|---|
| Haltemoment und Reibung identifizieren | Vorzeichen und Betrag nach beiden Fahrtrichtungen auf neuen Halteversuchen prüfen. Integratorzustand und Störkraft mit aufzeichnen. | Abweichung mit Vorzeichen reproduziert. Die Rohdatei liefert auch Kraftwerte. Für die Ursache fehlen Halteversuche mit aufgezeichnetem Reglerintegrator. |
| Spindel und Kupplung vermessen | Kerndurchmesser, Lagerzapfen, Trägheit, Steifigkeit und Wirkungsgrad getrennt erfassen. Moden bei mehreren Tischpositionen prüfen. | Konstante erste Modellfrequenz über der gemessenen Spanne bestätigt. Geometrie, Lagerung und Kupplung brauchen eigene Messungen. |
| Rohdaten sichern | Abtastung, Filter, Quantisierung, Zeitversatz, Einheiten, Kalibrierung und Sensorunsicherheit je Kanal dokumentieren. | Protokoll und Prüfsummen für die drei ISW-Fahrten. Rohzeit, Spalteneinheiten, Signalzuordnung und Resampling getrennt. Fehlende Sensordaten ausdrücklich unbekannt. |
| Datenbasis erweitern | Je eine unabhängige Riemenachse, einen Gelenkarm und eine Parallelkinematik mit mehreren Lasten, Geschwindigkeiten und Temperaturen vermessen. | Offen. Die drei Bewegungen stammen von einer einzigen Spindelachse. |
| Bremsversuche durchführen | Für reale Anlagen Zeitstempel von Befehl, Drehmomentabfall, Bremseingriff und Stillstand mit der Simulation abgleichen. | Simulationsseite vorbereitet. Messungen an realen Anlagen fehlen. |
| Parameter identifizierbar machen | Korrelationen und nicht trennbare Parameter melden. Masse und rotatorische Trägheit durch unabhängige Messungen auseinanderhalten. | Erweitert. Abhängige Größen und die ähnlichste berücksichtigte gewichtete Empfindlichkeit werden im ersten Anpassungsschritt ausgegeben. Unabhängige Versuche bleiben erforderlich. |
| Quellen pro Wert pflegen | Datenblatt, Revision, Seite, Messverfahren, Herleitung oder Schätzintervall bis in den Export mitführen. | Bestehende Quellenkennzeichnung und neue Dateiidentitäten. Revisions- und Seitenangaben sind noch lückenhaft. |
| Elektrische Verluste trennen | Wicklungswiderstand warm und kalt, Zwischenkreis, Chopper, Leerlaufleistung und Rotorerwärmung an realen Geräten prüfen. | Vorhandene thermische und elektrische Modelle. Die Messreihe für getrennte Verluste fehlt. |
| Getriebe und Riemen prüfen | Umkehrspiel, Hysterese, Losbrechen, Zahnsteifigkeit und Dämpfung aus Umkehr- und Ausschwingversuchen ableiten. | Spiel mit historischem und aktuellem SCARA-Filter geprüft. Materialparameter und Hysterese brauchen reale Umkehrversuche. |
| Flexible Körper erweitern | Höhere Moden, Biegekopplung, Fliehkräfte und gyroskopische Terme nur nach Sensitivitäts- und Konvergenzprüfung zuschalten. | Offen. Keine neuen Moden ohne belastbare Eingaben eingeführt. |
| Greifer und Werkstück koppeln | Trägheit, Schlupf und Energie beim Greifen gegen Grenzfälle und Lastwechsel prüfen. | Abgewiesenes Greifen bricht den Vergleich ab. Lastanteil am Stopp wird erfasst. Schlupf und Energiebilanz beim Greifen sind separat zu validieren. |
| Pneumatik und Hydraulik verfeinern | Leitungsverzug, Ventilkennlinien, Totzone und Leckage an Druck- und Wegsprüngen identifizieren. | Offen. Ventil-, Druck- und Wegmessungen zur Identifikation fehlen. |
| Wickler über den ganzen Radius prüfen | Leere und volle Rolle, Zugspannung und Stopp unter veränderlicher Trägheit validieren. | Stopp der Standardkonfiguration im maschinenübergreifenden Test. Messreihen über den Radius fehlen. |

### 3. Numerik und Nachvollziehbarkeit

| Arbeit | Abnahme | Stand im Arbeitsbranch |
|---|---|---|
| Schrittweite je Ergebnis prüfen | Mit halbierter und geviertelter Schrittweite Spitzen, Phasenfehler und Endzustand vergleichen. Integrationsfehler getrennt vom Modellfehler ausweisen. | Bestehende Konvergenzprüfung mit feinerer Referenz getestet. Noch kein Fehlerband für jede Ausgabe und jedes Ereignis. |
| Diskrete Ereignisse zeitlich eingrenzen | Zahnkontakt, Riss, Endanschlag, Bremseneingriff und Kollision zwischen zwei Ausgabepunkten erkennen. | Stoppmomente und Bremseingriff auf dem Simulationsraster. Keine allgemeine Lokalisierung aller Übergänge innerhalb eines Schrittes. |
| Energie- und Impulsbilanzen erweitern | Speicher, Quellen und Senken pro Teil und für die Gesamtmaschine erfassen. Residuum mit Zeitpunkt ausgeben. | Vorhandene Bilanzprüfungen. Kein durchgehendes zeitaufgelöstes Residuum für jedes Teil ergänzt. |
| Unsicherheiten gemeinsam untersuchen | Bekannte Abhängigkeiten respektieren. Einzelgrenzen, Worst Case und statistische Intervalle getrennt beschriften. | Einzelgrenzen je Pose und vorhandene Stichproben getrennt ausgewertet. Ungeprüfte Stopplasten in Stichproben heben ein positives Urteil auf. Keine neu angenommenen Verteilungen. |
| Ergebnis reproduzierbar machen | Konfiguration, Katalogstand, Version, Zufallsstartwert, Solver und Ausgabeschritt gemeinsam archivieren und erneut durchrechnen. | Vorhandene Bündel und Wiederholung durch Prüfsummen von Programm, Protokoll und Messdateien ergänzt. Ein Hash allein archiviert kein Programm. |
| Gegenrechnungen ergänzen | Für jeden neuen Effekt einen analytischen Grenzfall und eine unabhängige Referenz hinterlegen. | Handrechnungen für Stromreserve, Notstopp, Fehlerstatistik und gekoppelte Parameter. Weitere unabhängige Referenzen pro Maschine fehlen. |
| Messdaten unabhängig halten | Anpassung, Auswahl und abschließende Prüfung versioniert trennen. Neue Prüfaufnahmen nach jeder Nachkalibrierung reservieren. | Aufnahmerollen versioniert. Doppelverwendung gleicher Daten wird erkannt. Die ISW-Prüffahrten sind bekannt und daher keine Blindprüfung. |

### 4. Visualisierung und Geschwindigkeit

| Arbeit | Abnahme | Stand im Arbeitsbranch |
|---|---|---|
| Werkzeugbahn deutlicher zeichnen | Im Front- und Gegenlicht, vor Boden und Metall sowie bei Farbsehschwäche erkennbar. Ist, Soll und verdeckte Abschnitte unterscheidbar. | Kontrastkante für die Istbahn, breitere Sollbahn und Durchsicht mit markierten Istpunkten. Keine vollständige Prüfung aller Sehbedingungen. |
| Messpunkt und Bild synchronisieren | Cursor, 3D-Pose, Lastpfeile und Tabellen beziehen sich auf dieselbe Simulationszeit, auch bei Zeitlupe und Rücksprung. | Lastpfeile und verfügbare Kräfte folgen der gezeigten Zeit. Kein Blick auf den nächsten Messwert außerhalb des Intervalls. Weitere Zeitlupen- und Rücksprungfälle offen. |
| Sichtbarkeit bei Überdeckung verbessern | Ausgewählte Kette isolieren, Gelenkachsen und verdeckte Anlenkpunkte markieren, Schnittlage im Export behalten. | Vorhandene Isolation und Schnitte um Durchsichtspunkte ergänzt. Schnitt- und Markierungsexporte noch nicht für alle Varianten geprüft. |
| Überhöhung kenntlich machen | Verformungsmaßstab und reale Größen getrennt beschriften, maßstäbliche Ansicht mit einem Klick herstellen. | Maßstab und Rückstellung auf 1:1 per Taste. Interaktion getestet. |
| Bewegungsfolgen testen | Kabel, dünne Stäbe, Zahneingriff, Umlenkung, Kontaktschatten und Transparenz während vollständiger Zyklen prüfen. | Zwei Maschinen aus zwei Richtungen mit laufender Simulation vermessen. Bewegungsartefakte über alle Anlagen und alle Lichtbedingungen bleiben offen. |
| Betriebspunktwolken weiter verbessern | Zusätzlich zu Achsenextremen die kleinste Reserve gegenüber jeder gekrümmten Grenzlinie markieren. | Umgesetzt für dargestellte Hüllkurven. Kleinste vorzeichenbehaftete vertikale Reserve je Grenze vor Ausdünnung. Kein Beweis für Zwischenwerte. |
| Zoom aus Originaldaten speisen | Beim Hineinzoomen auf Einzelwerte zurückgreifen. Spitzenzeit, Messlücken und Export prüfen. | Bis 6.000 Werte im Sichtfenster Originalsamples mit Randnachbarn. Unterbrechungen bleiben auch in gespeicherten Kurven erhalten. |
| Bedienlatenz messen | Ereignis bis sichtbare Reaktion, Simulationsrückstand, p95, p99 und längste Folge verspäteter Bilder getrennt erfassen. | Teilweise. Bildzeiten, Serien verspäteter Bilder und Simulationszeitdifferenz gemessen. Eingabe bis Bildschirm braucht einen eigenen Aufbau. |
| Grafikqualität gezielt anpassen | Bei Belastung zuerst Reflexionen, Schatten und Auflösung variieren. Physikschritt, Messwerte und Aufzeichnungsrate unverändert lassen. | Optionaler Wechsel von Hoch auf Mittel bei anhaltender Last. Rückkehr in Pause, unveränderter Physikschritt. Schwellen mit Testfolgen geprüft. |
| Dauerlauf testen | Speicher und Bildzeiten bei wiederholtem Maschinenwechsel, großen CAD-Dateien, offenen Plots und paralleler Optimierung vergleichen. | Einzelne Lastläufe durchgeführt. Mehrstündiger Speichertest mit CAD-Wechsel und Optimierung steht aus. |
| Schnittstellen prüfen | Echte Herstellerexporte importieren, SPS-Zyklusjitter messen und dieselbe Referenzfahrt in FMU, CLI, Python und App vergleichen. | CLI und Python für Vergleich, Nachfahren, Messung und Reglerreserve verglichen. Weitere Herstellerexporte, SPS-Jitter und gemeinsamer FMU-Lauf offen. |
| Bedienabläufe absichern | Dateidialoge, Kontextmenüs, getrenntes Plotfenster, Tastatursteuerung und Skalierung auf mehreren Monitoren testen. | Ausgewählte Fenster-, Qualitäts-, Maus- und Diagrammtests. Keine reale Mehrmonitorabnahme. |

## Nachprüfung mit den kombinierten Parametergrenzen

Am T-Portal unterschritt auch der Zwischenwert 0,031 beim gemeinsamen Ändern von Riemendämpfung,
Zugsteifigkeit und Getriebesteifigkeit die Phasenvorgabe (33,95°). Mit 0,029 ergeben sich 35,55° und
9,31 dB als Minima in 2.136 bzw. 2.492 Motorprüfungen der beiden Varianten.
Beim Spindel-Hexapod bestanden die 1.836 Einzelprüfungen mit 0,36. Bei gleichzeitiger Änderung von axialer
Dämpfung, Muttersteifigkeit und Plattformmasse ergaben sich sieben Unterschreitungen, davon die größte
an Bein 5 mit 5,03 dB. Mit 0,32 ergeben sich 57,62° und 6,96 dB über 2.124 Prüfungen. Die Abweichung im
Stillstand steigt von 1,273 auf 1,405 µm bei 50 µm Vorgabe. Das sind simulierte diskrete Kombinationen.
Zwischen den Punkten kann ein anderes Minimum liegen.

## Erstkontakt und Rechenbeispiele

Eine Querverschiebung von 9 µm bei 0,5 m/s verschiebt den Kontakt um 18 µs von 0,86 auf 0,860018 s.
Im alten Lauf erschien er erst bei 0,8600625 s. Das neue Verfahren halbiert bei erkanntem Eintritt das
Zeitintervall 20-mal, wertet Maschinengeometrie und Hindernisbewegung neu aus und wählt unter mehreren
Treffern den frühesten. Der Handfall stimmt auf 5 ns. Das ist die Prüftoleranz des geradlinigen Falls.
Die Zustände werden zwischen zwei Stützstellen linear interpoliert. Ein vollständiger Durchtritt zwischen
zwei freien Abtastungen bleibt möglich. 51 Prüfungen zu Kontakt, Zustand, Architektur und Laufaufwand bestanden.

Die 14 Bauteilbeispiele liegen in `examples/component-study.toml`. Zehn Tests prüfen die Gleichungen und
Grenzfälle der Bauteil- und Balkenrechnung. Das Beispiel mit `component single-axis` wurde über `bundle`
und `rerun` wiederholt. Null abweichende Zahlen in beiden Ergebnisdateien. Der Herkunftsnachweis wird separat
geschrieben und wurde von diesem Zahlenvergleich ausgenommen.

## Bildprüfung

Zweimal je 118 Aufnahmen bei 1440 × 900 Fenstergröße, Qualitätsstufe Mittel, simulierte Zeit null,
37 registrierte Modelle und 22 Dateien aus zwei Blickrichtungen. Die zweite Bildserie lag bei höchstens
0,135 RMS und einem maximalen Unterschied von 1 in den Zellenwerten (8 Bit). Vor dieser Überarbeitung
waren die äußeren Anschlusskästen des Hexapods angeschnitten.
Die Prüfung verwendet ein Raster von 20 × 15 Zellen mit mittlerem RGB und lokalem Kontrast. Die Grenzwerte
2 RMS und 32 pro Einzelwert sind gewählte Schwellen für eine Bildkontrolle. Geometrie, Maßhaltigkeit
und Farbtreue brauchen eigene Prüfungen.

Ein späterer Vergleich überschritt bei der Transportbahn vorn mit RMS 2,110 die Grenze.
Das Pausieren nach dem Start des Simulations-Threads garantiert keinen festen Zeitpunkt.
Bei der Bahn führt bereits eine geringe Erwärmung zum Wechsel der Materialdarstellung.
Die Standbilder verwenden jetzt dieselbe Uhr wie der Filmexport, bei Zeit null mit einer
zusätzlichen Prüfung am gezeichneten Zustand. Damit entsprach die Frontansicht wieder
bytegenau dem ersten PNG. Alle 118 Ansichten blieben innerhalb der ursprünglichen Grenzen
mit höchstens 0,126 RMS und einer lokalen Differenz von höchstens 2 Stufen.

Bei aktiver Werkzeugkamera speichert der Bildtest beide Ansichten aus demselben Bildschritt.
Die Datei mit der Endung `.inset.png` enthält die Nahansicht. Die Zeitmessung verwendet
weiterhin die laufende Simulation. In `timings.csv` stehen die tatsächlichen Abmessungen
der 3D-Textur und die Skalierungsfaktoren nach der Einrichtung, nach 60 Aufwärmbildern und
am Ende. Die Fenstergröße schließt die Bedienfelder ein.

```powershell
cargo test --profile quick --locked -p sim-app --bin sim-app --no-run
# $exe bezeichnet das so gebaute Testprogramm
pwsh tools/render-check.ps1 -Executable $exe -OutputDirectory views
pwsh tools/render-check.ps1 -Executable $exe -OutputDirectory speed -Frames 600 -Subjects 't-gantry,hexapod' -Adaptive -MaxP99Ms 16.67
```

Der zweite Aufruf prüft die gewählte Grenze auf dem jeweiligen Rechner. Die maximale Wartezeit beim
Ansichtswechsel kann zusätzlich mit `-MaxSetupMs` begrenzt werden. `-Candidate` schreibt nach einer beabsichtigten
Änderung eine separate Datei `candidate.csv`. Die geprüfte Referenz in `tools/render-reference.csv` bleibt dabei
unverändert.

## Kurbelhexapod

Mit 0,10 Nm s/rad verletzten 6 von 3744 Einzelprüfungen die Phasengrenze. Das Minimum
lag bei 34,89° ohne Nutzlast und Reibung bei 2 Nm s/rad Getriebedämpfung.
Mit 0,090 bestanden alle 4512 Zeilen einschließlich der gemeinsamen Ecken von Getriebedämpfung,
Kurbelträgheit und Plattformmasse. Die kleinsten Reserven betrugen 37,19° und 9,75 dB.
Der nominelle Haltefehler steigt von 255 auf 286,8 µm bei geschätzter Grenze von 1000 µm,
der Winkelfehler von 95,42 auf 97,21 µrad bei 2000 µrad. Die numerische Schätzung des
neuen Laufs beträgt 5,1 µm bzw. 0,097 µrad. Das Raster belegt die geprüften Fälle.

```text
sim-cli margins hexapod-rotary --corners gearbox.damping_nm_s_rad,crank.inertia_kgm2,mass.platform_kg
sim-cli verdicts hexapod-rotary --numerics
```

## Zuordnung der 107 Arbeitspunkte

Die erste Bestandsaufnahme oben beschreibt den damaligen Stand. Diese Übersicht bezieht die nachfolgenden
Änderungen ein. Zu jedem Bereich stehen die nachprüfbare Funktion und ihre Aussagegrenze nebeneinander.
Die [Bedienbeispiele](../de/benutzerhandbuch.md#ein-ergebnis-prüfen-und-reproduzieren) und die
[Bauteildaten](../../examples/component-study.toml) gehören dazu.

| Punkte | Prüfung oder Funktion | Aussagegrenze |
|---|---|---|
| 001–002 | `inventory` löst die Eingaben auf. Das Beispielprogramm `source_inventory` erfasst zusätzlich Quelltexte und das Annahmenverzeichnis. | Eine gemeinsame Quellenangabe gilt für alle Elemente einer Liste. Fundstellen im Code brauchen fachliche Sichtung. |
| 003–004 | `verdicts --evidence` führt Grenzwertquellen, abgeschaltete Effekte, fehlende Prüfungen und Ergebnisstatus zusammen. Eingabe- und Modellprüfungen fangen unzulässige Kombinationen ab. | Eine Streubreite belegt keinen experimentell bestätigten Gültigkeitsbereich. |
| 005–007 | `numerics --converge` verfeinert die Integration. Fehlende und mehrdeutige Zuordnungen bestätigen kein Bestehen. | Schätzung für die erfassten Zyklusgrößen und Prüfungen. Ereignisse zwischen zwei Abtastungen können fehlen. |
| 008–011 | `analyze --balance`, Handrechnungen, Importtest mit Vorsätzen und physikalischen Dimensionen. | Die Lagerreaktion ergibt sich aus der Bilanz. Beim Massenaustausch oder bewegten Bezugssystem entfällt sie. |
| 012–014 | `uncertainty` prüft die Korrelationsmatrix und vergleicht lokale Empfindlichkeiten bei zwei Schrittweiten. | Standardabweichungen und Korrelationen erfordern Eingabedaten. Schaltpunkte können die lineare Näherung verletzen. |
| 015–018 | `report --numerics`, `bundle`, `rerun`, Prüfnachweis und offene Projektfreigaben. | Ein reproduzierter Rechenlauf bestätigt die Reproduzierbarkeit. Für eine Bestätigung am Gerät braucht es unabhängige Messungen. |
| 019–023 | `friction`, `mesh` und `span` berechnen Haften, Gleiten, Losbrechen, Flankenspiel, Hysterese, Eingriffssteifigkeit und Trumschwingungen. | Die 14 Zusatzrechnungen verwenden den Zyklus als Eingabe. Sie verändern seine Bewegung nicht. |
| 024–026 | `cantilever` und `rotor` berechnen Biegung, Torsion, höhere Moden, Kreiselmoment und Kräftepaar. | Kleine Balkenverformung, gleichförmiger Querschnitt und starrer Rotor im jeweiligen Modell. |
| 027–030 | `thermal_pair`, `bearing`, `electric` für temperaturabhängige Werkstoffwerte, Wärmeleitung und Verlustanteile. | Der Wärmeübergang gilt für zwei nach außen isolierte Körper. Elektrische Verluste beziehen sich auf den angegebenen Betriebspunkt. |
| 031–032 | `gas`, `oil`, `grip` für Kammerzustände, Leckage und Schlupf nach Lastwechsel. | Vorzeichen, Absolutdruck, Dampfdruck und Greifweg beachten. |
| 033–034 | Eingrenzung des Erstkontakts und `stop` für Feder, Dämpfer, Hub und Rückprall. | Die 5 ns sind die Prüftoleranz des geradlinigen Handfalls. Ein vollständig übersprungener Kontakt bleibt möglich. |
| 035–038 | `fit`, `wear`, Trägheitsprüfung, Einheiten- und Grenzfalltests. | Die Lebensdauerrechnung braucht eine geeignete Wöhlerlinie und Lastamplitude. |
| 039–043 | `margins` und `tune` mit Einzelgrenzen, gemeinsamen Ecken und verfeinerter Resonanzsuche. Die vier Reglerraster sind oben angegeben. | Die gemeinsamen Ecken betreffen die benannten Parameter. Das Raster schließt tiefere Minima dazwischen nicht aus. |
| 044–050 | `stop --gear-envelope` über Auslöser und Kategorien. `faults --campaign` für Bremsen, Sensoren, Verzögerungen und zeitweilig langsame SPS. | Unbekannte Nothaltwerte und nicht berechenbare Szenarien bleiben sichtbar. Ein realer Bremsversuch steht aus. |
| 051–057 | Materialdarstellung, Kontaktverschattung, indirektes Licht, Spiegelungen sowie projizierte Breite und Segmentzahl von Leitungen. | Bildvergleich und Geometrietests prüfen Änderungen. Materialdaten und Licht sind für die Darstellung gewählt. |
| 058–062 | Zahnteilung und Umlenkung, Drehmarken, verschobene Baugruppen, werkzeuggeführter Schnitt und Zug- oder Druckrichtung. | Die Explosionsansicht ändert nur die Darstellung. Axialpfeile setzen eine angegebene Normalspannung voraus. |
| 063–066 | Mittlere Leistung und Verluste, Temperatur- und Spannungsfarben, gehaltene Modenphase und markierte kritische Punkte. | Farben beziehen sich auf die verfügbaren Bauteilwerte. Eine kontinuierliche räumliche Feldlösung fehlt. |
| 067–072 | Maßstab 1:1, Winkel und Projektionen, synchrones Zweitbild, mitfahrende Kamera und Farbskala mit wachsender Helligkeit. | Die Helligkeitsprüfung erfasst auch ausgeblendete Farbkanäle. Für die individuelle Wahrnehmung bleibt eine Nutzerprüfung sinnvoll. |
| 073–075 | Zwei Ansichten pro Modell und Datei, Bild- und Filmexport, Kurvenzoom und technische Beschriftung. | 37 registrierte Modelle und 22 Maschinendateien ergeben 118 Bilder. Die zusätzliche Funktion im Testregister kontrolliert die Vollständigkeit. |
| 076–082 | Aufwärmen, getrennte Messung des Ansichtswechsels und der Bildzeiten, Wiederverwendung von Licht und Geometrie, adaptive Qualität, Detailstufen und Vorprüfung der Schnittgeometrie. | Der Test wartet auf die GPU. Fensterpräsentation und Bildschirmübertragung sind ausgenommen. |
| 083–087 | Gemeinsames Threadlimit, verschachtelte Aufträge, SIMD für Bilddaten, GPU-Ausgabe und ruhende Simulation bei Pause. | Der Grenzwert gilt im jeweiligen Prozess. Der direkte Exportpfad setzt passende Bildformate voraus. |
| 088–092 | Dauerlauf, Speicherproben, Bildzeitgrenzen, Ladezeit und interne Eingabemessung. | Die Eingabezeit endet in der Anwendung. Die Verzögerung bis zur sichtbaren Ausgabe erfordert einen externen Messaufbau. |
| 093–095 | Motor- und Getriebesuche mit Alternativen nach Energie, Masse, Zeit sowie Kosten bei vorhandenen Preisen. | Die Pareto-Auswahl gilt für die geprüften Kandidaten. Fehlende Preise sind keine Nullpreise. |
| 096–098 | STEP-Baugruppen, Plausibilität des Trägheitstensors und Vorschläge für gleichachsige Zylinderpaare. | Die Geometrie allein bestimmt weder die Gelenkart noch das mechanische Spiel. |
| 099–100 | Kanalvertrag für Zeittakt, Einheiten und Reihenfolge sowie Verbesserung der Identifikation und Prüfung gegen die drei ISW-Fahrten. | Die Vorzeichenabweichung beim Halten bleibt eine offene Messfrage. |
| 101–103 | Variantenhistorie, Antworten auf einzelne Parameteränderungen und Berichte mit Formeln und Annahmen. | Eine beobachtete Empfindlichkeit kann mehrere Ursachen haben. |
| 104–107 | Kanalvergleiche zwischen App, CLI, Python und FMU, Bedienfunktionen, Sprachschlüssel, Platzhalter und Handbuchoptionen. | Die automatischen Prüfungen vergleichen Struktur und Ergebnisse. Die sprachliche Qualität und die Handhabung auf anderen Geräten benötigen eigene Abnahmen. |

## Parameterbestand und Wiederholung

Der Lauf von `source_inventory` erfasste 38.222 einzelne Eingaben aus 248 Dateien.
Davon waren 4.749 Schalter und 8.986 Einträge von Grenzintervallen. Die verbleibenden 24.487
Zahlen verteilen sich auf folgende Herkunftsangaben. Auch Vektoren zählen je Element.

| Herkunft | Anzahl |
|---|---:|
| Schätzung | 12.046 |
| Gewählte Größe | 7.484 |
| Katalog | 2.324 |
| Platzhalter | 1.064 |
| Ohne zugeordnete Quelle | 879 |
| Herleitung | 471 |
| Festwert | 217 |
| CAD | 2 |

3.988 Schätzwerte lagen in einem zugeordneten Intervall, 8.058 hatten kein zugeordnetes
Einzelintervall. Die Zählung umfasst auch Beispiele, Metadaten und mehrfach verwendete Werte.
Sie misst weder die Zahl unabhängiger Parameter noch den Einfluss auf ein bestimmtes Ergebnis.
In den untersuchten `default.toml` gab es keine Zahl ohne zugeordnete Herkunft.
Für die ISW-Spindelachse waren zwei nominelle Wicklungswerte und ihre Intervalle unterschiedlich
bezogen. Die Intervallgrenzen wurden auf denselben Dreiphasenbezug wie die Nennwerte umgerechnet.
Anschließend lag keine Zahl außerhalb ihres zugeordneten Intervalls.

Die erste Wiederholung eines gebündelten Prüfnachweises meldete bei unveränderten Ergebnissen
eine Abweichung im Erstellungszeitpunkt. Das Bündel führt die Zeit im Manifest. Der Vergleich prüft
die gesamte Nachweisdatei einschließlich des Ergebnisstatus. Ein absichtlich geänderter Status
führt im Regressionstest zu einer Abweichung.

## Dauerlauf mit Maschinenwechsel

Am 26. Dezember lief der Renderer 7.430 Sekunden in einem Prozess bei 1440 × 900. Viermal
alle 37 registrierten Modelle mit je 50 Sekunden Bildlauf und einer parallel gestarteten Zyklusanalyse.
Der Test wartet nach jedem Bild auf die GPU und lässt mindestens 80 ms zwischen zwei Bildanfängen.
Er prüft den Betrieb bei wechselnder Last. Nebenbei liefen weitere Rechnungen und Builds.
Die 81.177 Bilder belegen keine Bildrate von 60 Hz. Die längste gemessene Bildzeit betrug 1.773 ms.

| Runde | Median Ladezeit in ms | Median private MiB nach Warmlauf | Median Handles | Median Threads |
|---|---:|---:|---:|---:|
| 1 | 56,3 | – | – | – |
| 2 | 139,2 | 1.798 | 475 | 35 |
| 3 | 49,6 | 2.092 | 476 | 35 |
| 4 | 68,8 | 2.389 | 477 | 35 |

Für den Speicher zählt zunächst der Median der Messungen in der zweiten Hälfte jeder Szene.
Der Median der **paarweisen** Differenzen für dieselbe Maschine von Runde zwei bis vier lag
bei +419 MiB privatem Speicher und −167 MiB residentem Speicher. Gleichzeitig änderten sich
die Anzahlen um +2 Meshes, 0 Bilder, 0 Materialien und einen Handle im Median. Der größte gemessene
private Speicherbedarf lag bei 2.604 MiB. Diese Zähler können nicht zwischen Reserven des Treibers,
Speicherpools und verlorenen Zuteilungen unterscheiden.

144 der 148 Hintergrundanalysen lagen innerhalb der 50 Sekunden vor. Offen blieben das Regalbediengerät
in den Runden zwei und vier sowie der Palettierer und der Doppel-SCARA in Runde vier.

```powershell
pwsh tools/soak.ps1 -Executable $exe -OutputDirectory endurance
python tools/soak_report.py endurance
pwsh tools/soak.ps1 -Executable $exe -OutputDirectory repeat -Rounds 3 -Subjects 'stacker-crane,palletiser,dual-scara' -Seconds 120 -SampleSeconds 2
python tools/soak_report.py repeat --rounds 3 --machines 3
```

Nach dem Programmstart lagen die drei größten Zunahmen zwischen zwei Prozessproben bei
204,5 MiB (151 bis 156 s), 241,0 MiB (3.110 bis 3.115 s) und 264,2 MiB (5.968 bis 5.973 s).
Die Unterschiede im residenten Speicher betrugen im selben Zeitraum −58,6, −16,8 und +7,4 MiB.
Die Messung erfasst keine einzelnen Allokationen. Die beiden Uhren für Prozess und Renderer starten
leicht versetzt. Deshalb ist eine eindeutige Zuordnung zu einer Baugruppe aus dieser Tabelle nicht möglich.

Im zweiten Versuch liefen neun Szenen mit 9.950 Bildern über 1.085 s. Acht Analysen lagen nach
120 Sekunden vor. Beim Regalbediengerät fehlte das Ergebnis in Runde zwei. Von Runde zwei bis drei
beträgt der Median der paarweisen Änderungen +19,7 MiB privat und +13,6 MiB resident. Die Mediane für
Handles, Threads, Meshes, Bilder und Materialien blieben gleich. Mit drei Modellen und kürzerer Laufzeit
ist das kein Entlastungsnachweis für den längeren Test. Die einzelnen CLI-Aufrufe `analyze` dauerten
unter Last 47,0 s für das Regalbediengerät, 12,1 s für den Palettierer und 7,1 s für den Doppel-SCARA.
Diese Aufrufe enthalten keine laufende Darstellung.

Beide Dauerläufe liegen vor der Zusammenlegung von Kurvenaufzeichnung und Lastrechnung.
Für eine vorgegebene Bahn von 1,2 s einschließlich Ruhezeit hatte die getrennte Aufzeichnung den
Standardzyklus bis 2,201 s geliefert. Die Gegenprobe vergleicht jetzt die tatsächliche Bahn mit
der Zeitreihe und prüft das Ende auf einen Abtastschritt. Bei wiederholten Zyklen bleibt das
Aufnahmefenster der zweite Durchlauf. Die thermische Rechnung kann weitere Durchläufe erfordern.

## Rückwirkung der Diagnose auf die Bewegung

Beim Palettierer unterschieden sich beim ersten Vergleich der getrennten und gemeinsamen
Aufzeichnung 137 von 196 Kanälen. Eine Kontrollrechnung mit einer um 10 mm verschobenen
Prüfposition änderte den Startwert der nächsten inversen Kinematik, obwohl die Maschine
stillstand. Deshalb wird der gespeicherte Zustand nach der statischen Vorprüfung, der
Stoßberechnung und der Prüfung der Sollbewegung wiederhergestellt.

Ein erneuter Vergleich aller Abtastwerte ergab in diesen drei Fällen bitweise Übereinstimmung.
Die Zeiten sind Einzelmessungen unter wechselnder Rechnerlast im Profil `quick`.

| Modell | Zeitpunkte | Kanäle | Getrennt in s | Gemeinsam in s |
|---|---:|---:|---:|---:|
| Palettierer | 5.994 | 196 | 15,72 | 10,92 |
| Doppel-SCARA | 2.642 | 378 | 7,07 | 5,22 |
| Regalbediengerät | 35.325 | 152 | 49,13 | 31,66 |

Die Prüfung in `crates/sim-machines/tests/views.rs` vergleicht dauerhaft die Einzelachse,
das T-Portal und den Palettierer und kontrolliert den unveränderten Speicher der Kinematik.

## Renderlast bei gleichzeitigem Build

Lokaler Test mit Ryzen 7 9800X3D, GeForce RTX 5080, 3840 × 2160 Fenster, automatischer
Qualitätswahl ab Stufe Hoch und geplanter Bahn. Nach 60 Aufwärmbildern wurden je Ansicht
600 Bilder mit Warten auf die GPU gemessen. Nebenher liefen Python-Tests und die letzten
Workspace-Tests. Beim Übergang zum Hexapod begann die Übersetzung der Release-Abhängigkeiten
für die Dokumentationstests. Eine Prozessormessung während des Builds ergab 100 % Auslastung.

| Ansicht | GPU-Wartezeit vor Aufwärmen in ms | Median in ms | p95 in ms | p99 in ms | Maximum in ms | Über 1/60 s | Längste Folge |
|---|---:|---:|---:|---:|---:|---:|---:|
| T-Portal vorn | 332,65 | 7,61 | 13,87 | 19,14 | 24,38 | 8 | 1 |
| T-Portal hinten | 1.966,94 | 7,93 | 12,27 | 14,42 | 17,77 | 1 | 1 |
| Hexapod vorn | 83,42 | 14,33 | 40,03 | 48,82 | 58,22 | 237 | 56 |
| Hexapod hinten | 99,34 | 21,25 | 45,48 | 57,35 | 80,17 | 383 | 83 |

Die 3D-Textur maß anfangs 4710 × 2787 und nach dem Aufwärmen 3140 × 1858. Beim
Hexapod sank sie während der Messung weiter auf 2512 × 1486. Drei von vier Ansichten
verfehlten den p99-Grenzwert von 16,67 ms. Die Werte der GPU-Zeitstempel allein beim
Hexapod lagen bei 2,04 und 2,93 ms. Die Ende-zu-Ende-Zeit für ein Bild enthält auch CPU-Arbeit
und Warten. Die kleinere Textur konnte die langen Verzögerungen unter Last nicht ausgleichen.
Die internen Eingabezeiten lagen im p99 bei 0,18, 0,10, 0,55 und 1,23 ms.

Beim separaten Exporttest unter Last entstand das erste PNG kurz vor Ablauf des Zeitlimits,
die Rückmeldung kam innerhalb der 60 s nicht mehr an. Beim zweiten Versuch mit demselben
Zeitlimit je Auftrag wurden das deckende und das transparente Bild sowie zwei unterschiedliche
Filmbilder bei 320 × 180 geprüft. Der Test dauerte insgesamt 69,83 s.

Die 4K-Exporte wurden gesondert mit dem GPU-Testprogramm erstellt. Zwei Standbilder des
Hexapods bei 0,5 s mit je 64 Abtastungen benötigten 16,2 und 11,2 s. Die Werkzeugkamera
lieferte zusätzlich 520 × 360 Pixel je Fensteransicht. Beim T-Portal wurden ab 0,5 s von
beiden Seiten je 15 Bilder mit 30 Bildern/s und 16 Abtastungen je Bild exportiert.
Die beiden Aufträge dauerten 35,3 und 29,0 s. Bei allen 32 Ausgabedateien wurden das Format
3840 × 2160 und die Prüfsummen aller PNG-Blöcke kontrolliert. In jeder Bildfolge gab es
15 unterschiedliche Dateien.

## Wiederkehrende Verzögerungen

Auch nach Abschluss des Builds verfehlten alle vier Ansichten die p99-Grenze. Das System
war weiterhin anderweitig ausgelastet. Beim T-Portal traten höchstens drei langsame Bilder
hintereinander auf. Die ursprüngliche Umschaltung auf eine kleinere Textur reagierte darauf
nicht. Die neue Regel berücksichtigt zusätzlich mindestens sechs Bilder über 20 ms unter
den letzten 60 mit je einem Treffer im ersten und letzten Viertel. Das ist eine gewählte
Regel für die Darstellung. Ein einzelner kurzer Block von zehn langsamen Bildern löst
im Regressionstest keinen Wechsel aus. Ein Aussetzer pro zehn Bilder löst ihn aus.

| Ansicht vor der Änderung | Median in ms | p99 in ms | Über 1/60 s | Laufende Auflösung am Ende |
|---|---:|---:|---:|---|
| T-Portal vorn | 10,53 | 22,86 | 76/600 | 3140 × 1858 |
| T-Portal hinten | 10,74 | 26,72 | 101/600 | 3140 × 1858 |
| Hexapod vorn | 13,31 | 47,28 | 88/600 | 3140 × 1858 |
| Hexapod hinten | 13,49 | 26,57 | 202/600 | 3140 × 1858 |

| Ansicht nach der Änderung | Median in ms | p99 in ms | Über 1/60 s | Laufende Auflösung am Ende |
|---|---:|---:|---:|---|
| T-Portal vorn | 14,21 | 26,61 | 74/600 | 2512 × 1486 |
| T-Portal hinten | 14,36 | 49,98 | 153/600 | 2512 × 1486 |
| Hexapod vorn | 16,10 | 47,86 | 26/600 | 3140 × 1858 |
| Hexapod hinten | 8,26 | 12,52 | 0/600 | 3140 × 1858 |

Unmittelbar vor und nach diesem Lauf lag die GPU-Auslastung bereits bei 100 bzw. 99 %.
Die Gegenprobe belegt den Wechsel der Auflösung auch beim T-Portal. Sie erlaubt keinen
belastbaren Vergleich der Geschwindigkeit. 253 von 2.400 Bildern lagen über 1/60 s.
Die längste Einzelzeit betrug 336,44 ms, die größte vorab aufgelaufene GPU-Wartezeit
2.690,72 ms. Drei Ansichten überschritten die gewählte p99-Grenze. Eine gleichmäßige
Wiedergabe mit 60 Hz ist unter diesen Bedingungen nicht nachgewiesen.

## Start der automatischen Wiedergabe bei großen Ansichten

Ein weiterer Versuch bei anfangs 8 % GPU-Auslastung ergab bei automatischer Qualität
35, 78, 56 und 182 verspätete Bilder pro 600. Die Aufwärmphase endete in allen vier Fällen
noch auf Hoch mit 4710 × 2787 Pixeln. Bei fester mittlerer Qualität mit 3140 × 1858 Pixeln
lagen anschließend alle 2.400 Bilder im Budget. Das langsamste dauerte 15,24 ms.

Bei aktivierter Automatik begrenzt die Anwendung nun die zusätzliche Abtastung während der
Wiedergabe. Würden die höher aufgelösten Bilder mehr als 8.294.400 Pixel beanspruchen,
beginnt die Bewegung auf Mittel. Die Grenze ist ein gewähltes Darstellungsbudget.
Eine größere native Ansicht bleibt zunächst in ihrer nativen Auflösung. Der Test
prüft die Grenze, doppelte Bildschirmskalierung, Wiederanlauf und die Rückkehr zur
gewählten Qualität in der Pause.

| Ansicht | p99 in ms, Lauf 1 | p99 in ms, Lauf 2 | Über 1/60 s, Lauf 1 | Über 1/60 s, Lauf 2 |
|---|---:|---:|---:|---:|
| T-Portal vorn | 7,39 | 35,89 | 0/600 | 68/600 |
| T-Portal hinten | 8,64 | 7,95 | 0/600 | 0/600 |
| Hexapod vorn | 7,97 | 11,91 | 0/600 | 0/600 |
| Hexapod hinten | 7,66 | 9,18 | 0/600 | 0/600 |

Bei beiden Wiederholungen mit automatischer Qualität liefen parallel Workspace-Tests.
Im ersten Lauf war das langsamste Bild nach 12,44 ms fertig. Im zweiten Lauf stieg beim
T-Portal vorn der Median vom dritten zum letzten Viertel von 5,08 auf 15,78 ms. Die
GPU-Pässe meldeten 2,18 ms, der Render-Thread im p99 dagegen 35,02 ms. Die zweite
Reduktion auf 2512 × 1486 konnte diese Verzögerung nicht verhindern. Die unabhängige
Wartezeit vor dem Aufwärmen betrug maximal 804,92 und 1.142,74 ms.

## Dreifache Wiederholung ohne parallele Builds und Tests

Derselbe Aufruf mit `-Adaptive -MaxP99Ms 16.67` lief anschließend dreimal in Folge.
Vor und nach jedem Lauf meldete die Grafikkarte 0 bis 1 % Auslastung. Nach 60 Aufwärmbildern
wurden je Perspektive und Durchlauf 600 Bilder gemessen. In allen zwölf Reihen betrug die
3D-Auflösung bei Messbeginn und Messende 3140 × 1858 im 3840 × 2160 großen Fenster.

| Ansicht | p99 in ms, Lauf 1 | Lauf 2 | Lauf 3 | Maximum aller Bilder in ms |
|---|---:|---:|---:|---:|
| T-Portal vorn | 5,96 | 5,80 | 5,86 | 7,34 |
| T-Portal hinten | 6,76 | 6,83 | 6,52 | 7,72 |
| Hexapod vorn | 5,83 | 6,02 | 5,78 | 6,66 |
| Hexapod hinten | 6,27 | 6,56 | 6,29 | 7,96 |

Alle 7.200 Bilder lagen innerhalb von 1/60 s. Die vor dem Aufwärmen separat gemessene
GPU-Wartezeit lag zwischen 106,48 und 1.636,94 ms. Der größte Wert trat beim Wechsel
zur Rückansicht des Hexapods auf. Für die Wartezeit beim Wechsel, andere Hardware oder
Rechner unter gleichzeitiger Last lässt sich aus dieser Serie keine 60-Hz-Garantie ableiten.
