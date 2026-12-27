# Überblick: was das Programm aussagen kann

Neu hier? Zuerst die [Erste Auslegung in 10 Minuten](schnellstart.md).

Was der Simulator Ihnen sagen kann, was nicht, und ein Rundgang von fünf Minuten durch die Befehlszeile mit echten Ausgaben. Installation und Einstieg: die [deutsche Einstiegsseite](README.md) und [Installation](installation.md).

## Was das Programm aussagen kann und was nicht

Für eine Maschine, die in einer Konfigurationsdatei beschrieben ist, liefert es:

- Spitzenmoment, Effektivmoment und kubisches Mittel des Moments, Drehzahl, Strom, Übertemperatur der Wicklung und Energie je Motor über einen Zyklus oder eine Bahn
- wie viel vom Moment jedes Motors auf Trägheit, Schwerkraft, Reibung und Riemen entfällt, wo die Energie eines Zyklus verloren geht (jede Führung, Welle, jedes Getriebe, jeder Dämpfer, die Wicklungen, der Bremswiderstand) und was die Reibung jeder Führung an ihrem Arbeitspunkt tut
- ob dieser Zyklus die Grenzwerte der Bauteile in der Konfiguration einhält (Drehmoment-Drehzahl-Kennlinie, S1, Wicklungstemperatur, Getriebe, Riemenkraft, schlaffes Trum und Zahnbelastung, Zwischenkreis und Bremswiderstand, Führungsbelastung und Radialkraft auf die Welle, Einschwingen an der Greifposition), und die eigenen Prüfungen der Maschine: Drehzahl, DN-Wert, Knickung und Lebensdauer eines Kugelgewindetriebs, Vorschubkraft einer Zahnstange, Lebensdauer eines Wellgetriebes, Kraftreserve einer Presse, Rutschen eines Wafers, Seilkräfte, Bahnzug an Kern und vollem Wickel, Synchronität eines Schrittmotors, Endlagenenergie eines Pneumatikzylinders
- wie viele Stunden die Lager der Scheibenwellen, die Planetenlager des Getriebes und die Führungen in diesem Zyklus halten, gegen eine geforderte Lebensdauer (ISO 281 mit a_ISO, die Getriebeformel von Siemens, die Formel der Führungshersteller; für den Riemen gibt es stattdessen eine zulässige Zahnbelastung, weil kein Riemenhersteller eine Lebensdauer veröffentlicht), und wie lange die Verzahnung eines Getriebes über ihrem Nennmoment hält
- wie sich diese Ergebnisse verschieben, wenn ein unsicherer Wert an seiner unteren oder oberen Grenze liegt, oder wenn alle unsicheren Werte zugleich abweichen
- wie weit die Werkzeugspitze von ihrer Bahn entfernt ist und was Reglerverstärkungen, Überschleifen, Input Shaping und Reibungsvorsteuerung daran ändern
- wie schnell eine Bahn innerhalb jeder Grenze gefahren werden kann, die ein Prüfurteil an einem Punkt der Bahn beurteilt, und der über den ganzen Zyklus für Motoren, Antriebe und Getriebe (ein zeitoptimaler Plan)
- wie weit die Maschine fährt, wenn sie im ungünstigsten Augenblick in Stoppkategorie 0, 1 oder 2 angehalten wird, mit den Verzögerungen der Haltebremsen
- die Resonanzen der Maschine über ihren Arbeitsraum, um die Input Shaper danach einzustellen, und ihre Eigenformen
- welcher Katalogmotor mit seinem Antrieb (und Getriebe), auf welcher Katalogachse, der günstigste ist, der besteht; das eingebaute Gewicht steht für den Preis
- einen kürzeren Zyklus (höhere Grenzwerte, Überschleifen, Input Shaping, niedrigere oder gerundete Hübe), der jede Prüfung weiterhin besteht, wie geschrieben und in den Fehlerbändern
- die Energie je Zyklus gegen die Zykluszeit: die Einstellungen, die keine andere in beidem und in der Spitzenauslastung der Motoren übertrifft
- aus einer Antriebsaufzeichnung: die Masse der Nutzlast, je Motor zusätzliche Trägheit, Reibung und konstantes Moment (je Glied bei den Robotern) und die Steifigkeit des Riemens aus seinen Bewegungen
- was ein eigener Regler mit der Maschine macht: Momenten- oder Drehzahlregelung je Motor aus der FMU oder aus Pythons `ks.Sim`, beurteilt mit derselben Analyse und denselben Prüfungen wie der eingebaute Antrieb

Die Motoren sind permanenterregte Servomotoren, zweiphasige Hybrid-Schrittmotoren, an einem gesteuerten Antrieb ohne Rückführung oder geregelt an einem Geber, oder Asynchronmotoren an einem Frequenzumrichter (U/f oder feldorientiert); eine Maschinendatei kann Pneumatikzylinder mit ihren Ventilen neben die Servoachsen setzen.

Was hinter den Zahlen steht ([docs/de/validierung.md](validierung.md)):

| Geprüft gegen | Was | Wo |
| --- | --- | --- |
| Handrechnungen | Zu jedem Bauteil und jeder Kennzahl der Analyse gibt es einen Test, der sie mit einer von Hand gerechneten Zahl vergleicht: Riemenfrequenz, Reibungswerte, Lose, Zyklusmoment, Wicklungstemperatur, Zwischenkreisspannung, Führungs- und Wellenlasten, Bahnfehler, Stopps, Schritt- und Asynchronmotor, der Zylinder und mehr | [Validierung](validierung.md) |
| Unabhängige Implementierungen | Die Bewegung des T-Portals ohne Regelung gegen SciPy (0,2 % des Wegs); die Starrkörperdynamik der Roboter und die Lage ihres Flanschs gegen MuJoCo 4.0.1 (sechs URDF-Dateien, je 60 Zustände, auf 1e-9 relativ geprüft, die größte gesehene Abweichung 2e-14); Hexapod, Tripod, Parallel-SCARA und beide Seilroboter, Motormomente ihrer Zyklen und eine freie Antwort, gegen MuJoCo-Modelle mit geschlossenen Schleifen und Sehnen (1e-6); die Dynamik des D3 gegen eine Lagrange-Rechnung in SymPy und seine Massenaufteilung gegen ein Mehrkörpermodell in MuJoCo; die inverse Dynamik von D2, Linear-Delta, D4 und H4 gegen Lagrange-Rechnungen; der geschlossene Regelkreis des Antriebs an der Einzelachse gegen eine Python-Implementierung, die nach der Modellreferenz geschrieben ist (vier Stufen, 5e-10 bis 1,1e-4 der Spitze jedes Signals) | [unabhängige Referenz](validierung.md#unabhängige-referenz) |
| Messdaten | Eine Kugelgewindeachse, eine Zahnstangenachse und ein Robotergetriebe des ISW der Universität Stuttgart (öffentliche Aufzeichnungen), nachgefahren oder angepasst; was übereinstimmte und was nicht, steht unten. Eine Zeile je Datensatz, erzeugt aus dem jeweiligen `fit --dataset --report`: [datasets/RESULTS.md](../../datasets/RESULTS.md); eine Maschine hinzufügen: [eine vermessene Maschine beitragen](messanleitung.md#eine-vermessene-maschine-beitragen-schritt-für-schritt) | [gegen Messdaten](validierung.md#gegen-messdaten), [Ergebnisse je Datensatz](../../datasets/RESULTS.md) |
| Formeln und Dokumente der Hersteller | Festos eigene Momentenformel für die EXCT-30 auf 2 %; dieselben Siemens-Motoren, von zwei Skripten aus zwei Dokumenten gelesen, müssen übereinstimmen; Katalogwerte müssen zu ihrer eigenen Physik passen | [Katalog](../catalogue.md) (englisch) |
| Schlechte Eingaben | Property-Tests von Konfigurationen, Maschinendateien, Programmen, Aufzeichnungen, URDF, CAD-Dateien (STEP, DXF) und den C-Funktionen der FMU; jede Zahl jeder mitgelieferten Konfiguration auf schlechte Werte gesetzt; Fuzz-Ziele für die Leser nicht vertrauenswürdiger Eingaben | [Validierung](validierung.md) |

Diese Prüfungen belegen, dass die Gleichungen wie dokumentiert gelöst und die Katalogdaten richtig gelesen werden; MuJoCo, eine Implementierung anderer Leute, kann auch eine falsche Gleichung in der Kette der Roboter finden. Sie belegen nicht, dass die Parameter eine reale Maschine beschreiben.

**Zwei Maschinen und ein Getriebe wurden vermessen, von anderen; sonst nichts.** Den Kugelgewinde-Prüfstand des ISW Stuttgart ([`datasets/isw-ball-screw-axis`](../../datasets/isw-ball-screw-axis/), CC BY 4.0) fährt der Simulator mit den aufgezeichneten Sollwerten nach. Mit der Reibung, die an seiner S-Profil-Aufzeichnung angepasst ist, weicht das simulierte Motormoment vom gemessenen um 4,6 % der Spitze im Effektivwert ab (27 % am ungünstigsten Abtastwert); an den fünf Aufzeichnungen, die als Prüfung zurückgehalten sind, um 2,1 bis 6,1 % (15 bis 72 %; die 72 % und der kleine Anteil der Sinus-Aufzeichnung kommen vom Ruck, mit dem sie endet: ohne ihn 13,1 % und 34 % ihrer eigenen Spitze, Zahlen, die kein Test prüft; [datasets/RESULTS.md](../../datasets/RESULTS.md)). Die Anpassung legt die bewegte Masse 57 kg unter die 549 kg der Konfiguration (92 kg vor dem Wirkungsgrad der Spindel), die Haltekraft im Stillstand hat in einer Prüfung das falsche Vorzeichen, und die erste Eigenfrequenz des Modells liegt bei 137 Hz, wo die Frequenzgänge des Prüfstands 123 bis 134 Hz ergeben. Die Zahnstangenachse ([`datasets/isw-rack-pinion-axis`](../../datasets/isw-rack-pinion-axis/)) weicht um 6,2 bis 13,9 % im Effektivwert ab. Am Robotergetriebe ([`datasets/isw-cycloidal-warm-up`](../../datasets/isw-cycloidal-warm-up/)) liegt das an einer Fahrt angepasste Reibgesetz an den anderen um 0,8 bis 35 % daneben, die Öltemperatur um 0,4 bis 1,6 K. Für jede andere Konfiguration sind Reibung, Dämpfung, Steifigkeit von Führung und Gestell, Riemenvorspannung, Wicklungswiderstand und Wicklungsinduktivität sowie die Daten von Zwischenkreis und Bremswiderstand Schätzungen. Die Konfigurationen sagen das selbst: [`exct-30.toml`](../../crates/machine-t-gantry/exct-30.toml) kennzeichnet jeden Wert mit `[catalogue]` oder `[estimate]`, und jede Konfiguration hat eine Tabelle `[bounds]` mit einer unteren und einer oberen Grenze für ihre Schätzwerte. Tendenzen und Vergleiche (dieser Motor gegen jenen, mit und ohne Input Shaping) sind belastbar. Absolute Zahlen sind so gut wie die Schätzungen. Mit `verdicts --bands` sehen Sie, wie weit sich ein Ergebnis mit ihnen verschiebt.

Weitere Grenzen, die zählen:

- Die Standardkonfigurationen der beiden Riemenmaschinen sind erfundene Maschinen, keine Produkte: Motor, Getriebe, Antrieb, Riemen und Führungen sind Katalogteile, Maße und Massen sind gewählt. Die Konfigurationen der Deltas sind wie Produkte ausgelegt (Autonox RL3-1200-3kg, Codian D2-800, Festo EXPT-95; Siemens-Motoren und -Getriebe aus dem Katalog), aber Arm- und Stablängen, Massen und Trägheiten sind Schätzungen: Die Hersteller veröffentlichen sie nicht. Die übrigen Maschinen sind ausgelegte Beispiele, deren Mechanik ein typisches Teil dieser Größe schätzt, nicht den Artikel eines Herstellers. Für Schrittmotoren, Asynchronmotoren, Vakuumsauger und Durchflusswerte von Ventilen gibt es keine Katalogdaten: Ihre Werte sind Schätzungen.
- Ein Servomotor ist eine einzige Ersatzwicklung (R, L, Gegen-EMK), die den Effektivwert des Strangstroms führt und höchstens das sqrt(3/2)-Fache der Zwischenkreisspannung erhält; mit Feldschwächung (`effects.field_weakening`, in den mitgelieferten Konfigurationen an) ist sie die q-Achse eines d-q-Modells, dessen d-Strom seinem Sollwert mit der Zeitkonstante des Stromreglers folgt. Es gibt kein Drehstrommodell und keine PWM ([Modellreferenz](modellreferenz.md)).
- Der zeitoptimale Plan hält die Grenzen über den ganzen Zyklus (Wicklungstemperatur, S1, Effektivstrom, Moment der Getriebe, Lebensdauern von Getrieben, Führungen, Spindeln und Scheibenlagern, Erwärmung der Teile, mittlere Bremsleistung) nach einer Vorhersage aus dem starren Modell ein, die 5 % des Moments zurückhält, nicht nach einer Simulation.
- Stopps: Kategorie 2 bremst in Fahrtrichtung ohne Ruckbegrenzung, eine Verzögerung gilt für alle Bremsen einer Maschine, und die Prüfurteile der Stopps gibt nur `sim-cli stop`; kein Stopp ist mit einem gemessenen verglichen.
- Die Lebensdauern sind die Formeln der Hersteller und nicht mehr: der Lebensdauerbeiwert a1 der ISO 281 an den Lagern und a_ISO nur an den Lagern der Scheibenwellen, ein Lager je Scheibenwelle, die Lebensdauer der Verzahnung aus einem Wöhler-Exponenten und einem Knick, die Schätzungen sind, Tragzahlen und Schmierwerte, die zum Teil Schätzungen sind. Sie sind nicht validiert.
- Der OPC-UA-Server wurde gegen einen Client geprüft, der mit derselben Bibliothek geschrieben ist (mit den gesicherten Endpunkten und den Jitter-Kennzahlen), nicht gegen eine SPS.
- Die FMU wurde mit dem Validator und dem Simulator von fmpy geprüft und in OpenModelica 1.27.1 mit OMSimulator gerechnet; in Simulink oder Dymola importiert oder mit `fmusim` der Modelica Association oder dem FMU Compliance Checker geprüft wurde sie nicht ([FMI-Export](fmi.md)).
- Die Zahlen im Browser stimmen mit denen der Befehlszeile auf vier bis fünf signifikante Stellen überein, nicht Bit für Bit ([Auslegung im Browser](web.md)).
- Das Fenster der App wird mit künstlichen Maus-, Tastatur- und Größenereignissen getestet, und seine Bilder wurden gelesen; die Dateidialoge sind nicht getestet, wie die Bewegung über die Zeit aussieht, hat niemand angesehen, und bei 1280 x 720 verdecken die Bedienelemente der Ansicht einen großen Teil der Maschine ([validation.md](validierung.md#was-nicht-validiert-ist)).
- Das Einlesen von Antriebsaufzeichnungen und die Parameteranpassung wurden an Aufzeichnungen geprüft, die der Simulator selbst erzeugt hat, und an denen des einen Prüfstands, mit einem Skript in CSV umgewandelt; der eigene Export eines Antriebs (Startdrive, TwinCAT, CODESYS) wurde noch nicht gelesen.
- Das Regalbediengerät rechnet auf einem ausgelasteten Rechner 1,3-mal schneller als Echtzeit (1,5 s Prozessorzeit für 2 s Simulation, `sim-cli run stacker-crane --cycle`), die beiden SCARA-Arme 1,7-mal; Palettierer, Arm auf der Schiene, räumlicher Seilroboter und Sechsachsarm 2,2- bis 2,9-mal, die Hexapods 4-mal. Auf einem langsameren Rechner können sie zurückfallen.

Was noch nicht gebaut ist: [ROADMAP.md](../../ROADMAP.md) (englisch).

## Rundgang in fünf Minuten

Alle Befehle geben CSV auf der Standardausgabe aus oder mit `--out DATEI` in eine Datei. Meldungen und Fehler gehen auf den Fehlerstrom. Die Ausgaben unten sind echt, mit ausgelassenen Spalten und Zeilen, wo es gekennzeichnet ist; mit `--lang de` kommen die Meldungen auf Deutsch. Weitere Beispiele, jedes getestet: [examples/README.md](../../examples/README.md).

**Die Maschinen.**

```text
$ cargo run -q --release -p sim-cli -- list
t-gantry	T-gantry
single-axis	Single axis
delta-d3	Delta picker (3 arms)
delta-d2	Planar delta picker (2 arms)
parallel-scara	Parallel SCARA (five-bar in the horizontal plane, Z stroke, tool turn)
delta-linear	Linear delta (3 belt axes)
delta-d4	Delta picker (3 arms and a turning tool)
delta-h4	Quattro-type delta (4 arms, two-part plate)
screw-axis	Ball screw axis
rack-axis	Rack and pinion axis
linear-motor-axis	Linear motor axis
rotary-table	Rotary indexing table
urdf-arm	Six-axis arm (URDF)
scara	SCARA arm (URDF)
slider-crank	Slider-crank (servo press)
rotary-knife	Rotary knife (cross cutter)
flying-saw	Flying saw
palletiser	Palletiser (URDF, parallelogram)
hexapod	Hexapod (6 electric cylinders)
cable-planar	Planar cable robot (4 cables)
cable-spatial	Spatial cable robot (8 cables)
disc-cam	Disc cam with roller follower
tripod	Tripod (3-RPS, 3 electric cylinders)
wafer-handler	Wafer handler (R-theta-Z arm with banded links)
toggle-press	Toggle press (knuckle-joint press)
arm-on-track	Six-axis arm on a linear track (URDF, rack and pinion)
winder	Winder and unwinder with dancer
hexapod-rotary	Six-axis platform on cranks (6-RSS, rotary actuators)
geneva-drive	Indexing table with Geneva drive
cam-indexer	Indexing table with cam index drive
mover-track	Mover track (independent movers on a closed loop)
overhead-crane	Overhead crane (bridge, trolley, hoist)
toggle-press-screw	Toggle press driven by a ball screw
dual-scara	Dual-arm SCARA (URDF)
stacker-crane	Storage and retrieval machine (miniload crane)
belt-conveyor	Belt conveyor
planar-motor	Planar motor with a floating mover
```

Eine Maschinendatei läuft wie eine eingebaute Maschine: `sim-cli verdicts --machine-file machines/h-bot.toml` oder `sim-app --machine-file machines/h-bot.toml`.

**Zyklusanalyse des T-Portals in der Standardkonfiguration.** Eine Zeile je Motor, gemessen über den zweiten Durchlauf des Pick-and-Place-Zyklus. Die ersten sieben von 42 Spalten:

```text
$ cargo run -q --release -p sim-cli -- analyze t-gantry
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,...
a,6.080000,0.783081,0.285983,201.3754,0.2090,0.2252,...
b,6.080000,0.697947,0.269102,201.3875,0.1862,0.2119,...
```

**Prüfurteile.** Derselbe Zyklus, beurteilt gegen die Motordaten und die `[ratings]` der Konfiguration:

```text
$ cargo run -q --release -p sim-cli -- verdicts t-gantry
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result,unit,source,note
motor-peak,a,0.2090,1.000,ok,1,derived,
motor-thermal,a,3.712,100.0,ok,K,catalogue,
motor-s1,a,0.2860,1.270,ok,N m,catalogue,
...
gearbox-peak,a,2.132,176.0,ok,N m,catalogue,
pulley-bearing-life,a,33234,20000,ok,h,catalogue,
gearbox-life,a,390827677228,20000,ok,h,catalogue,life-above-1e6-h
belt-tooth-load,a,0.1883,1.000,ok,1,catalogue,
dc-link-energy,a,1.342,11.15,ok,J,estimate,
dc-link-overvoltage,a,572.6,820.0,ok,V,catalogue,
motor-peak,b,0.1862,1.000,ok,1,derived,
...
dc-link-energy,b,1.993,11.15,ok,J,estimate,
dc-link-overvoltage,b,587.8,820.0,ok,V,catalogue,
settling,,0.00008174,0.0001000,ok,m,fixed,
brake-reserve,a,0.1391,2.031,ok,N m,catalogue,
brake-reserve,b,0.1391,2.031,ok,N m,catalogue,
belt-tension,,282.1,1805,ok,N,catalogue,
belt-least-tension,,156.3,0,ok,N,chosen,
self-collision,,0.02499,0,ok,m,chosen,
guide-load,,187.9,23470,ok,N,catalogue,
guide-life,,515883141,20000,ok,h,catalogue,life-above-1e6-h
thermal-warm-start,,0.00002383,0.1000,ok,K,fixed,
```

Die drei Lebensdauern stehen in Stunden: das Lager, das den Riemenzug an jeder Scheibenwelle aufnimmt (ISO 281, mit ihrem a_ISO für Schmierung und Verunreinigung), die Planetenlager des Getriebes (Formel von Siemens) und die Führung, jede gegen die 20000 h aus `ratings.required_life_h`. Der Zyklus wird warm beurteilt: mit den Wicklungen bei den Übertemperaturen, auf die sie sich einstellen, wenn er lange wiederholt wird (die erste Zeile, auf dem Fehlerstrom, und die Zeile `thermal-warm-start`). `motor-s1` ist das Effektivmoment bei der mittleren Drehzahl gegen die S1-Kennlinie des Motors. `belt-tooth-load` ist die Zahnbelastung des Riemens bezogen auf das, was seine Zähne bei der Drehzahl der Scheibe zulassen (Verfahren von Megadyne): Kein Riemenhersteller veröffentlicht eine Lebensdauer in Stunden.

Der Zwischenkreis wird simuliert (`effects.dc_link`). Das Bremsen von Motor B bringt 1,99 J in die Kondensatoren, von 11,2 J Platz zwischen der Zwischenkreisspannung von 540 V und der Schaltschwelle des Bremschoppers von 770 V: Der Zwischenkreis steigt auf 587,8 V, und der Bremswiderstand arbeitet in diesem Zyklus nie. Wo er arbeitet, beurteilen ihn zwei weitere Zeilen. Werte werden mit vier signifikanten Stellen ausgegeben.

**Eine Katalogmaschine.** [`exct-30.toml`](../../crates/machine-t-gantry/exct-30.toml) ist eine Festo EXCT-30 mit zwei Siemens-Motoren 1FK2205-4AF:

```text
$ cargo run -q --release -p sim-cli -- verdicts t-gantry --config crates/machine-t-gantry/exct-30.toml
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result,unit,source,note
motor-peak,a,0.3057,1.000,ok,1,derived,
motor-thermal,a,9.335,100.0,ok,K,catalogue,
...
pulley-torque,a,3.179,12.50,ok,N m,catalogue,
gearbox-radial-load,a,984.7,2000,ok,N,estimate,
pulley-bearing-life,a,326114,20000,ok,h,estimate,
motor-bearing-life,a,83483,20000,ok,h,catalogue,
belt-tooth-load,a,0.3591,1.000,ok,1,chosen,
dc-link-energy,a,26.18,41.88,ok,J,estimate,
dc-link-overvoltage,a,692.8,820.0,ok,V,catalogue,
...
settling,,0.00004027,0.0001000,ok,m,fixed,
brake-reserve,a,0.6101,4.923,ok,N m,catalogue,
brake-reserve,b,0.6101,4.923,ok,N m,catalogue,
belt-tension,,555.8,2140,ok,N,estimate,
belt-least-tension,,255.1,0,ok,N,chosen,
self-collision,,0.02499,0,ok,m,chosen,
guide-load,,185.4,2000,ok,N,estimate,
guide-life,,3656884,20000,ok,h,estimate,life-above-1e6-h
thermal-warm-start,,0.00007058,0.1000,ok,K,fixed,
```

Die kleinste Riemenspannung im Zyklus beträgt 255 N. Mit `--bands` rechnet derselbe Befehl den Zyklus mit jedem Wert, der Grenzen hat, an seiner unteren und an seiner oberen Grenze, einen nach dem anderen: Der schlaffste Abschnitt behält 155 N, und das Werkzeug liegt im Verweilen höchstens 0,044 mm daneben. Mit `--bands --samples 200` liegen in 200 Läufen alle Werte mit Grenzen zugleich zwischen ihren Grenzen: im ungünstigsten Fall 140 N und 0,046 mm. Mit `--bands --worst` (einer Suche nach der ungünstigsten Ecke der Grenzen) sind es 93 N und 0,073 mm gegen 0,1 mm. In allen dreien besteht jede Prüfung bis auf eine: Die Lager der Scheibenwellen halten wie geschrieben 324600 h und bestehen in beiden Bandarten (mindestens 72900 h einzeln, 25250 h in den Stichproben), verfehlen die 20000 h aber an der ungünstigsten Ecke (9964 h, jeder Wert mit Grenzen zugleich gegen sie); Festo veröffentlicht zu ihnen keine Daten, und ihre Tragzahl und Schmierwerte sind Schätzungen. Ein früherer Stand dieser Konfiguration bestand `belt-least-tension` und `settling` im ungünstigsten Fall nicht. Dafür wurde die Riemenvorspannung von 300 N auf 450 N erhöht, die Ruckgrenze von X von 500 auf 150 m/s³ gesenkt, Input Shaping und Überschleifen eingeschaltet und ein zweiter Input Shaper bei 17,5 Hz hinzugefügt; die Kommentare in der Datei nennen die Gründe.

**Ein Motor mit Namen.** `--motor ARTIKEL` setzt einen Motor aus dem Siemens-Katalog S210 in jede Konfiguration ein:

```text
$ cargo run -q --release -p sim-cli -- verdicts t-gantry --motor 1FK2104-5AK
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result,unit,source,note
motor-peak,a,0.3646,1.000,ok,1,derived,
motor-thermal,a,5.257,100.0,ok,K,catalogue,
...
dc-link-energy,a,1.742,11.15,ok,J,estimate,
dc-link-overvoltage,a,582.0,820.0,ok,V,catalogue,
...
```

Der Motor bringt den Zwischenkreis seiner Einspeisung mit, 540 V wie der der Konfiguration; bei einer anderen Spannung würden Bremsschwelle und Abschaltschwelle der Konfiguration mit ihr skaliert. Ihre Drehzahlverstärkung wird auf den Rotor des Motors neu eingestellt. Siehe [Benutzerhandbuch](benutzerhandbuch.md#eine-reale-katalogmaschine-prüfen).

**Die Suche.** Jeder Motor 1FK2 im Zyklus der EXCT-30, jeder mit dem Umrichter, den der Katalog ihm zuordnet, zuerst die, die bestehen, die günstigsten zuerst (kein Katalog hat Preise; das eingebaute Gewicht von Motoren und Getrieben steht dafür):

```text
$ cargo run -q --release -p sim-cli -- search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 28 candidates
Search time on 16: ... s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k,...
,1FK2204-5AF,,6SL3210-5HE10-8UF0,siemens,400v,3.75,7.50,ok,dc-link-energy,0.7936,3.4691,21.76,...
,1FK2204-5AK,,6SL3210-5HE11-5UF0,siemens,400v,3.75,7.50,ok,dc-link-energy,0.7782,3.4692,25.60,...
...
,1FK2205-4AF,,6SL3210-5HE11-5UF0,siemens,400v,6.20,12.40,ok,dc-link-energy,0.9311,3.7871,9.33,...
...
,1FK2104-6AF,,6SL3210-5HE11-0UF0,siemens,400v,4.25,8.50,FAIL,settling,1.0218,3.2531,11.71,...
,1FK2104-5AK,,6SL3210-5HE11-5UF0,siemens,400v,3.70,7.40,FAIL,settling,2.2600,3.2125,23.29,...
,1FK2104-5AF,,6SL3210-5HE10-8UF0,siemens,400v,3.70,7.40,FAIL,settling,2.2623,3.2125,21.11,...
...
,1FK2104-4AF,,6SL3210-5HE10-4UF0,siemens,400v,2.90,5.80,FAIL,settling,5.8592,3.5224,102.81,...
...
,1FK2210-4AC,,6SL3210-5HE17-0UF0,siemens,400v,31.00,62.00,FAIL,belt-least-tension,inf,13.1658,23.15,...
```

Die leichtesten Motoren, die bestehen, 1FK2204-5AF und -5AK (3,75 kg mit ihrer Haltebremse), begrenzt der Zwischenkreis: Das Bremsen bringt 0,79 und 0,78 der Energie hinein, die er bis zur Schaltschwelle des Bremschoppers aufnimmt. Das ist die engste Prüfung jedes Motors, der besteht, bis zum 1FK2106-6AF; ab dem 1FK2208-3AC ist es das Spitzenmoment des Motors. Die 1FK2104 bestehen `settling` nicht (0,102 mm der 6AF, 0,23 mm der 5AF und der 5AK, 0,59 mm der 4AF und der 4AK, gegen 0,1 mm); `winding_rise_k` und `peak_torque_nm` unterscheiden sie. `--supply s120` durchsucht die S120-Motoren mit ihren Motor Modules, `--gearboxes NRK` fügt Getriebe hinzu an einer Maschine, die eines hat, und `--axes` probiert jeden Motor auch auf jeder Katalogachse von der Art der Maschine (für diese hier Festo EXCT und Bahr ELZI: 338 Kandidaten; die Bahr ELZI 40 kommt leichter heraus als die EXCT-30). Ein Antrieb, ein Riemen oder eine Achse lässt sich wie ein Motor nennen (`--drive`, `--belt AT5-25`, `--axis ELZI-40`). Die Tabelle geht weiter mit Rang, Energie, thermischer Auslastung und Auslastung des Antriebs, Schleppfehler, Trägheitsverhältnis, den nicht bestandenen Prüfungen, dem, was der Katalog den Schätzungen überließ, und einer Spalte je Prüfung; `--rank-by energy` (oder eine gewichtete Mischung) ordnet nach dem, worauf es ankommt, `--drives neighbours` probiert die benachbarten Antriebsgrößen, mehrere `--config` mit `--weights` beurteilen eine Mischung von Einsatzfällen, `--robust N` ordnet die besten noch einmal an der ungünstigsten Ecke ihrer Grenzen, `sim-cli transmission` fährt Übersetzung oder Scheibenradius auf der Suche nach dem Optimum durch, und `sim-cli compare-kinematics AUFGABE.toml --machines t-gantry,delta-d3,...` rechnet eine Pick-and-Place-Aufgabe auf mehreren Kinematiken nebeneinander ([welcher Antrieb passt am besten](benutzerhandbuch.md#welcher-antrieb-passt-am-besten-rangfolge-lastmix-übersetzung-und-kinematikvergleich)).

**Der Optimierer.** Ein kürzerer Zyklus, der weiterhin jede Prüfung besteht, auch in den Fehlerbändern:

```text
$ cargo run -q --release -p sim-cli -- optimise t-gantry --config crates/machine-t-gantry/exct-30.toml
setting,before,after
cycle_s,2.0480,1.7560
dwell_error_peak_m,4.027e-5,5.648e-5
dwell_angle_error_peak_rad,0.000e0,0.000e0
bands_fastest_cycle_s,,1.3900
bands_fastest_fails,,belt-least-tension settling
bands_steps_back,,4
bands_excused,,
Cycles simulated: search + error bands 40 + 798
axis.x.max_acceleration_m_s2,25.0,56.25
axis.x.max_velocity_m_s,2.5,3.75
axis.z.max_acceleration_m_s2,15.0,33.75
axis.z.max_velocity_m_s,1.5,2.25
effects.input_shaping,true,false
```

Die Suche beurteilt die Konfiguration, wie sie geschrieben ist; ihre schnellste Einstellung, 1,39 s, besteht `belt-least-tension` und `settling` in den Fehlerbändern nicht (jeder Wert mit Grenzen an seiner unteren und an seiner oberen Grenze, wie `verdicts --bands`). Darum geht der Optimierer vier Schritte seiner Suche zurück, auf 1,756 s, die auch dort bestehen. Die Bänder ändern einen Wert nach dem anderen: An der ungünstigsten Ecke der Grenzen (`verdicts --bands --worst` mit den fünf Einstellungen oben) besteht dieses Ergebnis `settling` nicht (0,22 mm gegen 0,1 mm; der Riemen behält 39 N; und `pulley-bearing-life` nicht, wie dort auch die geschriebene Konfiguration), es nimmt also die Reserven zurück, die die Konfiguration für ihren ungünstigsten Fall bekommen hat. `optimise --worst` beurteilt das Ergebnis stattdessen an dieser Ecke, um den Preis einer weit längeren Suche.

**Eine Pfaddatei.** Geraden, Bögen und Splines, von dort, wo die Maschine steht (das T-Portal in der Standardkonfiguration beginnt bei 0,1, 0,35):

```text
$ cat examples/corner.path
# A path on the T-gantry's two axes (x, z in m): line, arc, line, from the start pose (0.1, 0.35).
# The first path file printed in docs/overview.md; see docs/user-guide.md, "Run a path and read path error".
line,0.5,0.35
arc,0.6,0.25,0.5,0.25,cw
line,0.6,0.05

$ cargo run -q --release -p sim-cli -- analyze t-gantry --path examples/corner.path
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,...,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,...
a,2.128000,0.771157,...,1.782e-4,1.028e-4,1.951e-4,...
b,2.128000,0.457023,...,1.782e-4,1.028e-4,1.951e-4,...
```

Mit `--time-optimal` dauert derselbe Pfad 1,658 s statt 2,128 s (beide mit 0,3 s Ruhe am Ende), und der Bahnfehler steigt von 0,18 mm auf 0,21 mm. Dieser Plan nimmt Geschwindigkeit und Beschleunigung aus dem, was die Maschine hergibt, statt aus den Achsgrenzen, und hält die Ruckgrenzen der Achsen ein. Er hält Punkt für Punkt entlang des Pfads jede Grenze ein, die ein Prüfurteil an einem Punkt beurteilt: die Drehmoment-Drehzahl-Kennlinien und Drehzahlen der Motoren, den Höchststrom der Antriebe, Moment und Eintriebsdrehzahl des Getriebes, die Riemenscheibe, die Riemenspannung, die Führungen, die Spitzenleistung des Bremswiderstands und die eigenen Teile der Maschine; nicht, was über den ganzen Zyklus beurteilt wird (Erwärmung, S1, Effektivstrom, Lebensdauern), das zeigt die Analyse.

In den Achsgrenzen kriecht der Pfad mit 0,07 m/s in den Bogen hinein und aus ihm heraus, weil dort die Beschleunigung zum Mittelpunkt springt. Mit `--set profile.path_tolerance_m=0.0001` darf der Planer an beiden Enden des Bogens Übergangskurven einlegen: Der Pfad weicht dann um bis zu 0,1 mm von dem der Datei ab, fährt mit 0,40 m/s in den Bogen und dauert 1,890 s.

Zeilen `spline,x,z`, die aufeinander folgen, bilden eine glatte Kurve durch ihre Punkte:

```text
$ cat examples/curve.path
# A path on the T-gantry's two axes (x, z in m): a line, a smooth curve through two via points (spline), a line,
# from the start pose (0.1, 0.35). The second path file printed in docs/overview.md; see docs/user-guide.md, "Run a path".
line,0.3,0.35
spline,0.45,0.3
spline,0.55,0.15
line,0.55,0.05

$ cargo run -q --release -p sim-cli -- analyze t-gantry --path examples/curve.path
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,...,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,...
a,2.084000,0.768967,...,1.795e-4,1.036e-4,1.952e-4,...
b,2.084000,0.459023,...,1.795e-4,1.036e-4,1.952e-4,...
```

Die Kurve verlässt die erste Gerade in deren Richtung und endet in der Richtung der letzten. Wo sie an eine Gerade anschließt, springt die Krümmung, darum ist der Pfad dort langsam, wie eine Gerade in einen Bogen.

**Mehr im Benutzerhandbuch:** Anhaltewege (`sim-cli stop`), der eigene Regler mit Momenten- oder Drehzahlvorgabe (Pythons `ks.Sim`, `command.mode.<motor>` der FMU), eine Riemenachse mit Schrittmotor und ein Hubwerk mit Asynchronmotor, ein Pneumatikzylinder neben einer Servoachse, eine gemessene Aufzeichnung nachfahren und anpassen ([Benutzerhandbuch](benutzerhandbuch.md)).

![Das T-Portal in der App mit ihren Bedienfeldern](../images/3d-view.png)

**Die App** tut dasselbe aus ihrem rechten Bedienfeld heraus: die Zyklusanalyse mit ihren Prüfungen und deren Fehlerbändern (ein Wert nach dem anderen oder als Stichproben, auch über die Verläufe gezeichnet), die Rangfolge der Empfindlichkeiten, der Optimierer, die Motorsuche mit einer Schaltfläche, die einen Motor in die laufende Maschine setzt, Pfade und Aufzeichnungen aus Dateien (ein geplanter Pfad wird auch in der 3D-Ansicht gezeichnet, der gefahrene nach Fehler, Geschwindigkeit oder Auslastung gefärbt; eine nachgefahrene Aufzeichnung wird gegen ihre Simulation aufgetragen), die Arbeitspunkte über der Drehmoment-Drehzahl-Kennlinie, der Frequenzgang der Mechanik mit der Anpassung der Riemensteifigkeit, die in der 3D-Ansicht schwingenden Eigenformen, die Karte des Arbeitsraums und die Hilfe zum Einstellen der Regler.
