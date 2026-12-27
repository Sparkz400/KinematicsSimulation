# Kinematics Simulation

**Eine Physik-Werkbank für Bewegungsmaschinen.** Beschreiben Sie eine Maschine (Portal, Delta-Picker, Roboter, Presse, Hexapod, Seilroboter und mehr), lassen Sie ihren Zyklus laufen und sehen Sie, was Motoren, Antriebe, Riemen, Getriebe und Führungen wirklich aushalten müssen, geprüft gegen die Kennwerte der Hersteller.

![Das T-Portal fährt seinen Pick-and-Place-Zyklus in der App](../images/t-gantry-cycle.gif)

**[Im Browser ausprobieren](https://sparkz400.github.io/KinematicsSimulation/)** (ohne Installation) · [Download](https://github.com/Sparkz400/KinematicsSimulation/releases) · [Dokumentation](https://sparkz400.github.io/KinematicsSimulation/docs/) · [English](../../README.md)

## Warum

Auslegungstabellen rechnen eine Maschine als starre Massen mit festen Wirkungsgraden. Dieser Simulator bildet den Antriebsstrang physikalisch ab: Riemen als Federn, Führungsreibung nach LuGre, Getriebespiel und -verluste, die Motorwicklung mit ihrer Temperatur, ein Servoantrieb mit Kaskadenregelung und Zwischenkreis. Moment, Schleppfehler, Erwärmung und Einschwingen ergeben sich aus diesem Modell statt aus Faustregeln.

## Funktionen

- **Prüfurteile zur Auslegung.** Spitzen-, Effektiv- und thermische Last jedes Motors, Antriebs, Getriebes, Riemens, jeder Führung und jedes Lagers über einen Zyklus, bestanden oder nicht gegen Katalogwerte, mit Lebensdauern von Lagern und Führungen.
- **Fehlerbänder.** Jeder geschätzte Wert hat Grenzen; sehen Sie, wie weit sich jedes Ergebnis verschiebt, einzeln, gesampelt oder in der ungünstigsten Ecke.
- **Katalogsuche.** Der leichteste Motor mit Antrieb und Getriebe (und Achse), der besteht, aus eingebauten Daten von Siemens, Beckhoff, B&R, SEW, Lenze, Kollmorgen, Yaskawa, Festo, Bahr, Neugart, Wittenstein und weiteren.
- **Bewegungsplanung.** Bahnen aus Geraden, Kreisbögen und Splines, ein zeitoptimaler Plan innerhalb aller Grenzen, Überschleifen, Input Shaping, elektronische Kurvenscheiben.
- **Dynamik.** Resonanzen und Eigenformen über den Arbeitsraum, Stabilitätsreserven der Regelkreise, Anhaltewege in Stoppkategorie 0, 1 und 2.
- **Optimierer.** Ein kürzerer Zyklus oder weniger Energie, der jede Prüfung weiterhin besteht.
- **Echte Daten.** Eine Antriebsaufzeichnung nachfahren und Masse, Trägheit, Reibung und Riemensteifigkeit daran anpassen.
- **Eigener Regler.** Die simulierte Maschine in Momenten- oder Drehzahlregelung aus Python, einer FMU oder einer SPS über OPC UA führen.

## Neu bei Maschinen?

Die Desktop-App startet in einem **einfachen Modus** für alle, die wenig über Antriebe und Kinematik wissen: wählen, was sich bewegen soll, Gewicht, Weg und Zeit mit Reglern einstellen, Start drücken, und eine Ampel sagt in einfachen Worten, ob die Maschine das schafft. „Mach, dass es klappt“ sucht eine Einstellung, mit der es geht, und einen Riemen oder Motor kann man kaputt machen und zusehen. Ein Klick öffnet dieselbe Maschine in der Expertenansicht. Das [erste Kapitel des Benutzerhandbuchs](benutzerhandbuch.md#erste-schritte-der-einfache-modus) führt durch.

## Maschinen

| Familie | Maschinen |
| --- | --- |
| Achsen und Portale | T-Portal, Riemenachse, Kugelgewindeachse, Zahnstange, Linearmotor, Rundtisch, H-Bot, CoreXY, XYZ-Portal und Portal mit zwei Antrieben, Fünfachsmaschinen |
| Delta- und Parallelroboter | Delta mit 3 Armen, Delta mit 4 Achsen, Quattro-Art, planarer Delta, Linear-Delta, Parallel-SCARA, Hexapod (Zylinder und Kurbeln), Tripod |
| Roboter | Sechsachsroboter aus URDF (auch auf Linearschiene), SCARA, Palettierer, Wafer-Handler mit R-Theta-Z-Arm |
| Kurbel und Kurve | Servopresse, Kniehebelpresse, Rotationsmesser, fliegende Säge, Kurvenscheibe, Rundschalttisch (Malteserkreuz, Kurvenschrittgetriebe) |
| Weitere | Brückenkran mit pendelnder Last, ebener und räumlicher Seilroboter, Auf- und Abwickler mit Tänzer, Mover-Strecke mit Linearmotoren (unabhängige Mover auf geschlossener Bahn), Scherenhubtisch |

Antriebe: permanenterregte Servomotoren, Schrittmotoren, Asynchronmotoren (U/f oder feldorientiert) und Pneumatikzylinder. Neue Maschinen lassen sich ohne Programmieren in einer [Maschinendatei](maschinendateien.md) beschreiben.

## Einstieg

Neu hier? [Erste Auslegung in 10 Minuten](schnellstart.md).

**Desktop-App und Befehlszeile:** den Build für Windows, Linux oder macOS unter [Releases](https://github.com/Sparkz400/KinematicsSimulation/releases) herunterladen; [Eine Version installieren](installation.md) zeigt, was jeder braucht. Die App lässt sich im Betrieb auf Deutsch umschalten; Befehlszeile und OPC-UA-Server sprechen mit `--lang de` Deutsch.

**Python:**

```bash
pip install kinematics-sim
```

```python
import kinematics_sim as ks
import pandas as pd

cfg = ks.Config("t-gantry")         # eine eingebaute Maschine mit ihrer Standardkonfiguration
cfg["mass.payload_kg"] = 3.5        # jeden Wert ändern
print(pd.DataFrame(ks.verdicts(cfg)))   # jede Prüfung des Zyklus: Wert, Grenze, ok
```

**Aus dem Quelltext** (Rust stable, Edition 2024):

```bash
cargo run --release -p sim-app                                  # Desktop-App
cargo run --release -p sim-cli -- verdicts t-gantry --lang de   # Befehlszeile
```

Weiter mit dem [Benutzerhandbuch](benutzerhandbuch.md), dem [Überblick mit den Grenzen](ueberblick.md) und den [Beispielen](../../examples/README.md) (englisch).

## Wie genau ist es?

Jedes Bauteil und jede Kennzahl ist gegen eine Handrechnung getestet. Die Dynamik der Roboter ist gegen MuJoCo auf 1e-9 getestet (die größte gesehene Abweichung ist 2e-14), ebenso Hexapod, Tripod, Parallel-SCARA und Seilroboter auf 1e-6; die inverse Dynamik aller fünf Deltas (3 Arme, eben, linear, 4 Achsen, Quattro-Art) gegen unabhängige Lagrange-Rechnungen; der Regelkreis des Antriebs stimmt mit einer unabhängigen Python-Implementierung überein. Zwei reale Maschinen des ISW Stuttgart wurden nachgefahren, eine Kugelgewindeachse und eine Zahnstangenachse, und die Gesetze für Reibung, Wärme und Übertragungsfehler eines Getriebes mit einem gemessenen Robotergetriebe verglichen. Am Kugelgewinde, mit der Reibung, die an einer Aufzeichnung angepasst ist, weicht das simulierte Motormoment an dieser Aufzeichnung um 4,6 % des Spitzenmoments im Effektivwert vom gemessenen ab, an den fünf als Prüfung zurückgehaltenen um 2,1 bis 6,1 %; einzelne Abtastwerte um bis zu 72 % (am Ruck, mit dem die Sinus-Aufzeichnung endet; ohne ihn liegt deren Effektivwert bei 13,1 % ihrer eigenen Spitze, eine Zahl, die kein Test prüft). Ein Test hält diese Zahlen in N m fest; siehe [datasets/RESULTS.md](../../datasets/RESULTS.md).

Die Gleichungen sind geprüft; die Parameter einer bestimmten Maschine (Reibung, Dämpfung, Steifigkeit) sind oft Schätzungen, und die Konfigurationen kennzeichnen sie. Vergleiche und Tendenzen sind belastbar; absolute Zahlen sind so gut wie diese Werte. Einzelheiten: [Überblick und Grenzen](ueberblick.md) und [Validierung](validierung.md). Messdaten Ihrer Maschine sind der wertvollste Beitrag: siehe [datasets](../../datasets/README.md).

## Schnittstellen

| Oberfläche | Wofür |
| --- | --- |
| Desktop-App | 3D-Ansicht, Oszilloskope, Zyklusanalyse, Suche und Einstellhilfe |
| `sim-cli` | Skripte und CI; Ausgabe als CSV |
| [MCP-Server](../mcp.md) (englisch) | KI-Programme (Claude, Cursor, jeder MCP-Client): Auslegung, Suche und Reserven im Gespräch |
| [Python](python.md) | Ergebnisse für NumPy und pandas, Parameterstudien, eigener Regler |
| [FMI 2.0 / 3.0](fmi.md) | Co-Simulation in Simulink, OpenModelica, Dymola |
| [OPC UA](sps.md) | Virtuelle Inbetriebnahme mit einer SPS (PLCopen-artige Achsen) |
| [Browser](web.md) | Demo und Auslegungsprüfung ohne Installation |

## Dokumentation

Auf Deutsch: [Erste Auslegung in 10 Minuten](schnellstart.md) · [Installation](installation.md) · [Benutzerhandbuch](benutzerhandbuch.md) · [Überblick und Grenzen](ueberblick.md) · [Maschinendateien](maschinendateien.md) · [Modellreferenz](modellreferenz.md) · [Mechanismen](mechanismen.md) · [Validierung](validierung.md) · [Messanleitung](messanleitung.md) · [Python-Modul](python.md) · [Browser](web.md) · [FMI-Export](fmi.md) · [SPS-Inbetriebnahme](sps.md) · [Feldbus-Emulation](feldbus-emulation.md) · [Anbindungen](integrationen.md)

Nur auf Englisch: [Config reference](../config-reference.md) · [Catalogue](../catalogue.md) · [MCP server](../mcp.md) · [Roadmap](../../ROADMAP.md) · [Changelog](../../CHANGELOG.md)

## Lizenz

Wahlweise unter [MIT](../../LICENSE-MIT) oder [Apache-2.0](../../LICENSE-APACHE). Der OPC-UA-Server nutzt `async-opcua` (MPL-2.0); Einzelheiten im englischen [README](../../README.md#license).
