# Ausbauplan: vom Prüfwerkzeug zum Auslegungswerkzeug

Stand 22. Dezember 2026, auf `main` e1bc8865 (Version 1.2.0). Gebaut sind alle Wellen, 0 bis 7, was daraus wurde steht in
[PROGRESS.md](PROGRESS.md). Größen sind relativ
(S, M, L), keine Zeitangaben. Jede Zeile „Schnitt“ ist ein eigener Pull Request, der für sich nützlich ist.

- [1. Ziel und Reihenfolge](#1-ziel-und-reihenfolge)
- [2. Was die Vorprüfung ergeben hat](#2-was-die-vorprüfung-ergeben-hat)
- [3. Regeln für alle Pakete](#3-regeln-für-alle-pakete)
- [A. Physik](#a-physik)
- [B. Aufgabe rein, Maschine raus](#b-aufgabe-rein-maschine-raus)
- [C. Maschinen-Baukasten](#c-maschinen-baukasten)
- [D. Ganze Linie](#d-ganze-linie)
- [E. Firmenpaket](#e-firmenpaket)
- [F. Bahnen leichter machen](#f-bahnen-leichter-machen)
- [G. Verständlicher machen](#g-verständlicher-machen)
- [H. Für Experten](#h-für-experten)
- [4. Was bewusst nicht gebaut wird](#4-was-bewusst-nicht-gebaut-wird)
- [5. Risiken](#5-risiken)
- [6. Entscheidungen, die Nico trifft](#6-entscheidungen-die-nico-trifft)
- [7. Quellen](#7-quellen)

## 1. Ziel und Reihenfolge

Heute gibt man eine Maschine vor, und das Programm prüft sie. Am Ende dieses Plans gibt man eine Aufgabe vor und bekommt
eine Maschine, versteht warum sie so aussieht, und kann sie als Angebot weitergeben.

Die Reihenfolge folgt den Abhängigkeiten, nicht der Reihenfolge der Wunschliste:

| Welle | Inhalt | Warum hier | Größe |
| --- | --- | --- | --- |
| 0 | Doku-Fehler, vier Versuche (S1 bis S4) | Klärt die Annahmen, auf denen L-Pakete stehen | S |
| 1 | A6 Gegenrechnung D4/H4 · G0 Jacobi-Matrix · B1 Maßgesetze Delta · E1 Stückliste · F1 Zeitleiste | Grundlage für fast alles, jedes Teil klein | M |
| 2 | B2 bis B4 am 3-Arm-Delta · G1 „Warum?“ · F3 Reihenfolge und Lage | Der Kern: erste umgekehrte Auslegung | L |
| 3 | A5 Gestell und Profile · A1 Gewichtsausgleich · A4 Kippen · B5 Portale | Portale lassen sich ohne Profile nicht ehrlich auslegen | L |
| 4 | C Baukasten · G2 Pfeile · G3 Lektionen | Neue Bauteile aus Welle 3 sind dann schon als Knoten da | L |
| 5 | F4 bewegte Hindernisse · D Linie | Ein zweiter Roboter ist für den ersten ein bewegtes Hindernis | L |
| 6 | E2 bis E6 Firmenpaket · F2 DXF und CAD-Kante | Braucht fertige Varianten und Stückliste | L |
| 7 | A2 Kraftregelung · A3 Schwappen · H1 bis H4 Experten | Unabhängig, jederzeit vorziehbar | L |

Jede Welle endet mit einem auslieferbaren Stand (Vorschlag: Welle 1 und 2 = 1.3, danach eine Version je Welle).
A6 und H2 hängen an nichts und eignen sich als Füllarbeit für eine parallele Sitzung.

```mermaid
flowchart LR
  B1[B1 Maßgesetze] --> B3[B2-B4 Auslegung Delta]
  E1[E1 Stückliste] --> B3
  F3[F3 Lage] --- B3
  A5[A5 Profile] --> B5[B5 Portale]
  A1[A1 Ausgleich] --> B5
  B3 --> B5
  G0[G0 Jacobi] --> G2[G2 Pfeile]
  G0 --> H4[H4 Fehlerbudget]
  B1 --> G1[G1 Warum]
  A5 --> C[C Baukasten]
  A1 --> C
  F4[F4 bewegte Hindernisse] --> D[D Linie]
  E1 --> E[E2-E6 Firmenpaket]
  B3 --> E
```

## 2. Was die Vorprüfung ergeben hat

Diese Befunde bestimmen den Entwurf. Sie sind am Code gelesen, die mit „gemessen“ am 22. Dezember 2026 gelaufen.

1. **Masse folgt der Länge nicht.** Beim 3-Arm-Delta sind Armmasse, Schwerpunkt, Trägheit, Biegesteifigkeit und auch der
   Arbeitsraum (`[workspace]`) eigene Zahlen. Wer nur `geometry.upper_arm_m` ändert, bekommt einen längeren Arm ohne
   Mehrgewicht und ohne mehr Reichweite. Ein Optimierer davor würde Unsinn liefern. Deshalb kommt B1 zuerst.
2. **Kein Kandidat darf vorab wegen des starren Modells ausscheiden.** Einen solchen Vorfilter gab es bis 14. November; er
   verwarf am EXCT-30 32 von 84 Motoren, die in der Simulation bestehen (Benutzerhandbuch, Motorsuche). Das
   starre Modell darf nur sortieren.
3. **Ein Kandidat kostet rund 0,12 s** (gemessen: 28 Kandidaten am `delta-d3` in 3,4 s auf dem 9800X3D). Das setzt das
   Budget der Geometriesuche.
4. **Takte wiederholen sich genau genug zum Lernen.** Gemessen am `delta-d3` und `single-axis`: die Sollwerte sind von
   Takt zu Takt gleich, der Schleppfehler ändert sich um höchstens 0,16 µm und nie um mehr als 0,05 % seines Spitzenwerts.
5. **Der allgemeine Kraft-Haken taugt nicht für einen Gewichtsausgleich.** `disturb::Loads` bucht seine Arbeit als Fehler,
   und weder Vorsteuerung noch Haltemoment (`equilibrium`) sehen ihn. Der Ausgleich gehört in die Maschinengleichung.
6. **Das Format der Maschinendateien ist für einen Editor vorbereitet.** `NODES` (`sim-netlist/src/netlist.rs:64`)
   beschreibt alle 21 Knotenarten samt Feldern; jeder Knoten hat schon `pos = [x, y]` für eine Zeichenfläche. Arme fehlen.
7. **Es gibt keine Simulation mit zwei Maschinen,** aber `Sim` ist `Send`, hat `snapshot`/`restore`, und
   `Sim.obstacles` ist öffentlich. Der Zähler der Bandteile steckt privat in `Conveyor` und lässt sich nicht teilen.
8. **Doku-Fehler:** `examples/pick-place-task.toml` und beide Benutzerhandbücher nennen `cycle.timing`. Diesen Schlüssel gibt es nicht
   (gemessen: `task-set error-config-missing`); richtig ist `profile.cycle_timing`, damit läuft das Beispiel.

### Versuche vor dem Bau (Welle 0)

| Versuch | Frage | Entscheidet |
| --- | --- | --- |
| S1 | Reicht für den Ausgleich eine Stelle in `JointMachine` nach `Mechanism::dynamics`, oder braucht jeder Mechanismus eigenen Code? | Schnitte von A1 |
| S2 | Wie groß ist der Fehler, wenn schwappende Flüssigkeit nur mitschwingt, aber nicht zurückwirkt? | Ob A3 Stufe 2 nötig ist |
| S3 | Was kosten vier `Sim` im Gleichschritt (1 ms) mit Austausch der Körper? | Ob D3 in Echtzeit in die App darf |
| S4 | Welche Teile einer Maschinendatei kann ein Arm-Knoten neben sich haben? | Zuschnitt von C3 |

**Ergebnisse vom 22. Dezember 2026:**

- **S1:** Eine Stelle reicht für alle Gelenkmaschinen (`chain.rs`: drei Aufrufe von `Mechanism::dynamics` und einer von `potential`).
  T-Portal, Einzelachse, Wafer-Handler, die Deltas und die Maschinendateien (`ConfigMachine`) brauchen eigenen Code.
- **S2:** Stufe 2 von A3 ist nicht nötig. Die Rückwirkung ändert die Bewegung um höchstens 1 %, solange der Servo auf 10 Hz oder mehr
  regelt (bei 5 Hz bis 3,9 %, Frequenz −2,1 %; Zweimassenrechnung).
- **S3:** Vier `delta-d3` gleichzeitig schaffen 12 s Maschinenzeit in 4,6 s, also 2,6-fache Echtzeit. Der Austausch im Gleichschritt
  ist darin nicht gemessen.
- **S4:** Gestänge und Scheren stehen in einer Maschinendatei allein als eigene Maschine. Der Arm-Knoten macht es ebenso.

**Stand:** Alle Wellen sind gebaut ([PROGRESS.md](PROGRESS.md)). Abweichung in Welle 3: Das SCARA im Programm hat keine Größengesetze,
weil seine Längen in der URDF stehen; das aus Gelenkknoten (`machines/scara.toml`) hat sie seit Welle 4.

**Abweichungen in Welle 6:** F2 liest DXF selbst statt über die Kiste `dxf`; der Rahmen des Werkstücks steht in `[program]`. Die Projektdatei
heißt `project.toml`, mit englischen Schlüsseln wie alle anderen. Die Verwaltungsschale folgt den Vorlagen 4.0, 2.0, 1.1 und 1.1 der IDTA, nicht
den im Plan genannten älteren; in der App gibt es sie nicht.

**Abweichungen in Welle 7:** A2: Das Pressen ist eine Tabelle `press` an einem gewöhnlichen Segment, dazu kam die Prüfung `press-margin`. A3:
Über einem Zehntel der Breite fällt die Prüfung durch, statt „nicht beurteilbar“ zu sagen; Quelle ist die Neufassung von NASA SP-106 durch
Dodge. H2: nur die Mechanik; Verstärkungen und Takte der Regler stehen als Zahlen daneben. H3: J ist eine Matrix über alle Achsen, und wird ein
Takt schlechter, lernt es tiefer weiter. H4: Steifigkeiten haben keinen Schalter; ihr Balken kommt aus dem Lauf mit doppelter Steifigkeit.

**Abweichungen in Welle 1:** Die Armdämpfungen gehen mit L^0,5 und L^−1,5 (gleiches Dämpfungsmaß bei fester Ellbogenmasse), nicht mit L
und 1/L. Die Knickprüfung der Unterarme ist nicht gebaut: In jeder erlaubten Größe bleibt mindestens die 2,5-fache Reserve. F1 hat
die Pause als Zahlenfeld statt eines ziehbaren Rands. Was gebaut ist, steht in [PROGRESS.md](PROGRESS.md).

## 3. Regeln für alle Pakete

Aus `CONTRIBUTING.md`, hier nur, was jedes Paket konkret trifft:

- Jede neue Physik bekommt eine Handrechnung als Test; der Test muss ohne die Änderung rot gewesen sein.
- Jeder Effekt hat einen Schalter `effects.<name>` und ist **aus**, solange kein Paket ausdrücklich anderes sagt. So
  verschiebt sich keine ausgelieferte Zahl.
- Alle Texte in `en.ftl` und `de.ftl`; jede neue Prüfung braucht zusätzlich den Satz `simple-check-<name>` für den einfachen
  Modus.
- Kein Maschinenname in `sim-components`. Maschineneigenes geht über `Machine`, `Mechanism` oder `MachineEntry`; neue
  Methoden müssen die Hüllen `Based` und `Pneumatic` weiterreichen.
- Schätzwerte tragen `[estimate]` und Grenzen in `[bounds]`.
- Neue Signale sind fest vorhanden, nicht vom Schalter abhängig (FMU und OPC UA vertragen keine wechselnde Liste). Neue
  Zustände erhöhen das FMU-Zustandsformat (heute 9).
- Neue Rechnungen laufen über `on_all_cores` und `with_progress`; damit funktionieren Fortschritt und Abbruch von selbst.
- Neue Funktion zuerst in `sim-components` und `sim-cli`, dann App, Python und MCP.

---

## A. Physik

### A1. Gewichtsausgleich (M)

**Ziel.** Gegengewicht, Gasfeder oder mechanische Feder an einer senkrechten Achse oder einem Armgelenk. Man sieht
sofort: kleinerer Motor beim Halten, aber beim Gegengewicht mehr träge Masse.

**Bau.**
- Neues Modul `sim-components/src/balance.rs`, Tabelle `[[balancer]]` mit `kind`, `axis`, Schalter `effects.balancer`.
  - `counterweight`: Masse m_c, Übersetzung i. Kraft m_c g i, träge Masse m_c i², Seilsteifigkeit optional später.
  - `gas_spring`: F1, Progression x = F2/F1, Hub, Reibung, Temperaturbeiwert (Hersteller nennen 0,30 bis 0,35 % je K).
  - `spring`: Steifigkeit und Vorspannung.
- Kraft, Zusatzträgheit und potenzielle Energie gehen in die Bewegungsgleichung, damit Ruhelage, Vorsteuerung,
  Zeitoptimum und Energiebilanz sie sehen. Stellen: `machine-t-gantry` (Z), `machine-single-axis` (geneigt), `JointMachine`
  bei `Mechanism::dynamics`/`potential` (`chain.rs:457`), `ConfigMachine::gravity`/`potential` als neuer Knoten `balancer`.
- Der Regler kennt den Ausgleich (er ist konstruiert, kein Fehler). Reibung der Gasfeder ist ein Verlust mit eigener Zeile.
- Prüfungen: `balancer-stroke` (Hub reicht), `balancer-rope` (Seil bleibt gespannt: Aufwärtsbeschleunigung der Last unter g/i, denn dabei fällt das Gegengewicht),
  `brake-holds-alone` (die Haltebremse hält auch, wenn der Ausgleich ausfällt).
- Fehlerart `balancer/lost` und `balancer/weak`; beide stehen im Fehlerkatalog als nicht gebaut.

**Prüfwerte von Hand.** 10 kg Last, 8 kg Gegengewicht, 1:1, 5 m/s² aufwärts: 2 · 9,80665 + 18 · 5 = **109,6 N** statt
148,1 N; beim Halten 19,6 N statt 98,1 N. Gasfeder 80 N, Progression 1,3 linear, 0,2 m: 18,4 J. Dazu die vorhandene
Prüfreihe: `static_hold`, `energy_conservation`, `loss_budget`, `weight_is_at_the_first_moment`.

**Schnitte.** (1) Gegengewicht auf Einzelachse und T-Portal. (2) Gasfeder und Feder. (3) Arme und Maschinendateien.
(4) Prüfungen, Fehler, App.

### A2. Kraftregelung (L)

**Ziel.** „Fahre abwärts, bis 500 N anliegen, halte 0,3 s“ für Fügen, Pressen, Andrücken.

**Bau in zwei Stufen, weil die erste schon den Großteil der Praxis abdeckt:**
1. **Fahren auf Festanschlag.** Segmentfeld `torque_limit` und `until = "contact"`: die Achse fährt mit begrenztem Moment,
   bis Schleppfehler und Stillstand den Anschlag melden. Braucht nur eine Momentgrenze je Segment in `velocity_loop` und eine
   Weiterschaltbedingung neben dem vorhandenen `wait`.
2. **Geregelte Kraft.** Segmentart `press` mit `force_n`, `approach_m_s`, `max_travel_m`, `hold_s`. Ein äußerer Regler
   macht aus dem Kraftfehler eine Geschwindigkeit, der Geschwindigkeitsregler bleibt. Vorbild ist der Tänzerregler des Wicklers
   (Begrenzung, Nachführen bei abgeschaltetem Antrieb), er wohnt aber in `control.rs`, nicht in der Maschine.

- Werkstück: `[contact]` mit Lage, Steifigkeit, Dämpfung, optional Kraft-Weg-Kennlinie wie bei der Kniehebelpresse.
- Kraftquelle wählbar: `sensor` (mit Verzug und Rauschen) oder `current` (aus dem Motorstrom, mit dem Fehler durch Reibung).
  Der Unterschied ist genau das, was Anwender sehen müssen.
- Neues festes Signal `contact.force`; heute gibt es nur das Feld `Sim.contact_force`.
- Prüfungen: `press-force` (Toleranz), `press-overshoot`, `press-travel`.
- Übergang Position zu Kraft ohne Sprung: der Integrator wird mit der Geschwindigkeit des Augenblicks geladen.

**Prüfwerte von Hand.** Mit v = K_f (F_soll − F) und F = k x ist der Kreis erster Ordnung, T = 1/(K_f k). K_f = 2e-5 m/(N s) und
k = 1e6 N/m: Durchtritt 20 rad/s, T = 50 ms; 4 ms Totzeit lassen 85,4° Phasenrand. Ein zehnmal härteres
Werkstück macht den Kreis zehnmal schneller: die Verstärkung wird gegen die härteste Angabe in `[bounds]` geprüft.

**Grenze.** Kraft entlang einer Achse. Kraft in beliebiger Richtung am Werkzeug und Nachgiebigkeitsregelung am Arm kommen erst bei
Bedarf.

### A3. Schwappende Flüssigkeit (M)

**Ziel.** Offener Becher oder Schale im Greifer: Wie schnell darf ich fahren, ohne zu verschütten?

**Bau.**
- `[payload.liquid]`: Form `cylinder` oder `box`, Maße, Füllhöhe, Dichte, freier Rand, Dämpfungsgrad `[estimate]`.
- Ersatzmodell: feste Masse plus ein Pendel für die erste Schwingform je Richtung.
  - Zylinder: ω² = (g ξ/R) tanh(ξ h/R), ξ = 1,8412; Anteil m₁/m = 2 tanh(ξ h/R) / [(ξ h/R)(ξ² − 1)]
  - Kasten der Länge a: ω² = (g π/a) tanh(π h/a); m₁/m = 8 tanh(π h/a) / (π³ h/a)
  - g wird um die senkrechte Beschleunigung des Greifers ergänzt.
- **Stufe 1, für jede Maschine:** das Pendel läuft mit der simulierten Werkzeugbewegung mit, wirkt aber nicht zurück. Ergebnis ist die
  Wellenhöhe am Rand, Prüfung `liquid-spill` gegen den freien Rand, und die Frequenz geht als zusätzliche Schwingform an den
  Eingangsformer (`profile.shaper_modes`).
- **Stufe 2, nur wenn S2 es verlangt:** Rückwirkung. Am Arm mit den vorhandenen Pendelgelenken (`swing_bodies`,
  `arm.rs:785`), an den übrigen über zusätzliche Zustände.

**Prüfwerte von Hand.** Becher R = 50 mm, h = 100 mm, Wasser 0,785 kg: **3,02 Hz**, Anteil 22,7 %, Pendellänge 27,2 mm.
Schale 200 mm lang, 100 mm hoch gefüllt: 1,89 Hz, Anteil 47,3 %. Bei dauernd 2 m/s² steigt die Welle im Becher auf R a/g = 10,2 mm,
davon erste Form 83,7 %. Kontrolle der Formeln: im flachen Grenzfall muss Σ 2/(ξₙ² − 1) = 1 sein (60 Formen: 0,997).

**Grenze.** Lineare Theorie, kleine Wellen. Bis zu welcher Wellenhöhe sie gilt, wird vor dem Bau aus NASA SP-106 übernommen;
darüber sagt das Programm „nicht beurteilbar“ statt einer Zahl. Deckel, Schaum und Spritzen gibt es nicht.

### A4. Kippende und rutschende Produkte (S)

**Bau.** `[payload.product]` mit Standfläche, Schwerpunkthöhe, Reibwert und `support = "stands" | "suction"`.
- Stehend: Kippen, wenn a_quer · h_s > (g + a_z) · b/2; Rutschen, wenn a_quer > μ (g + a_z). Prüfungen `product-tip`,
  `product-slip`. Die Werkzeugbeschleunigung liegt in der Auswertung schon vor (`held_accelerations`), der Drehanteil
  bei drehender Hand kommt dazu.
- Am Sauger: `gripper::demand` kennt heute nur Masse und Beschleunigung. Es bekommt das Moment aus der Schwerpunkthöhe
  und die Neigung des Werkzeugs.
- Der Optimierer hält beide Grenzen ein, weil er alle Prüfungen einhält.

**Prüfwerte von Hand.** Karton 60 mm tief, Schwerpunkt 150 mm hoch: kippt ab **1,96 m/s²**; mit μ = 0,3 rutscht er erst
ab 2,94 m/s², Kippen ist also maßgebend.

### A5. Gestell und Profile (L)

**Ziel.** Profile auswählen und mit auslegen, Durchbiegung und Schwingung des Gestells in allen Richtungen.

**Bau in drei Stufen.**
1. **Profilkatalog.** `catalog/<hersteller>/profiles.csv`: Masse je Meter, I_x, I_y, I_t, Widerstandsmomente, Fläche,
   Werkstoff, aus Herstellerunterlagen nach der vorhandenen Vorgehensweise. Achtung: die Achsbezeichnung ist je Hersteller
   verschieden, und leichte Ausführungen haben bei gleichem Außenmaß nur etwa die Hälfte der Steifigkeit (item 80x40: 101 gegen
   55 cm⁴). `parts.beam = "<Artikel>"` setzt EI und Masse des Trägers.
2. **Trägerprüfungen.** `beam-deflection`, `beam-stress`, `frame-first-mode` am T-Portal, dann in Maschinendateien
   (Durchbiegung fehlt dort). `beam.span_m` folgt künftig dem Hub, wie es der Kommentar der Konfiguration schon sagt.
3. **Gestell als Stabwerk.** `[[frame.node]]` und `[[frame.member]]`: ein kleines Balkenmodell (12 Freiheitsgrade je Stab)
   rechnet einmal beim Laden Steifigkeit und Masse am Maschinenfuß aus und gibt sie an die vorhandene
   nachgiebige Basis (`base.rs`, bis zu sechs Richtungen). So entsteht kein zweites Gestellmodell. Daraus kommen auch
   die Spannungen je Stab und das Gewicht für die Stückliste.

**Prüfwerte von Hand.** Träger aus der Portal-Konfiguration, 1,3 m, EI = 8,4e4 N m², 15 kg mittig: F L³/(48 EI) = **80 µm**,
Moment 47,8 N m. Stabwerk: Kragarm F L³/(3 EI), Rahmen nach Formelsammlung, erste Frequenz gegen `cantilever_first_frequency`.

**Grenze.** Schraubverbindungen gelten als starr; ihre Nachgiebigkeit ist als Beiwert `[estimate]` je Knoten vorgesehen und in den
Fehlerbändern sichtbar. Kein Ersatz für einen Festigkeitsnachweis.

### A6. Unabhängige Gegenrechnung für D4 und H4 (S bis M)

**Bau.** Je ein `reference/lagrange_reference.py` nach dem Muster des D3: SymPy, überzählige Koordinaten,
Lagrange-Multiplikatoren, 60 Zustände mit festem Startwert, Ergebnis als CSV; ein Rust-Test vergleicht `feedforward_torque_moving`
auf 1e-8 des größten Moments.
- **D4:** Arme, Plattform und zusätzlich die Teleskopwelle mit zwei Kardangelenken als eigene Körper. Geprüft wird
  vor allem, was die Kiste vereinfacht: Aufhebung der Ungleichförmigkeit und die ungleichmäßig drehende Welle, die heute in einer
  Trägheit zusammengefasst ist. Bleibt ein Unterschied, wird er beziffert und dokumentiert, nicht wegtoleriert.
- **H4:** vier Arme, zwei Plattenhälften, Zahnstangenverstärker. Zwei Hälften mit eigenen Koordinaten und
  Zwangsbedingungen, nicht die (x, y, z, h) der Kiste.

**Fertig, wenn** der Satz in README und `validation.md`, dass beide keine Gegenrechnung haben, gestrichen werden kann.

---

## B. Aufgabe rein, Maschine raus

**Ziel.** Last, Punkte, Takt und Bauraum eingeben; nach einigen Minuten stehen drei geprüfte Vorschläge nebeneinander.

### B1. Maßgesetze: Masse folgt der Länge (M)

`MachineEntry` bekommt ein optionales Feld `design` mit zwei Teilen:
- `design.toml` der Maschinenkiste: die veränderlichen Maße mit unterer und oberer Grenze, Einheit und Übersetzungsschlüssel.
  `[bounds]` taugt dafür nicht, das sind Toleranzen (Oberarm 0,38 bis 0,42 m).
- `resize(cfg, maße)`: ändert die Maße **und** alles, was daran hängt.

**Entwurfsentscheidung: Verhältnisse statt neuer Schlüssel.** Jeder abhängige Wert wird mit dem Verhältnis neu zu alt
multipliziert. Unveränderte Maße lassen die Konfiguration damit Bit für Bit gleich, und keine ausgelieferte Zahl verschiebt sich.
(Die Zahlen der Tabelle sind die vom 22. Dezember 2026; seit dem 24. Dezember ist der Arm ein Rohr mit Naben, `[design]` der
Konfiguration trennt beide Anteile.)

| Wert am 3-Arm-Delta | Gesetz mit λ = L′/L | 0,4 m → 0,5 m |
| --- | --- | --- |
| `mass.upper_arm_kg`, `upper_arm_cg_m` | λ | 0,9 → 1,125 kg |
| `mass.upper_arm_inertia_kgm2` | λ³ | 0,048 → 0,0938 kg m² |
| `upper_arm.bending_stiffness_nm_rad` | 1/λ | 65 000 → 52 000 N m/rad |
| `upper_arm.lateral_stiffness_n_m` | 1/λ³ | 400 000 → 204 800 N/m |
| Dämpfungen dazu (gleicher Dämpfungsgrad, feste Ellbogenmasse) | λ^0,5 und λ^−1,5 | 5 → 5,59 und 15 → 10,73 |
| `mass.forearm_pair_kg` | nur der Rohranteil (0,3 von 0,5 kg) mit λ | |
| `mass.platform_kg` | fester Anteil plus Plattenanteil mit r² `[estimate]` | |
| `[workspace]`, `start.pose`, Zyklusziele | aus der Aufgabe, nicht skaliert | |
| `[bounds]` der geänderten Werte | mit demselben Faktor | |
| Reglerverstärkung | `retuned` (`catalog.rs:2329`) gegen den Stand vor der Maßänderung | |
| `profile.shaper_frequency_hz` | neu aus `resonance_hz` | |

Zweite Größe je Rohr ist der Durchmesser (Masse ∝ Querschnitt, Steifigkeit ∝ I). Dazu eine Knickprüfung der Stäbe
`rod-buckling`, die es heute nur beim Hexapod mit Kurbeln gibt (`machine-hexapod-rotary/src/lib.rs:704`).

**Test.** Jede Zeile der Tabelle von Hand; ein Test je Maschine, dass jeder Schlüssel in `[mass]`, `[geometry]` und den
Steifigkeitstabellen entweder ein Gesetz hat oder ausdrücklich als „hängt nicht an den Maßen“ gelistet ist. So kann kein neuer
Schlüssel still vergessen werden.

### B2. Aufgabe und Bauraum (S)

`Task` (`search.rs:675`) bekommt:
- `[space]`: Kasten, in den die ganze Maschine passen muss, und verbotene Kästen (werden zu `obstacles`).
- `mount`: Lage und Drehung des Maschinenursprungs, fest oder `"free"` innerhalb des Bauraums.
- `accuracy_m`, `life_h`, `max_power_w` als Anforderungen; sie werden zu den vorhandenen Prüfgrenzen.

Der Platzbedarf wird aus dem gezeichneten Aufbau über den Zyklus gerechnet (`Scene`-Teile, `collision_bodies`,
`collision_capsules`): eine Funktion für alle Maschinen, Prüfung `fits-space`. Den Platzbedarf gibt es heute nirgends.

### B3. Die Suche (L)

| Stufe | Was | Kosten | Darf verwerfen? |
| --- | --- | --- | --- |
| 1 Kinematik | 2000 Maßsätze als Latin Hypercube; alle Punkte erreichbar, Kondition, Bauraum | Millisekunden je Satz | Ja, das ist Geometrie und exakt |
| 2 Starres Modell | Momente und Drehzahlen entlang des Zyklus (`rigid_motor_torque`), grobe Energie | Millisekunden | **Nein, nur sortieren** (Befund 2) |
| 3 Simulation | Die besten 60 Sätze, je 28 Motorkombinationen über `catalog::search` | rund 3,4 s je Satz | Ja, alle Prüfungen |
| 4 Verfeinern | Mustersuche um die drei besten, je 20 Sätze | rund 3,4 s je Satz | Ja |
| 5 Absichern | Endauswahl mit Fehlerbändern | wie `--robust` | Zeigt es an |

Stufe 3 und 4 zusammen sind 120 Maßsätze, also **rund sieben Minuten je Kinematik** auf diesem PC (hochgerechnet aus der
Messung, nicht gelaufen). Zwischenergebnisse erscheinen sofort, Abbruch behält das Beste bis dahin. Zufall mit festem Startwert:
gleiche Aufgabe, gleiches Ergebnis.

Damit Stufe 2 nichts verdeckt, kommen in Stufe 3 zu den 50 besten immer 10 zufällige aus dem Rest. Gewinnt einer davon, war
die Sortierung schlecht; das wird gemeldet.

**Wichtig.** Aus dem Ziel „Takt 1,5 s“ wird heute nur die Spalte `meets`, es lenkt die Suche nicht. Künftig ist der Takt eine Bedingung:
wer ihn verfehlt, ist kein Vorschlag, sondern steht unter „knapp daneben“.

### B4. Drei Vorschläge (M)

- **Billigster:** Preis aus der eigenen Preisliste. Fehlt ein Preis, heißt die Spalte ehrlich **„leichtester“**, denn das Gewicht ist
  nur ein Ersatz. Arme, Gestell und Antriebe müssen mitzählen; heute zählen nur Motor, Getriebe und Katalogachse.
- **Schnellster:** kürzester Takt, der alle Prüfungen besteht.
- **Sparsamster:** kleinste Energie je Takt beim geforderten Takt.
- Sind zwei Vorschläge gleich, wird das gesagt statt ein künstlicher Unterschied gezeigt. Dazu die ganze Pareto-Front als Diagramm.
- Je Vorschlag: 3D-Bild, Maße, Teileliste, engste Prüfung, was den Takt begrenzt (G1), „Als Maschine öffnen“.
- Oberfläche: im einfachen Modus eine Startkarte „Ich habe eine Aufgabe“; im Expertenmodus ein Reiter. CLI: `sim-cli design
  AUFGABE.toml`, dazu Python und MCP.

### B5. Weitere Maschinen (je S bis M)

Nach dem Delta: Einzelachse und T-Portal (brauchen A5 für den Träger), Lineardelta, XYZ-Portal, SCARA, H4 und D4. Roboterarme zuletzt, weil
man sie meist kauft und nicht baut; dort zählt nur der Aufstellort.

**Tests für B.** (1) Einzelachse, Riemenscheibe: die Suche muss den klassischen Bestwert r = √(J/m) treffen. (2) Delta mit
zwei freien Maßen: Vergleich gegen ein volles Raster, höchstens 2 % schlechter. (3) Aufgabe, die eine ausgelieferte Maschine exakt löst: das
Ergebnis darf nicht schlechter sein als diese. (4) Unlösbare Aufgabe: klare Aussage, welche Bedingung scheitert.

---

## C. Maschinen-Baukasten

**Ziel.** Achsen, Gelenke und Motoren zusammenstecken und sofort fahren lassen, ohne Textdatei.

Die Oberfläche wird **aus `NODES` erzeugt**, nicht von Hand je Bauteil gebaut. Ein neuer Knoten (Ausgleich aus A1, Gestell aus A5)
erscheint dann von selbst im Editor.

| Schnitt | Inhalt | Größe |
| --- | --- | --- |
| C1 | **Mehr Vorlagen.** Der Dialog „Neue Maschine“ bekommt alle 17 Dateien aus `machines/`; die Maßfelder kommen aus `design.toml` (B1) statt aus Rust-Listen | S |
| C2 | **Schaltplan-Ansicht.** Knoten als Kästen auf der Fläche (`pos` gibt es schon), Verbindungen als Linien, Eigenschaften rechts mit Katalogauswahl. Jede Änderung läuft durch `Netlist::parse`; Fehler stehen am Knoten (`line_of` liefert die Stelle) | L |
| C3 | **Arm-Knoten.** `[[machine.joint]]`: drehend oder schiebend, Länge, Masse, Antrieb. Daraus entsteht dieselbe Kette wie aus URDF (`Chain`), auch als Import aus einer URDF-Datei | L |
| C4 | **Bauen in 3D.** Bauteil anklicken, „Achse anbauen“, mit Anfassern ziehen; Einrasten an Enden und Flanschen. Schreibt dieselbe Datei | L |
| C5 | Bauteil-Baugruppen speichern („meine Z-Achse mit Bremse“) und wieder einsetzen | S |

- Der Text bleibt die Wahrheit: Editor, Datei und Kommentare bleiben im Gleichlauf (`toml_edit`), Rückgängig nutzt die vorhandenen
  Konfigurationsstände.
- Bei halbfertigen Maschinen läuft die letzte gültige weiter, der Editor zeigt, was noch fehlt („Achse Z hat keinen Motor“).
- **Grenze, die bleibt:** ein Gestänge oder eine Schere steht heute allein in der Datei. „Delta auf fahrendem Portal“ geht also nicht; der Editor bietet es
  gar nicht erst an. Das Mischen zweier Rechenmodelle wäre ein eigenes L-Paket und wird erst nach C4 entschieden.

**Tests.** Jede der 17 Dateien: öffnen, unverändert schreiben, bytegleich. Das T-Portal im Editor nachgebaut (über die Aktionen, ohne Fenster)
ergibt dieselben Prüfwerte wie `machines/t-gantry.toml`. SCARA aus Gelenkknoten gegen die SCARA aus URDF auf 1e-9.

---

## D. Ganze Linie

**Ziel.** Teile kommen zufällig, mehrere Roboter arbeiten am selben Band; Ergebnis: Teile je Minute, verpasste Teile, Auslastung je Roboter.

Zwei Rechenwege, weil einer allein entweder zu langsam oder zu ungenau wäre:

| Schnitt | Inhalt | Größe |
| --- | --- | --- |
| D1 | **Teilequelle.** `PartSource` aus `Conveyor` herauslösen: Ankunft (fest, Muster, zufällig mit Mindestabstand), Querlage, Drehung, Sorte, Lagefehler der Kamera. Fester Startwert. Feste Muster ergeben exakt die heutigen Zahlen | M |
| D2 | **Schnelle Linie.** Ereignisgesteuert: Greifdauer je Ort aus einer Tabelle, die die volle Simulation einmal füllt. Stunden an Betrieb in Sekunden, viele Wiederholungen, Ergebnis mit Vertrauensbereich | M |
| D3 | **Volle Linie.** Mehrere `Sim` im Gleichschritt, eine gemeinsame Teileliste. Prüft Stichproben aus D2 und liefert Bild und Lasten | L |
| D4 | **Gemeinsamer Arbeitsraum.** Verriegelte Zonen (nur einer darf hinein, der andere wartet) und laufende Abstandsprüfung: die Körper des Nachbarn sind bewegte Hindernisse (F4) | M |
| D5 | **Auslegen.** Wie viele Roboter, welcher Abstand, welche Bandgeschwindigkeit für X Teile je Minute bei höchstens Y % Verlust | S |

- `linie.toml`: Bänder, Maschinen (Konfiguration und Aufstellort), Zonen, Verteilregel (`first`, `share`, `nearest`).
- Neue Kommandos: `sim-cli line`, in der App eine Linienansicht. Sind vier volle Simulationen nicht echtzeitfähig (S3), zeigt die App eine
  Aufzeichnung mit Fortschritt statt ruckelnder Livebilder.
- Annahmebedingung: die Greifdauern aus D2 dürfen von D3 höchstens 2 % abweichen, sonst wird die Tabelle feiner.

**Prüfwert von Hand.** Ein Roboter ohne Warteplatz, zufällige Ankunft, Auslastung ρ = 0,8: Verlust ρ/(1 + ρ) = **44,4 %**, egal wie die
Greifdauer verteilt ist (Erlang). Dazu: fester Abstand größer als die Taktzeit ergibt null Verlust; zwei gleiche Roboter mit doppeltem Strom bei festem Abstand
ebenso. Gleicher Startwert ergibt gleiche Zahlen auf jedem Rechner.

**Nicht dabei:** gemeinsamer Zwischenkreis mehrerer Maschinen, Puffer und Störzeiten ganzer Anlagen (das können Materialflusswerkzeuge).

---

## E. Firmenpaket

Alles liegt in Dateien auf dem Rechner der Firma. Kein Server, kein Konto, keine Datenbank; Versionsstände macht Git.

| Schnitt | Inhalt | Größe |
| --- | --- | --- |
| E1 | **Stückliste.** Eine Funktion `parts_list(cfg)` für Suche, Bericht und Export: Teil, Menge, Hersteller, Gewicht, Preis, Quelle. Die Mengen stecken heute nur in `Candidate.parts` (`catalog.rs:2178`). Neue Abschnitte im Bericht, CSV, App | S |
| E2 | **Eigene Kataloge.** `--catalog-extra ORDNER`: eigene Zeilen **über** den eingebauten; heute muss ein eigener Ordner alle Tabellen enthalten. Eigene Hersteller brauchen `TABLES` und `SUPPLIES` als Daten statt als Konstante. Dieselbe Prüfung wie im Prüfwerkzeug, Herkunft „eigen“ im Bericht. Preise mit Währung und Datum | M |
| E3 | **Projekt.** Ordner mit `projekt.toml`: Kunde, Anforderungen, Varianten (je eine Konfiguration), Status, Änderungsliste. `sim-cli project check` prüft jede Variante gegen jede Anforderung und gibt eine Tabelle; in der App ein Projektreiter mit Vergleich | M |
| E4 | **Angebot.** Baustein für den vorhandenen Bericht: Kopf mit Logo, Stückliste, Preise mit Aufschlag, Leistungsdaten, Annahmen. Fehlende Preise bleiben sichtbar offen; die Summe heißt dann „unvollständig“ | S |
| E5 | **CAD-Ausgabe.** STEP mit den gezeichneten Körpern (Quader, Zylinder) samt Namen und Lage, dazu GLB. Eigener kleiner STEP-Schreiber für diese zwei Körper, weil Nutzer des Installers kein Python haben | M |
| E6 | **Verwaltungsschale.** Eine `.aasx`-Datei mit technischen Daten (IDTA 02003), Simulationsmodell mit FMU (02005), Typenschild (02006) und Stückliste (02011) | M |

- **E5 prüfen:** erzeugte Datei mit `cadquery-ocp` (in der CI schon da) lesen, Volumen und Lage gegen die Szene. Es sind
  Hüllkörper für den Einbauraum, **keine Fertigungszeichnung**; das steht in Datei und Oberfläche.
- **E6 Bau:** `.aasx` ist ein Zip mit XML oder JSON; der eigene Zip-Schreiber ist da (`sim-fmi/src/lib.rs:543`), JSON über `serde_json`. Vorher
  müssen FMUs Autor, Version, Lizenz und Datum tragen, die fehlen heute. Die Kennungen (URL der Firma) gibt der Nutzer
  vor, nichts wird erfunden. Versionen beim Bau neu nachsehen: bekannt sind 02003 v2.0, 02005 v1.1, 02006 v3.0.1; bei 02011 ist nur v1.0 belegt.
  Abnahme mit einem unabhängigen Prüfwerkzeug der IDTA, nicht nur mit eigenen Tests.
- **Datenschutz:** Kundennamen, Preise und Projekte gehen nie in Fehlermeldungen, Teil-Links der Webseite oder Beispiele des öffentlichen Repos.

---

## F. Bahnen leichter machen

### F1. Ablauf als Zeitleiste (M)

- Unter der 3D-Ansicht ein Balken je Segment, Länge aus `CyclePlan`, wo der `None` liefert aus dem letzten Lauf.
- Bearbeiten: Ziel als Zahl, Pause durch Ziehen am Rand, Last ja/nein, Warten und Ventile, Reihenfolge durch Ziehen, Verdoppeln, Löschen. Heute
  gehen nur Ziele setzen, verschieben und löschen.
- Alles schreibt über `write_segments` (`model.rs:1875`), damit Rückgängig und Speichern ohne Zusatz funktionieren.
- Zeiger läuft mit; Klick auf einen Balken zeigt das Segment in 3D. Farbe nach dem, was begrenzt (G1).
- Greifen ohne Ablegen, Ablegen ohne Greifen und unerreichbare Ziele werden am Balken markiert, bevor der Zyklus startet.
- Der veraltete Satz „The cycle itself cannot be edited in the app“ im Handbuch wird ersetzt.

### F2. Bahn aus DXF oder CAD-Kante (M)

- **Zuerst der Werkstückrahmen:** Verschiebung und Drehung einer Bahn (`--frame`, `[path.frame]`). Den gibt es nicht; G54, `\WObj` und
  `$BASE` werden heute ohne Wirkung überlesen. Bis sie wirken, kommt sofort eine **Warnung**.
- DXF: LINE, ARC, CIRCLE, LWPOLYLINE mit Bögen, SPLINE; Einheit aus der Datei, sonst Nachfrage. Kanten werden zu Zügen
  verbunden (Toleranz einstellbar), Lücken gezeigt, Eilgänge dazwischen ergänzt. Kiste `dxf` (MIT) mit den üblichen Lizenz- und wasm-Prüfungen.
- CAD-Kante: das FreeCAD-Makro (`tools/cad/SimSizing.FCMacro`) bekommt „Kante als Bahn“. So braucht die App keinen CAD-Kern.
- Test: Quadrat mit gerundeten Ecken, Länge von Hand (4 (a − 2r) + 2πr), Bögen bleiben Bögen.

### F3. Beste Reihenfolge und beste Lage (M)

- **Reihenfolge:** Menge aus Greif- und Ablagepunkten, Zeit je Weg aus dem Profil. Bis 12 Punkte exakt (Held-Karp), darüber
  Tauschverfahren (2-opt, Or-opt) mit der Angabe, dass es kein bewiesenes Optimum ist. Paare Greifen/Ablegen bleiben zusammen.
- **Lage:** Aufgabe im Arbeitsraum verschieben und um z drehen; grobes Raster nach Zeit, die besten zehn simuliert. Ziel wählbar: Takt,
  Energie oder Reserve. Als Karte über dem Arbeitsraum gezeigt. Dieselbe Funktion dient B2 für den Aufstellort.
- Tests: acht Punkte gegen alle Reihenfolgen; beim symmetrischen Delta muss eine symmetrische Aufgabe in der Mitte landen.

### F4. Bewegte Hindernisse (L)

- `[[obstacles]]` bekommt `motion`: Wegpunkte mit Zeiten, Band mit Geschwindigkeit und Teilung, oder Körper einer anderen Maschine (D4).
- `check_path` bekommt die Zeiten mit; die liegen in `Sim::refuse_near` vor und werden dort verworfen.
- Kontakt rechnet mit der **Relativgeschwindigkeit**, heute zählt nur die eigene. Die Arbeit des Hindernisses bekommt eine eigene Zeile der Energiebilanz.
- Ausweichen in drei Schritten, der einfachste zuerst: (1) warten, bis frei ist, (2) um den überstrichenen Raum herum mit dem vorhandenen
  `route` (`route.rs:221`), (3) erst bei Bedarf Suche in Raum und Zeit.
- Feste Hindernisse liefern bitgleiche Ergebnisse wie heute.
- Test: Kasten quert mit 0,5 m/s, Eintritts- und Austrittszeit von Hand; Stoß mit gleicher Geschwindigkeit ergibt null Dämpfungskraft.

---

## G. Verständlicher machen

### G0. Jacobi-Matrix für alle (S)

`disturb::jacobian` (`disturb.rs:136`) ist schon allgemein, aber nur intern. Sie wird öffentlich, mit Zeilen getrennt nach Weg und
Drehung. Test gegen die vorhandenen maschineneigenen Matrizen und von Hand am Zweigelenkarm.

### G1. „Warum?“-Knopf (M)

Zwei Fragen, zwei Rechnungen:
1. **Was bremst?** Jeder Abschnitt des Takts bekommt einen Grund: Geschwindigkeits-, Beschleunigungs- oder Ruckgrenze, Motormoment, Pause, Greifer,
   Ausschwingen, Warten auf Teile. Die Anteile ergeben zusammen den ganzen Takt.
   „38 % Beschleunigungsgrenze X, 22 % Pausen, …“
2. **Was hilft am meisten?** Eine Hebelliste je Maschine (die Maße aus B1, Last, Grenzen, Pausen, Übersetzung, nächstgrößerer Motor).
   Jeder Hebel wird einzeln um einen sinnvollen Schritt geändert, neu simuliert und nach Gewinn sortiert: „Last −10 %: Takt −4 %, Reserve +9 %“.

- Baut auf `sensitivity` (`analysis/bands.rs`), aber über Hebel statt über Unsicherheiten, und mit den Maßgesetzen aus B1. Bei 15 Hebeln sind es rund 30
  Läufe, am Delta also wenige Sekunden.
- Scheitert eine Prüfung, dreht sich die Frage: „Was macht sie grün?“
- Antwort als Sätze plus „Übernehmen“ (rückgängig machbar). Steht im Expertenmodus, im einfachen Modus und im Bericht.
- Test: Zyklus mit bekannter Pause; die Anteile stimmen von Hand und summieren sich auf den Takt. Jeder Satz „hilft um x %“ wird durch Übernehmen nachgerechnet.
- Grenze: einzelne Hebel, keine Kombinationen. Für die gibt es Optimierer und B3; der Text sagt das.

### G2. Pfeile und Körper am Werkzeug (M)

- Geschwindigkeit, Kraft, Beschleunigung und Steifigkeit als durchscheinender Körper am Werkzeug, umschaltbar.
- **Vielflach statt Ellipse:** Motorgrenzen gelten je Motor, der wahre Bereich ist ein Vielflach. Die Ellipse würde Werte zeigen, die der Motor nicht
  kann. Sie bleibt als blasse Zusatzlinie für alle, die sie aus dem Lehrbuch kennen.
- Kraft: alle F mit |Jᵀ F + g| ≤ Motormoment. Steifigkeit: K = (J C Jᵀ)⁻¹ aus den Antriebssträngen (`trains`), Pose für Pose.
- Dazu zwei Zahlen in Worten: „hier 3,2-mal schneller in X als in Z“. Weg und Drehung werden nie vermischt.
- Nahe einer Singularität wird der Körper flach; genau das ist die Erklärung.
- Test: kartesisches Portal ergibt einen Quader mit den Achsgrenzen; Zweigelenkarm bei 90° von Hand; Vergleich mit `worst_acceleration`.

### G3. Geführte Lektionen (M)

- `lessons/*.toml`: Schritte mit Textschlüssel, Maschine, Einstellungen, Kamera, hervorgehobenem Bauteil und einer Bedingung für „geschafft“.
- Zehn Lektionen: Achse und Motor · Übersetzung · Trägheitsverhältnis · Riemen schwingt · Ruck und Eingangsformer · Vorsteuerung · Singularität ·
  Warum ein Delta schnell ist · Getriebespiel · Warum der Motor warm wird.
- Jede unter fünf Minuten, abbrechbar, startet aus dem einfachen Modus; die Maschine danach ist wieder die alte.
- **Jede Behauptung ist ein Test:** sagt die Lektion „jetzt schwingt es doppelt so lange“, prüft ein Lauf ohne Fenster genau das. So veralten Lektionen nicht still.

---

## H. Für Experten

### H1. Formeln mit aktuellen Zahlen (M)

- Jede Prüfung liefert neben Wert und Grenze ihre Glieder: Name, Zahl, Einheit, Herkunft. Anzeige: `M_eff = √(Σ M² Δt / T) = √(0,0887 / 2,202) =
  0,201 N m`, darunter Link in die Modellreferenz.
- App (aufklappen), `sim-cli verdicts --explain`, Bericht, Python.
- 58 Prüfungen; zuerst die 15 häufigsten, der Rest sagt „noch ohne Formel“.
- Test: die Formel, aus den Gliedern neu ausgerechnet, ergibt den Prüfwert. Damit können Anzeige und Rechnung nicht auseinanderlaufen.

### H2. Lineares Modell für MATLAB und Python (M)

- `linearised` (`shapes.rs:28`) liefert schon A. Es fehlen B (nach den Motormomenten), C und D (Motorlage, Drehzahl, Werkzeug) und die Namen der
  Zustände.
- `sim-cli linearise MASCHINE --pose … --out modell.m` schreibt ein lesbares MATLAB-Skript mit `ss(A,B,C,D)`; Python bekommt `linearise()` mit
  NumPy-Feldern und Namen.
- Reibung hat am Stillstand eine eigene Steifigkeit (Borsten). Der Nutzer wählt „haftend“ oder „ohne Reibung“, die Ausgabe nennt es im Kopf.
- Erst nur die Mechanik. Der geschlossene Regelkreis ist abgetastet und verzögert; er kommt als zweiter Schnitt mit Reglerparametern als Struktur.
- Tests: Zweimassenschwinger gegen die Übertragungsfunktion von Hand; Frequenzgang des Modells gegen `sim-cli sweep` bei kleiner Amplitude.

### H3. Lernende Regelung (M)

- Nach jedem Takt wird der Fehlerverlauf mit einem Filter in eine Korrektur für den nächsten umgerechnet: u₊ = Q (u + L e). Q ist ein
  phasenfreier Tiefpass, L die Umkehrung des gemessenen Kreises.
- Der Eingriff ist da: `Controller::setpoint_offset` (`control.rs:319`), je Werkzeugachse und bisher nur für Messungen benutzt.
- **Ehrlich bei der Quelle des Fehlers:** `encoder` (jede Maschine), `scale` (lastseitiges Messsystem) oder `tool` (Ideal, nur zum Vergleich). Aus dem Geber
  am Motor lernt man die Riemendehnung nicht weg; das Programm zeigt beide Fehler nebeneinander.
- Vor dem Start wird |Q (1 − L J)| < 1 über alle Frequenzen gemessen und gezeichnet; ist es verletzt, wird Q gesenkt oder abgelehnt.
- Gelernt wird nur bei wiederholtem Zyklus: nicht mit Zufallsteilen, Band ohne festen Takt oder zugeschaltetem Buszittern.
- Die Prüfungen laufen auf dem gelernten Takt; ein kleinerer Fehler darf kein überlastetes Getriebe verdecken.
- Untergrenze aus der Messung: Takt zu Takt bleiben 0,02 bis 0,2 µm, besser kann das Lernen nicht werden.
- Test: Kreis erster Ordnung, Abnahme je Takt gegen den Faktor von Hand; eine absichtlich zu große Verstärkung muss abgelehnt werden.

### H4. Fehlerbudget (M)

- `sim-cli accuracy` nennt heute die Summe, nicht die Verursacher. Neu: Balken je Ursache am Werkzeug in µm: Getriebespiel, Riemendehnung,
  Spindelsteigung, Wärme, Durchbiegung, Gestell, Geberauflösung, Reibung, Schleppfehler, Nachschwingen.
- Zwei Wege, gegeneinander geprüft: Rechnung über Nachgiebigkeit und Jacobi-Matrix; Lauf mit abgeschaltetem Effekt.
- Systematisches wird mit Vorzeichen addiert, Zufälliges quadratisch. Was übrig bleibt, steht als **„Rest und Wechselwirkung“** da und wird nicht verteilt.
- Neben jedem Balken der Hebel aus G1: „steiferer Riemen: −12 µm“.
- Test: Einzelachse, Spiel mal Radius und Kraft durch Riemensteifigkeit von Hand; Summe plus Rest gleich Gesamtfehler.

---

## 4. Was bewusst nicht gebaut wird

- **Weitere Kinematiken.** Die Liste ist breit genug; der Baukasten deckt Sonderfälle ab.
- **Eigener CAD-Kern, Fertigungszeichnungen, vollständige FEM.** Stabwerk und Hüllkörper reichen für die Auslegung.
- **Sicherheitsnachweise** (Performance Level, CE). Der Bericht liefert Zahlen, keine Bescheinigung.
- **Cloud, Konten, Bezahlfunktion.** Dateien und Git genügen.
- **Betriebsbegleitung an echter Maschine.** Sinnvoll, war in dieser Auswahl nicht dabei und braucht echte Messdaten.

## 5. Risiken

| Risiko | Gegenmittel |
| --- | --- |
| Die Suche findet Maschinen, die nur auf dem Papier gut sind, weil Werte geschätzt sind | Endauswahl mit Fehlerbändern; Bericht nennt jeden Schätzwert; nichts heißt „optimal“, sondern „bester gefundener“ |
| Neue Effekte verschieben ausgelieferte Zahlen | Schalter aus, bitgleiche Tests für den Altzustand |
| Testlaufzeit wächst über die 10 Minuten der CI | Neue Prüfungen an der kleinsten Maschine; Suchtests mit kleinem Raster; Lange nur mit Marke `full-tests` |
| `analysis.rs`, `control.rs` und `model.rs` sind schon sehr groß | Neue Teile als eigene Module (`balance.rs`, `design.rs`, `line.rs`, `why.rs`, `learn.rs`) |
| Mehrere Sitzungen ändern `control.rs` zugleich | A2, D1, F4 und H3 nie parallel |
| Editor (C) wird zum Fass ohne Boden | C1 und C2 sind für sich nützlich; nach C2 neu entscheiden |
| Absolute Zahlen bleiben ohne Messung unbelegt | Kein Codepaket löst das. Eine echte Achse messen, Anleitung in `docs/measurement-procedure.md` |

## 6. Entscheidungen, die Nico trifft

Ohne Antwort gilt die Vorgabe.

| Frage | Vorgabe |
| --- | --- |
| Womit beginnen? | Welle 0 und 1, dann das 3-Arm-Delta |
| Woher kommen Preise für „billigster“? | Eigene Liste des Nutzers; ohne sie heißt es „leichtester“ |
| Bleiben Firmenfunktionen offen im öffentlichen Repo? | Ja, Kundendaten bleiben lokal |
| Welche Profilhersteller zuerst? | item und Bosch Rexroth |
| Wie weit geht der Baukasten? | Bis C2, dann neu entscheiden |
| Kraftregelung vorziehen? | Nein, außer es gibt einen echten Pressen- oder Fügefall |

## 7. Quellen

Formeln und Normen sind vor dem Bau am Original nachzulesen; hier wurden zum Teil nur Zusammenfassungen gelesen.

- Schwappen: NASA SP-106, Kapitel Ersatzmodelle, <https://ntrs.nasa.gov/citations/19670006562> (Original noch nicht gelesen; Formeln
  aus Sekundärquellen, Grenzfall selbst nachgerechnet).
- Lernende Regelung, Konvergenzbedingung: <https://arxiv.org/pdf/1408.2490>.
- Gasfedern: <https://www.lesjoforsab.com/technology/gas-springs>.
- Profile: <https://www.item24.com/en-il/profile-8-80x40-natural-2604>.
- Verwaltungsschale: IDTA 02003
  <https://industrialdigitaltwin.org/wp-content/uploads/2025/03/IDTA-02003_Generic-Frame-for-Technical-Data.pdf>, 02005
  <https://industrialdigitaltwin.org/en/wp-content/uploads/sites/2/2026/03/IDTA-02005_Template_ProvisionOfSimulationModel.pdf>, 02006
  <https://industrialdigitaltwin.org/en/wp-content/uploads/sites/2/2025/10/IDTA-02006-3-0-1_Submodel_Digital-Nameplate.pdf>, 02011
  <https://industrialdigitaltwin.org/wp-content/uploads/2023/04/IDTA-02011-1-0_Submodel_HierarchicalStructuresEnablingBoM.pdf>.
- DXF-Kiste: <https://docs.rs/crate/dxf/0.6.1/source/README.md>.
- Lage der Aufgabe als Optimierung: <https://arxiv.org/abs/2504.19577v1>.
- Geometrie, Takt und Energie gemeinsam: <https://link.springer.com/article/10.1007/s00170-024-13496-w>.
