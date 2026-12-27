# Modellreferenz

Die Gleichungen, die der Simulator löst, aus dem Code und seinen Kommentaren entnommen. Jeder Abschnitt nennt die Quelldatei. Konfigurationsschlüssel stehen als `table.key`; ihre Einheiten stehen in der [Konfigurationsreferenz](../config-reference.md).

- [Aufbau eines Zeitschritts](#aufbau-eines-zeitschritts)
- [Integrator](#integrator)
- Bauteile: [Riemen](#riemenabschnitte), [Führungsreibung](#führungsreibung-lugre), [Motorwelle](#motorwelle-reibung-welligkeit-rastmoment), [Vorgleiten des Schlittens](#schlitten-vorgleiten), [Zahneingriff](#zahneingriff), [Getriebe](#getriebe), [Endanschläge](#endanschläge), [Antrieb und Motor](#antrieb-und-motor)
- Maschinen: [T-Portal](#t-portal), [Einzelachse](#einzelachse), [Delta-Picker D3](#delta-picker-d3), [Linear-Delta](#linear-delta), [Kniehebelpresse](#kniehebelpresse)
- Bewegung: [Steuerung](#bewegungssteuerung), [Profilgenerator](#profilgenerator), [Überschleifen](#überschleifen), [Bahnplaner](#bahnplaner), [Input Shaper](#input-shaper)
- [Größen der Analyse](#größen-der-analyse), [Prüfurteile](#prüfurteile), [weitere Analysen](#weitere-analysen), [Effektansichten](#effektansichten), [Anpassung](#anpassung)
- [Bekannte Abkürzungen](#bekannte-vereinfachungen), [weitere Vereinfachungen](#weitere-vereinfachungen)

Handrechnungen am T-Portal und an der Einzelachse, die eine Scheibe von 20 mm und einen Riemen von 5·10⁵ N und 0,1 kg/m nennen, nehmen die runden Werte der Tests (`HAND_VALUES` der beiden Crates), nicht die mitgelieferten Teile.

Schreibweise: x, z Werkzeugachsen; a, b Winkel der Riemenscheiben (hinter dem Getriebe); φ Winkel der Motorwelle; r Scheibenradius; i Übersetzung; T Riemenspannung; τ Moment; ω Drehzahl; g = 9,80665 m/s².

## Aufbau eines Zeitschritts

Quelle: [`sim.rs`](../../crates/sim-components/src/sim.rs), [`control.rs`](../../crates/sim-components/src/control.rs).

Ein Grundschritt `sim.dt_s` (62,5 µs):

1. Der Regler liest Winkel und Drehzahlen der Motoren aus dem Zustand am Anfang des Schritts und rechnet die Regelkreise, die an der Reihe sind:
   - Profilgenerator, alle `profile.cycle_s` (1 ms): neue Werkzeugsollwerte, Input Shaping, Rücktransformation, Feldbusverzögerung
   - Lageregler, alle `drive.position_cycle_s` (1 ms)
   - Drehzahlregler, alle `drive.velocity_cycle_s` (125 µs)
   - Stromregler, in jedem Grundschritt: die Spannung, die jede Wicklung über den Schritt bekommt
2. Der Maschine wird mitgeteilt, ob die Nutzlast angehängt ist, ob der Zyklus verweilt und ob die Antriebe abgeschaltet sind.
3. Die Mechanik und die Wicklungsströme werden zusammen über den Grundschritt integriert, mit konstant gehaltenen Spannungen (Halteglied nullter Ordnung, wie ein Umrichter seine Spannung über eine PWM-Periode hält); das Motormoment folgt dem Strom innerhalb des Schritts. Bei abgeschalteten Antrieben die Mechanik allein, ohne Moment aus dem Strom; ein Servorotor, der sich dreht, behält das Schleppmoment seiner Eisenverluste (`effects.iron_loss`), über den Schritt bei der Drehzahl des Schrittanfangs gehalten ([Eisenverluste](#ergänzungen-des-motormodells-vom-14-november-2026)).
4. Die Antriebe übernehmen das Ende des Schritts: Strom, elektrische Energie, Kupferverluste und Wellenarbeit; dann die Zwischenkreise (ein gemeinsamer nach allen Antrieben), die Abschaltung und die Erwärmung der Wicklung.
5. Die Maschine beendet den Schritt (`Machine::after_step`: Zahnsprünge, die Reibungsanker von Getrieben und Schlitten), und mit `effects.part_heating` erwärmen sich die Teile um die Verluste am Ende des Schritts.

Die Simulation sieht nie auf die Uhr. Dieselbe Konfiguration und dieselben Befehle geben bitgleiche Ergebnisse.

## Integrator

Quelle: [`integrate.rs`](../../crates/sim-core/src/integrate.rs).

Klassisches Runge-Kutta-Verfahren vierter Ordnung mit `sim.substeps` (4) Teilschritten je Grundschritt, der mechanische Schritt ist also 15,6 µs lang. Der Integrator behandelt den Zustand als einen Vektor und weiß nicht, welche Einträge Lagen sind. Die Simulation (`Sim::step` in [`sim.rs`](../../crates/sim-components/src/sim.rs)) übergibt ihm den Zustand der Maschine mit sieben angehängten Einträgen je Antrieb (`WINDING_STATES`) und einem weiteren für die Arbeit beim Anstoßen eines Hindernisses (`effects.crash`). Beim Servoantrieb sind die ersten vier der Wicklungsstrom und, von null am Anfang des Schritts an, die elektrische Energie ∫ u i dt, die Kupferverluste ∫ R i² dt und die Wellenarbeit ∫ τ ω dt; die anderen drei ruhen. Ein Schrittmotor und ein Asynchronmotor führen dort ihre Strangströme oder Flüsse. Maschine und Kern wissen nichts von den Wicklungen; der Antrieb gibt deren Ableitungen (`DriveParams::winding_rates`).

**Der eigene Anteil der Wicklung ist exakt** (seit dem 23. Dezember 2026). Der Strom eines Servomotors und jeder der beiden eines Schrittmotors stellt sich mit der Zeitkonstante L / R seiner Wicklung ein: i' = −λ i + n(t, x), λ = R / L, mit der über den Schritt gehaltenen Spannung und der Gegen-EMK und den Kopplungen in n. Die Teilschritte nehmen −λ i mit seinem integrierenden Faktor aus dem Runge-Kutta-Verfahren heraus (Verfahren von Lawson, `Rk4::step_relaxing`), bezogen auf den Wert, auf den sich der Strom mit seiner Ableitung am Anfang des Teilschritts einstellen würde. Mit k₁ bis k₄, den vollen Ableitungen der Stufen, E = e^{−λ h / 2} und F(t) = (1 − e^{−λ t}) / λ bleibt dem Verfahren nur, was sich innerhalb des Teilschritts ändert, mᵢ = kᵢ − k₁ + λ (iᵢ − i₁):

```text
i₂  = i + F(h/2) k₁
i₃  = i + F(h/2) k₁ + h/2 m₂
i₄  = i + F(h) k₁ + h E m₃
i⁺  = i + F(h) k₁ + h/6 (2 E (m₂ + m₃) + m₄)
```

Bei konstanter Drehzahl ist der Strom exakt, wie groß h λ auch ist, und in allem anderen behält das Verfahren die vierte Ordnung, auch bei den Energien ∫ u i dt, ∫ R i² dt und ∫ τ ω dt, die die einfachen Stufen mit denselben Strömen integrieren. Der Bezugspunkt ist wichtig: Um u / R herum, mit der dem Verfahren überlassenen Gegen-EMK, lag der Verlauf des Antriebs 1e-8 seiner Spitze neben der unabhängigen Referenz, das Hundertfache des Fehlers des einfachen Verfahrens (`the_drive_with_delays_filters_feedforward_and_limits_matches_the_python_reference`). Die Wicklung zwischen zwei halben Schritten des Rests exakt zu lösen (Aufspaltung nach Strang) behält nur die zweite Ordnung und lässt die Energien ebenso weit auseinanderlaufen: Der Test `the_relaxing_step_keeps_the_order_and_the_energy_a_splitting_loses` halbiert den Schritt eines Motors an einer Wicklung und findet, dass der Fehler mit dem einen mindestens auf ein 16tel und mit dem anderen auf ein 4tel fällt. Die vier Flüsse eines Asynchronmotors, die die Drehung des Koordinatensystems koppelt, bleiben im einfachen Verfahren.

Annahmen: Die Wicklungsspannungen werden über einen Grundschritt gehalten (Halteglied nullter Ordnung), wie es ein Umrichter täte; das Moment folgt dem Strom innerhalb des Schritts. Reibung, Spiel und schlaffer Riemen werden nicht als Ereignisse behandelt; über sie wird mit dem Schritt hinwegintegriert. Der Schrittweitentest (den Schritt zu halbieren ändert den Weg um weniger als 1 %) rechtfertigt das.

### Ganze Schritte, wo der Fehler sie zulässt

Seit dem 24. Dezember 2026 wird ein Grundschritt zuerst im Ganzen versucht, als ein Runge-Kutta-Schritt von 62,5 µs, und von seinem Anfang an in `sim.substeps` Teilschritten wiederholt, wo sein Fehler über `sim.step_tolerance` liegt (`Sim::advance_with_windings`). Der Fehler kostet nichts: Die zweite Stufe liefert auch den Schritt der Mittelpunktsregel, und beide unterscheiden sich um h/6 (k₁ − 4 k₂ + 2 k₃ + k₄), ein Glied mit h³ (`Rk4::error`), je Zustand als Anteil an der größten Größe, die dieser Zustand bisher hatte. Das überschätzt den eigenen Fehler des Schritts vierter Ordnung, der mit h⁵ geht. Bei einer Rate r, die für den Schritt zu schnell ist, wächst es mit (r h)³ und findet einen solchen Schritt, bevor der Lauf divergiert: Die Reibungsborsten der Führungen des Lineardeltas klingen mit einer Rate ab, die mit der Geschwindigkeit steigt, und überschreiten dort die Grenze 2,785 / h des Verfahrens (Test `a_step_too_long_for_the_friction_is_taken_again_finer`). Nach einem Schritt in Teilschritten wird der nächste wieder im Ganzen versucht, sobald sein Fehler, mit `substeps`³ hochgerechnet, unter der halben Toleranz liegt. Ein Schritt, in dem etwas berührt wird oder für den die Maschine feinere verlangt (ein Endanschlag, ein loses Teil, ein Schlitten auf einem ausgeschlagenen Bolzen), ist nie ein ganzer. Wie groß die Toleranz sein darf, ist Sache der Maschine: Die Energiebilanz muss an jeder ihrer Konfigurationen auf 0,1 % aufgehen, auch an denen ohne jede Dämpfung. Die meisten sind mit 3 · 10⁻³ ausgeliefert, der zweiarmige SCARA und der Palettierer mit 10⁻². Das T-Portal hat 10⁻³: Ohne Dämpfung verlor die Schwingung seiner Riemen bei 3 · 10⁻³ 0,23 % der Energie, bei 10⁻³ 0,003 %, so wenig wie mit festen Teilschritten.

Der Grundschritt bleibt, wie er ist, denn er ist der Takt des Stromreglers: Ein längerer wäre ein anderer Antrieb. An jeder mitgelieferten Maschine liegen die Effektivwerte der Momente, Ströme und Schleppfehler über eine Sekunde des Zyklus höchstens 0,5 % ihres Spitzenwerts neben denen bei der achtfachen Zahl fester Teilschritte (`whole_steps_give_the_figures_of_fine_ones`). Die Regel sieht nicht auf die Uhr, und was sie sich merkt (ob sie es versucht, die Größen der Zustände), gehört zu einem Schnappschuss; Läufe bleiben also bitgleich.

## Wie weit die Numerik eine Größe verfälscht haben kann

Quelle: [`numerics.rs`](../../crates/sim-components/src/numerics.rs). `sim-cli numerics MASCHINE`, `verdicts --numerics`, `report --numerics`; in der App das Kästchen „numerischer Fehler“ neben „Zyklus prüfen“; in Python `numerics(config)`.

Jede Größe eines Zyklus kommt aus einer endlichen Schrittweite. Die Untersuchung fährt den Zyklus fünfmal nebeneinander: wie konfiguriert (ganze Schritte, wo der Fehler sie zulässt); jeden Schritt in `sim.substeps`, in doppelt und in viermal so vielen Teilschritten; und wie konfiguriert, aber nur an jedem zweiten Grundschritt abgelesen. Daraus für jede Größe und jede Prüfung:

- **Die Ordnung.** Mit q₁, q₂, q₄ als Größe bei der Schrittweite, ihrer Hälfte und ihrem Viertel ist p = log₂((q₁ − q₂) / (q₂ − q₄)). Das Verfahren ist von vierter Ordnung: Liegt p zwischen 3 und 5,5, läuft die Größe zu, wie sie soll, und Richardsons Schätzung q₄ − (q₂ − q₄) / 15 ist, was eine unendlich feine Schrittweite gäbe.
- **Der Fehler** der Größe wie konfiguriert ist ihr Abstand von dieser Schätzung, dazu was die Schätzung offen lässt (ein Fünfzehntel der letzten Änderung) und der Ablesefehler. Ist die Ordnung eine andere, gilt Richardson nicht, und der Fehler ist das Doppelte dessen, was die Läufe auseinanderliegen. So ist es hinter Kontakten, Haftgleiten, Spiel und einer Spitze, die zu einem anderen Zeitpunkt springt, und die Spalte der Ordnung zeigt es (leer oder eine Zahl, die nicht 4 ist).
- **Mindestens ein Tausendstel des Werts**, außer jeder Lauf gab genau dasselbe. Die Geber der Antriebe zählen (`effects.encoder_resolution`): Eine andere Schrittweite verschiebt den Zeitpunkt eines Zählschritts, und ein Spitzenmoment, das an einem hängt, springt um dessen Wert, oder in fünf Läufen gerade nicht. Diese Streuung wird mit der Schrittweite nicht kleiner: An vier mitgelieferten Maschinen lagen Läufe mit 1- bis 33-mal so vielen Teilschritten um 10⁻⁸ bis 7 · 10⁻⁴ des Werts auseinander, 32 gegen 33 so weit wie alle anderen. An den mitgelieferten Maschinen, deren Integrationsfehler darunter liegt, zeigt deshalb keine Größe die Ordnung 4, an neun von ihnen auch nicht mit einem einzigen Teilschritt und idealen Sensoren: Richardsons Schätzung ist für eine Maschine da, deren Schrittweite für sie zu grob ist.
- **Der Ablesefehler** ist, was das Ablesen an halb so vielen Zeitpunkten ändert: Spitzen werden an jedem Grundschritt abgelesen (Riemenkräfte, Führungslasten und die Bahn jede Millisekunde), und Summen werden dort gebildet.

Eine Prüfung, deren Wert näher an ihrer Grenze liegt als dieser Fehler oder die in einem der feineren Läufe anders ausgeht, ist **unentschieden**: Sie zählt nicht als bestanden, `verdicts`, `numerics` und `report` enden mit Code 1, und der Bericht, die Zusammenfassung und die Hinweise (`within-numerical-error`) sagen es. Die Untersuchung läuft, wo sie verlangt wird, denn der feinste Lauf braucht viermal so lange wie die festen Teilschritte und diese etwa dreimal so lange wie die angepassten; ohne sie sagt jede Oberfläche „numerischer Fehler: nicht geprüft“.

Was sie nicht sieht: Der Grundschritt `sim.dt_s` ist der Stromreglertakt des Antriebs, und die Takte der Regler sind die des Antriebs, sie werden also nicht verfeinert; `thermal-warm-start` ist eine kleine Differenz von Temperaturen, und Läufe mit fünf- bis neunmal so vielen Teilschritten lagen bis zu 1,02 · 10⁻⁴ K daneben, wo die Untersuchung 1,0 · 10⁻⁴ K nannte (die Grenze ist 0,1 K); steckt in allen Läufen dasselbe falsche Modell, haben alle denselben Fehler; und ein Fehlerband ist etwas anderes (`--bands`): Es zeigt, was unsichere *Eingaben* bewirken, und ist bei fast jeder Prüfung viel breiter.

## Riemenabschnitte

Quelle: `Belt` in [`mech.rs`](../../crates/sim-components/src/mech.rs).

Ein *Abschnitt* ist der Riemen zwischen zwei Punkten, die ihn halten: einer angetriebenen Riemenscheibe oder einer Klemmung. Umlenkrollen dazwischen drehen frei, die Spannung ist also über den ganzen Abschnitt gleich. Ein Abschnitt hat eine geometrische Länge `geo` (durch die Lage gegeben) und enthält `mat` an ungedehntem Riemen (geändert durch die Scheiben, die Riemen hinein- oder herausfördern).

```text
e        = geo − mat                                   Dehnung
k        = EA / mat                                    Steifigkeit
T_el     = EA · e / mat                                elastische Spannung
T        = T_el + c_s · (d geo/dt − d mat/dt)          mit Dämpfung
tension  = max(0, T)                                   mit effects.belt_slack
```

**Varianten der Dämpfung.** `c_s` ist eines von:

| Schalter | c_s |
| --- | --- |
| `belt_damping` an, `belt_material_damping` aus | `belt.damping_n_s_m`, für jeden Abschnitt gleich, wie lang er auch ist |
| beide an | `belt.damping_time_s` · EA / mat: im Verhältnis zur Steifigkeit des Abschnitts, ein kurzer Abschnitt dämpft also mehr |
| `belt_damping` aus | 0 |

**Schlaffer Riemen.** Mit `effects.belt_slack` kann die Spannung nicht unter null fallen. Ist der Schalter aus, kann der Riemen drücken. Jede Maschine zählt die Sekunden, in denen irgendein Abschnitt eine Spannung von null oder weniger hat (Signal `belt.slack_time`). Das Überspringen der Zähne an einer Scheibe ist ein eigener Effekt ([Zahnsprung des Riemens](#zahnsprung-des-riemens)).

**Energieerhaltende Form.** Die Kraft, die an den Klemmungen und der Last zieht, ist `tension`. Die Kraft auf das Riemenmaterial, das eine Scheibe in den Abschnitt fördert, ist größer:

```text
material = tension + T_el · e / (2 · mat)  =  tension + T_el · strain / 2
V        = ½ · EA · e² / mat                           gespeicherte Energie
```

Gedehnter Riemen nimmt seine Dehnungsenergie mit, wenn er über eine Scheibe läuft, und `material` ist −∂V/∂mat. Die Scheiben werden mit `material` angetrieben, die Last mit `tension`. Der Faktor beträgt etwa 1,0003 und lässt das Modell die Energie genau erhalten. Ein schlaffer Abschnitt (e < 0) hat als Spannung und als Materialkraft beide Male max(0, T) und keine gespeicherte Energie.

**Vorspannung und Scheibenradius.** Ein Abschnitt der Länge `geo` bei Vorspannung T₀ enthält geo / (1 + T₀/EA) ungedehnten Riemen. Der Scheibenradius soll bei Vorspannung gelten, eine Scheibe fördert also je Radiant `r_mat = r / (1 + T₀/EA)` ungedehnten Riemen. Das macht die Kinematik eines gleichmäßig gespannten Riemens exakt.

**Zahnsteifigkeit** (`effects.belt_tooth_stiffness`). Die Zähne im Eingriff an einer angetriebenen Scheibe sind eine Feder `belt.tooth_mesh_stiffness_n_m` in Reihe mit dem Abschnitt. Modelliert ist sie als zusätzliche Riemenlänge EA / k_tooth, die zur geometrischen Länge einmal je angetriebener Scheibe hinzukommt, an der der Abschnitt endet. Dann ist k = EA / mat Riemen und Zähne in Reihe: 1/k = L/EA + 1/k_tooth.

**Riemenmasse** (`effects.belt_mass`). Als Trägheit auf den Scheiben zusammengefasst, nicht über den Riemen verteilt: siehe jede Maschine.

**Temperatur** (`effects.temperature`). EA wird mit `temperature.belt_stiffness_scale` multipliziert; mit `effects.thermal_feedback` auch mit dem Steifigkeitsfaktor des Riemens bei seiner Temperatur (`ThermalFeedback::belt_stiffness_factor`, siehe [thermische Rückwirkung](#thermische-rückwirkung)). Ein Produkt, das EA auf null oder darunter bringt, wird abgelehnt.

**In Ruhe.** Der ungedehnte Riemen je Abschnitt im Gleichgewicht wird durch Bisektion aus zwei Bedingungen gefunden: den Spannungsunterschieden, die die Last braucht, und der gesamten Riemenmenge, die fest ist.

Nicht modelliert: der Kontakt der Zähne über ihre Steifigkeit und den Sprung unten hinaus, Verschleiß, eine Riemenmasse, die sich mit der Last bewegt. Die Querschwingung der Trume wird nur als Frequenz angegeben ([unten](#querschwingung-der-riementrume)).

## Zahnsprung des Riemens

Quelle: `ToothJump` in [`mech.rs`](../../crates/sim-components/src/mech.rs); `effects.belt_tooth_jump`, als Vorgabe aus, nur im elastischen Modell (das starre hat keine Spannungen). Braucht `effects.belt_mass`: Was rutscht, ist die Masse des Riemens.

**Heraussteigen.** An einer angetriebenen Scheibe mit den Abschnitten a und b auf beiden Seiten (Spannungen T_a, T_b) steigen die Zähne aus den Lücken, wenn

```text
|T_a − T_b| > c · max(0, min(T_a, T_b))        c = k · z_m · p / r
```

Jeder der z_m Zähne im Eingriff (`ratings.belt_teeth_in_mesh`) wird vom radialen Zug der Spannung über eine Teilung, T · p / r, in seiner Lücke gehalten und von seinem Anteil an der Umfangskraft mal dem Tangens eines wirksamen Flankenwinkels herausgedrückt; k = 1 / diesen Tangens ist `belt.tooth_jump_factor` (eine Schätzung, 2,4, Grenzen 1,2 bis 4,8: Flanke, Reibung und Nachgeben des Zahns zusammen, nicht aus dem Zahnprofil hergeleitet). Über die Zähne summiert ist die Umfangskraft, die die Scheibe aufnimmt, proportional zur Spannung des Leertrums, so wie das Moment, bei dem Zahnriemen überspringen, mit der Montagespannung steigen soll (für den Faktor wurde kein Herstellerdiagramm gelesen). An einem Riementrieb mit beiden Seiten bei P ± F/2 springen die Zähne bei F = c P / (1 + c/2): mit 10 von 25 Zähnen im Eingriff ist c = 2,4 · 10 · 5 mm / 20 mm = 6 und F = 1,5 P, zwischen der Herstellerregel einer Vorspannung von mindestens der Umfangskraft (Leertrum bei P/2) und dem Schlaffwerden des Leertrums bei 2 P. Mit den 10 von 20 Zähnen der EXCT-30 ist c = 7,54 und F = 1,58 P.

**Der Sprung.** Je angetriebener Scheibe trägt der elastische Zustand sechs weitere Einträge (`JUMP_STATES`): den Schlupf u des Riemens über die Scheibe (m Riemen), seine Geschwindigkeit w, die Richtung eines laufenden Sprungs (0 im Eingriff), u an seinem Anfang, die gezählten Sprünge und die Rückenkraft F_s. Die Abschnitte sehen den Scheibenwinkel plus u / r, ein Schlupf u fördert also u · r_mat / r an Material aus einem Abschnitt in den anderen. Solange die Zähne draußen sind (entschieden nach jedem Grundschritt, `Machine::after_step`):

```text
m · (r · d²a/dt² + d²u/dt²) = F − F_s · sin(2π d / p)     Riemen, F = Riemenmoment / r, sein Zug nach +u, d = u − u_start
J' · d²a/dt² = gear + r · F_s · sin(2π d / p) + mesh       Scheibe, J' = J_pulley − m r²
F_s = c · min(T_a, T_b) im Augenblick des Heraussteigens, über den Sprung gehalten
```

m ist die Riemenmasse, die die Maschine auf dieser Scheibe zusammenfasst (Einzelachse: der ganze Riemen; T-Portal: auf jeder die Hälfte). Der Riemen bewegt sich für sich, und die Scheibe hält ihn mit einer Rückenkraft zurück, dem Potential F_s p / (2π) (1 − cos(2π d / p)); mit seiner kinetischen Energie ½ m ((v + w)² − v²) zusätzlich zu dem, was die zusammengefasste Trägheit der Scheibe zählt (v = r da/dt), ist die Energie exakt. Wo der Riemen die nächste Lücke überquert (|d| = p), fallen die Zähne ein: u wird auf u_start ± p gesetzt, der Sprung wird gezählt (`pulley.<motor>.tooth_jumps`), und Riemen und Scheibe laufen mit der Geschwindigkeit weiter, die ihren Impuls erhält (ein plastischer Stoß). Wo er über die Lücke zurückrutscht, die er verlassen hat, fällt er dort ein, ungezählt. Wo sich der Zug unter dem Rücken einstellt, bleibt der Riemen halb draußen und trägt die Last über den Rücken. Was die Energie auf einmal ändert (der Anfang, das Einfallen), wird über diesen Grundschritt als `power.tooth_jump` angegeben, so dass die Energiebilanz schließt; ein Sprung wird am Ende eines Schritts gefunden und landet bis zu einen Schritt zu spät, in einem Lauf, der ratscht, wächst deshalb der Rest der Bilanz (die Einzelachse mit 90 N Vorspannung, `sim-cli analyze single-axis --set effects.belt_tooth_jump=true --set belt.pretension_n=90 --budget FILE`: 11,18 J, 15 % der 74,59 J Einspeisung, in den Sprüngen und 0,37 % nicht zugeordnet beim Grundschritt; der Test `jumping_teeth_fail_the_check_and_close_the_energy_budget` nennt 0,21 % bei halbem und 0,14 % bei einem Viertel des Schritts und hält ihn innerhalb von 1 %).

Signale: `pulley.<motor>.tooth_jumps` (Anzahl) und `pulley.<motor>.tooth_slip` (u, m), `power.tooth_jump` (W). Prüfurteil `belt-tooth-jump`: die Sprünge während des gemessenen Durchlaufs, die 0 sein müssen.

Annahmen: ein Sprunggesetz je Scheibe, mit den konfigurierten Zähnen im Eingriff oder, mit `effects.belt_wrap`, denen der Umschlingung in der Lage ([Umschlingung](#umschlingung)); keine radiale Bewegung des Riemens, die Energie, mit der die Spannung einen Zahn in seine Lücke zurückdrückt, ist also nicht modelliert (ein Zahn, der heraussteigt und zurückfällt, nimmt nichts auf); die Zähne selbst nehmen keinen Schaden (ihre Belastung ist `belt-tooth-load`).

## Umschlingung

Quelle: `wrap_angle` in [`mech.rs`](../../crates/sim-components/src/mech.rs), `Machine::belt_wraps`; `effects.belt_wrap`, als Vorgabe aus (damit frühere Ergebnisse bleiben, wie sie waren). Die Zähne im Eingriff an einer angetriebenen Scheibe werden aus dem Winkel φ gezählt, um den der Riemen sie in der Lage umschlingt, anstelle von `ratings.belt_teeth_in_mesh`:

```text
z_m  = φ / (2π) · 2π r / p = φ · r / p                    Zähne im Eingriff
lean = atan2(h, d) − asin((r + r₂) / sqrt(d² + h²))       je Trum, zum nächsten Rad bei (d, h), Radius r₂
φ    = π − lean_upper − lean_lower
```

r₂ ist positiv, wo Scheibe und Rad auf verschiedenen Seiten des Riemens liegen, negativ, wo auf derselben, 0 bei einer Klemmung; ein Trum, das waagerecht abgeht, neigt sich um 0. Damit wird das c = k · z_m · p / r des Sprunggesetzes zu **c = k · φ**, gleich welche Teilung und welcher Radius, und die Zahnbelastung des Riemens (`belt-tooth-load`) zählt φ · r / p Zähne (höchstens 12) bei der kleinsten Umschlingung des gemessenen Durchlaufs.

Beide Maschinen-Crates geben ihre Geometrie an: das T-Portal die Umlenkrollen seines Schlittens (`idler.radius_m`) neben dem Schlitten in den Höhen ±(r + r_i), die Einzelachse die Klemmung in der Höhe der Scheibe und die Umlenkrolle, so groß wie die Scheibe, am anderen Ende. In beiden gehen die Trume in jeder Lage waagerecht von den Motorscheiben ab: **φ = π, wo der Schlitten auch steht**, 12,6 Zähne an der Scheibe der Standardkonfigurationen (r = 20 mm, p = 5 mm, gegen die konfigurierten 10), 10 der 20 der EXCT-30. Die Sprunggrenze liegt dann beim 2,4 π = 7,54-Fachen des Leertrums, gegen das 6-Fache mit den konfigurierten 10 Zähnen.

Annahmen: Die Räder stehen, wo die Szene sie zeichnet; der Durchhang des Riemens und das Nachgeben der Zähne ändern die Umschlingung nicht.

Eine Maschinendatei rechnet die Umschlingung für jede Anordnung aus (`geometry::wrap` in [`sim-netlist`](../../crates/sim-netlist/src/geometry.rs)): Jedes Rad hat einen Radius mit dem Vorzeichen der Richtung, in der der Riemen darum läuft (+ gegen den Uhrzeigersinn, − im Uhrzeigersinn, 0 eine Klemmung), das gerade Stück von Rad a zu Rad b geht in der Richtung t = cos α e + sin α e⊥ ab, mit e, dem Einheitsvektor zwischen den Mittelpunkten, D, ihrem Abstand, und sin α = −(ρ_b − ρ_a) / D, und die Umschlingung ist, wie weit sich t in ihrem Umlaufsinn um die Scheibe dreht, von 0 bis 2π. Für die Anordnungen der Crates ist das das φ oben ([Maschinendateien](maschinendateien.md#die-umschlingung-des-riemens-und-eine-sich-neigende-achse)).

## Querschwingung der Riementrume

Quelle: `span_frequency`, `span_detuning`, `drive_excitations` in [`mech.rs`](../../crates/sim-components/src/mech.rs); `span_signals` jeder Maschine; `effects.belt_span_vibration`, als Vorgabe aus. Nur Signale und eine Prüfung: Nichts wirkt auf die Bewegung zurück.

Jedes freie Trum zwischen zwei der Punkte, die den Riemen führen (Scheiben, Umlenkrollen, Klemmungen), ist eine Saite unter der augenblicklichen Spannung seines Abschnitts:

```text
f1 = sqrt(T / μ) / (2 L)          μ = belt.mass_kg_m, L die Länge des Trums, T die Spannung seines Abschnitts; 0, wenn schlaff
```

Die eigene Geschwindigkeit des Riemens würde sie um 1 − v² / c² senken (c = sqrt(T / μ), 55 m/s bei 300 N und 0,1 kg/m), hier unter 0,2 %, weggelassen. Die Antriebe regen den Riemen im Zahneingriff |v_pulley| / p an und, mit `effects.torque_ripple`, in den Ordnungen von Welligkeit und Rastmoment der Motoren mal ihren Umdrehungen je Sekunde. `belt.span_detuning` ist das kleinste min |f1 − f_e| / f1 über Trume und Anregungen, auf 1 begrenzt (ein Trum weit weg von jeder Anregung, ein schlaffes Trum oder eine stehende Maschine). Trume: Einzelachse 3 (Motorscheibe zum Schlitten, Motorscheibe zur Umlenkrolle, Umlenkrolle zum Schlitten), T-Portal 8 (Klemmung zur Umlenkrolle am Schlitten, Umlenkrolle am Schlitten zu Motor A, Motor A zur unteren linken Umlenkrolle am Schlitten, hinunter zur unteren Z-Umlenkrolle und wieder hinauf, zu Motor B, Motor B zur Umlenkrolle am Schlitten, Umlenkrolle am Schlitten zur Klemmung), ihre Längen die der Geometrie der Abschnitte ohne die Zähne im Eingriff.

Prüfurteil `belt-span-resonance`: Die kleinste `belt.span_detuning`, während die Achsen mit konstanter Geschwindigkeit fahren (jeder Beschleunigungssollwert 0, irgendein Geschwindigkeitssollwert nicht), einmal je Millisekunde abgetastet, muss bei oder über `ratings.belt_span_resonance_band` (0,1) bleiben. Ein Durchlauf durch eine Resonanz beim Beschleunigen ist in Augenblicken vorbei; eine Konstantfahrt auf ihr nicht. An einer Linearachse ändern sich die Längen der Trume während der Konstantfahrt, ihre Frequenzen gleiten also, und ein Durchlauf durch eine Anregung bei Konstantfahrt besteht die Prüfung ebenfalls nicht: Er ist langsam, das Band von ±10 % eines 200-Hz-Trums von 0,5 m Länge braucht bei 1 m/s 0,2 L / v = 0,1 s, 20 Perioden, genug, damit sich ein schwach gedämpftes Trum aufschaukelt. Das T-Portal in der Standardkonfiguration besteht sie deshalb nicht (`sim-cli verdicts t-gantry --set effects.belt_span_vibration=true`: Abstand 6,44e-6; seine Z-Achse fährt mit 0,4 m/s: Der Zahneingriff mit 0,4 m / 5 mm = 80 Hz trifft auf die Trume 4 und 5, hinunter zur unteren Z-Umlenkrolle und hinauf, deren Frequenz sich mit z ändert). Die Riemenhersteller verlangen, die Eigenfrequenz eines Trums von den Anregungen des Antriebs fernzuhalten, ohne eine Zahl zu nennen; 10 % ist der Abstand, der üblicherweise von einer Resonanz gehalten wird (eine Schätzung).

Nicht gebaut: die Amplitude. Ein konzentrierter Schwinger erster Ordnung, von der Schwankung der Spannung angetrieben, brauchte eine Dämpfung der Querbewegung, die niemand veröffentlicht, und ein Anregungsglied (Spannung mal Krümmung des Trums), für das es keine Messung zum Vergleich gibt; Frequenz und Prüfung brauchen keins von beiden. Nur die erste Eigenform; ihre Oberschwingungen n f1 werden nicht geprüft.

## Führungsreibung (LuGre)

Quelle: `Lugre` in [`mech.rs`](../../crates/sim-components/src/mech.rs).

Ein innerer Zustand s je Kontakt, die Auslenkung der Borsten:

```text
g(v)   = λ · ( F_c + (F_s − F_c) · exp(−(v / v_s)²) )
ds/dt  = v − σ₀ · |v| · s / g(v)
F_f    = σ₀ · s + σ₁ · ds/dt + b · v
```

F_c `coulomb_n`, F_s `stiction_n`, v_s `stribeck_m_s`, σ₀ `bristle_stiffness_n_m`, σ₁ `bristle_damping_n_s_m`, b `viscous_n_s_m`. Bei stationärem Gleiten ist F_f = g(v)·sign(v) + b·v.

**Mit der Geschwindigkeit ausgeblendete Dämpfung der Borsten** (`effects.bristle_damping_fade`, im Auslieferungszustand an, aus, wo eine Konfiguration den Schalter nicht hat): σ₁(v) = σ₁ exp(−(v / v_d)²), v_d = v_s / 10 (Olsson, „Control Systems with Friction“, Lund 1996, Gl. (3.8); v_d ein Zehntel von v_s wie in seinem Abschnitt 3.6). Ein konstantes σ₁ lässt den Kontakt Energie zurückgeben, wo er mit bis zum Haftwert gebogenen Borsten losbricht, sobald σ₁ > b F_c / (F_s − F_c) ist: die Bedingung, unter der die LuGre-Abbildung v → F passiv ist (Barabanov und Ortega 2000, wie Koopman, Jeltsema und Verhaegen sie wiedergeben, CDC 2008, Proposition 4.1, Gl. (21); sie hat keinen Faktor 4, der gehört zu Olssons hinreichender Schranke σ₁(v) |v| ≤ 4 g(v) seiner Eigenschaft 3.3). Die Führung der Einzelachse (b 20 N s/m, F_c 15 N, F_s 20 N) lässt 60 N s/m zu gegen ihre 1500; jede mitgelieferte Führung hat 1500 N s/m gegen eine Schranke von 10 (Schrittmotorachse) bis 120 N s/m (Hubwerk mit Asynchronmotor). Im Versuch, der Kontakt allein mit vorgegebener Geschwindigkeit angetrieben (Euler, 1 bis 2 ns): Eine Umkehr von −0,1 auf 0,1 m/s mit 1, 10 oder 100 m/s² gibt mit keiner der beiden Dämpfungen Energie zurück, aber das konstante σ₁ setzt bei 100 m/s² 23,5 mJ um gegen 17,7 mJ (34,4 gegen 32,4 mJ bei 10 m/s²); ein Losbrechen aus den gebogenen Borsten auf 1 m/s gibt bei 100 m/s² keine zurück, bei 1e4 m/s² 5,8 mJ (gegen 99 mJ, über 3 ms umgesetzt), bei 1e6 m/s² 10,7 mJ; mit der Ausblendung in keinem Fall. Die Ausblendung behält σ₁, wo die Borsten halten (Vorgleiten, µm/s), und nimmt es weg, wo sie gleiten. Sie ist seit dem 13. Dezember 2026 in jeder mitgelieferten Konfiguration an, damit die mitgelieferte Reibung passiv ist (anfangs war sie aus: σ₁ = 1500 N s/m war für die konstante Dämpfung gewählt, und der Versuch zeigt bei den mitgelieferten Beschleunigungen keine zurückgegebene Energie). Eine Konfiguration ohne den Schlüssel, wie jede vorher geschriebene, behält das konstante σ₁, damit ihre Ergebnisse bleiben. Das Einschalten hat die Prüfurteile der 20 Konfigurationen mit LuGre-Führungen um bis zu 2,5 % in Momenten, Strömen und Temperaturen verschoben und keines bestehen oder durchfallen lassen, das es vorher nicht tat (Einzelachse: Einschwingen 20,76 → 19,18 µm, motor-thermal 1,812 → 1,808 K; T-Portal: motor-s1 0,1690 → 0,1684 N m, gearbox-peak 2,207 → 2,193 N m); mehr, wo das konstante σ₁ ein Schwingen beim Gleiten gedämpft hatte: Einschwingen der Schrittmotorachse 10,86 → 3,88 µm, ihr motor-peak 0,436 → 0,474 und stepper-synchronism 0,422 → 0,467 rad, Einschwingen des Linear-Deltas 73,5 → 63,3 µm, und die kleinen Leistungen am Bremswiderstand des T-Portals (Spitze von Motor A 4,67 → 1,21 W). Test: `the_bristle_damping_fades_so_that_a_breakaway_gives_no_energy_back` (1500 / e = 551,82 N s/m bei v_d; das Losbrechen mit 1e4 m/s² gibt mit konstantem σ₁ 5,7 mJ zurück und mit der Ausblendung nichts). Die SciPy-Referenz des T-Portals (`reference/scipy_reference.py`) folgt dem Schalter. Ein `stiction_n` unter `coulomb_n` zählt als `coulomb_n` (F_s = max(F_s, F_c)): Losbrechen braucht nie weniger als Gleiten. Das zählt, wo sich die Unsicherheitsgrenzen der beiden überlappen, wie bei der X-Führung in `exct-30.toml`. Mit `effects.temperature` werden F_c, F_s und b mit `temperature.friction_scale` multipliziert.

**Lastabhängigkeit** (`effects.load_dependent_friction`). Der Faktor λ skaliert Coulomb- und Haftwert mit der Führungslast:

```text
λ = (preload + |load|) / (preload + |nominal load|)
```

Die Nennlast ist die Last, für die die Werte angegeben sind. Was die Last ist, je Maschine:

| Führung | Last | Nennlast |
| --- | --- | --- |
| Einzelachse | m · g · cos(incline), m mit der Nutzlast, wenn angehängt | der Schlitten allein |
| T-Portal X | (Schlitten + Z-Achse + Nutzlast) · g + \|tilt\| | (Schlitten + Z-Achse) · g |
| T-Portal Z | \|side\| + \|tilt\| | 0 |

Der Borstenzustand stellt sich mit der Rate σ₀ |v| / (λ g(v)) ein. Steife Borsten an einem leichten Kontakt bei Geschwindigkeit treiben sie über das hinaus, dem der Integrator folgt (1e6 N/m, 12 N, 2,5 m/s: 2,1e5 1/s, gegen 1,8e5 1/s für RK4 beim Standardschritt), und die Reibkraft wuchs dann unbegrenzt. Über 1e5 1/s stellen sich die Borsten deshalb mit 1e5 1/s ein, ihre Kraft mit 1e5 / Rate skaliert, so dass Gleiten weiterhin den Wert aufnimmt. Keine mitgelieferte Konfiguration erreicht das mit ihren eigenen Werten; die Grenzen der EXCT-30 tun es, wenn der Coulomb-Wert der X-Führung niedrig und zugleich ihre Borstensteifigkeit hoch ist.

mit, am T-Portal, side = m_z · a_x und tilt = 2 · side · (z_com_drop − z) / guide_spacing. Das viskose Glied wird nicht skaliert.

**Vereinfachung.** a_x ist hier nicht die wahre Beschleunigung. Es ist die X-Beschleunigung, die die geforderten Motormomente einer verlustfreien starren Maschine in der Lage geben würden, über die Massenmatrix des starren Modells (`commanded_ax` im Crate des T-Portals):

```text
F_x = i (τ_A + τ_B) / r          F_z = i (τ_A − τ_B) / r − W_z
a_x = (F_x · M_z − M_xz · F_z) / (M_x · M_z − M_xz²)
```

M_x die Massen, die X bewegt (Schlitten, Z-Achse, Nutzlast, die Ersatzmassen von Motoren und Umlenkrollen, die Energiekette, die Riementrume), M_z die, die Z bewegt, M_xz die Kopplung von X und Z durch die Riementrume. Das Gewicht der Z-Achse steckt in F_z, wie das starre Modell es hat (M a = F + Schwerkraft): Ohne das zählte das Moment, das die Z-Achse oben hält, über die Kopplung als X-Beschleunigung. Die wahre Beschleunigung machte die Reibung von sich selbst abhängig, und ihr Betrag verwandelte jede Riemenschwingung in zusätzliche Reibung. Dieselben Lasten geben die Signale `axis.<id>.guide_load` an.

**Vorsteuerung und Planer.** Die Reibungsvorsteuerung (`Lugre::planned`, siehe [Feininterpolation und Vorsteuerung](#feininterpolation-und-vorsteuerung)) biegt eine Borste um den geplanten Weg und nimmt ihre Kraft, g(v) + b · v, sobald sie gleitet, bei der Last in Ruhe. Der zeitoptimale Planer nimmt den Coulomb- und den viskosen Anteil jeder Führung als c + b v an den Motoren (`Machine::rigid_friction`) und ihren Stribeck-Anstieg für sich, je Führung (`Machine::rigid_friction_rise`): λ (F_s − F_c) · exp(−(v_p / v_s,p)²) bei der Bahngeschwindigkeit v_p, mit v_s,p, der Stribeck-Geschwindigkeit der Führung durch die Rate ihrer Achse längs der Bahn, so dass der Planer Raum für das Meiste hält, was sie bei den Geschwindigkeiten bis v_p aufnimmt. Die Maschinendateien geben ihn an ([Bahnplaner](#so-schnell-wie-es-die-motoren-erlauben---time-optimal)).

## Motorwelle: Reibung, Welligkeit, Rastmoment

Quelle: `ShaftFriction`, `Ripple` in [`mech.rs`](../../crates/sim-components/src/mech.rs).

```text
g(ω)    = s_seal · (T_c + (T_s − T_c) · exp(−(ω / ω_st)²))            Gleitwert, vom Losbrechen bis Coulomb
τ_shaft = g(ω) · tanh(ω / ω_s) + b · ω + T_0(ω, ν)                     Reibung gegen die Drehzahl
τ_out   = τ · (1 + ρ · sin(n_r · φ)) + T_cog · sin(n_c · φ)           Moment an der Welle für ein Moment τ aus dem Strom
```

T_c `friction_coulomb_nm`, b `friction_viscous_nm_s_rad`, ω_s `friction_smoothing_rad_s`; ρ `ripple_fraction`, n_r `ripple_order`, T_cog `cogging_nm`, n_c `cogging_order`. Die Coulomb-Stufe ist mit tanh geglättet, damit eine ruhende Welle kein ratterndes Moment sieht. Welligkeit und Rastmoment sind je eine Harmonische.

- **Losbrechen** (`effects.motor_stiction`). Der Wert fällt vom Losbrechmoment T_s `friction_breakaway_nm` in Ruhe längs einer Stribeck-Kurve über ω_st `friction_stribeck_rad_s` auf T_c. Ein Losbrechen unter T_c zählt als T_c, wie bei den Führungen; ausgeschaltet ist T_s = T_c. Mit der tanh-Glättung hält die Welle nahe der Ruhe bis T_s als steile viskose Steigung, nicht als haftender Zustand: Ein Antrieb, der unter T_s drückt, kriecht mit einem Bruchteil von ω_s.
- **Das Leerlaufmoment des Getriebes** T_0 (`effects.gearbox_drag`, siehe [Getriebe](#getriebe)) wirkt ebenfalls auf die Welle: Der Motor dreht den Eintrieb des Getriebes.
- **Dichtungen über der Temperatur** (`effects.thermal_feedback`). An einem Getriebemotor ist die Wellendichtung die Eintriebsdichtung des Getriebes und läuft in dessen Schmierstoff: s_seal = (ν / ν_ref)^m mit m `thermal_feedback.seal_viscosity_exponent` und ν, dem Schmierstoff des Getriebes bei seiner Temperatur (siehe [thermische Rückwirkung](#thermische-rückwirkung)); 1 ohne die Rückwirkung.

Annahmen: Die tanh-Glättung steht für die Borsten eines Reibungszustands (kein Weg des Vorgleitens, kein Anwachsen des Losbrechens mit der Haltezeit); der Exponent der Dichtung ist eine Schätzung (0,33, Grenzen 0 bis 0,5): Es wurde keine Kurve eines Dichtungsherstellers für das Losbrechen über der Temperatur gelesen.

## Schlitten: Vorgleiten

Quelle: `ShaftFriction::presliding_force`, `torque_at`, `commit` in [`mech.rs`](../../crates/sim-components/src/mech.rs); gelesen von `RotaryJoint::linear_from_config` in [`joint.rs`](../../crates/sim-components/src/joint.rs), übernommen von `JointMachine::after_step` in [`chain.rs`](../../crates/sim-components/src/chain.rs).

Die Schlitten des Gelenkbaukastens (Spindel-, Zahnstangen- und Linearmotorachse, die Pinole des SCARA) glätten die Coulomb-Stufe ihrer Führungen mit tanh, wie es die Motorwellen tun. Eine Last unter dem Wert lässt den Schlitten dann mit v_s · atanh(F / g) kriechen (0,49 mm/s bei einem Fünftel des Werts und v_s = 2 mm/s), und ein ruhender Antrieb hält keine Kraft dagegen: Sein Integrator läuft leer, während der Schlitten kriecht. Mit `effects.slide_presliding` ist der Wert ein eigener Zustand, Dahls Gesetz über dem Weg x:

```text
g(v)   = F_c + (F_s − F_c) · exp(−(v / v_st)²)                      Wert, vom Losbrechen bis Coulomb
z(x)   = s g − (s g − z0) · exp(−σ |x − x0| / g)                     ab dem Anker [x0, z0], s = sign(x − x0)
F_f    = z(x) + b v                                                  Reibung gegen die Bewegung
```

F_c ist der Coulomb-Wert aus `[slide]` mit dem Reibmoment der Muttervorspannung (Spindel) oder der Reibung aus der Anziehungskraft (Linearmotor), F_s `friction_breakaway_n` plus dasselbe, v_st `friction_stribeck_m_s`, σ `presliding_stiffness_n_m`, b die viskose Reibung. Nach jedem Grundschritt wandert der Anker dorthin, wo der Schritt endete, [x, z(x)] (`Machine::after_step`; `Machine::memory` trägt ihn, eine Momentaufnahme stellt ihn also wieder her). Beim Gleiten in einer Richtung geht die Kraft innerhalb weniger g / σ auf ±g; in Ruhe bleibt sie, wo sie ist, wie lange auch immer, denn der Weg bewegt sie und nicht die Zeit; bei einer Umkehr wendet sie über einen Vorgleitweg, durch null nach g ln 2 / σ von einem Gleitwert aus. Vor dem ersten Schritt ist sie 0. Ausgeschaltet ist die Reibung die geglättete Stufe wie zuvor, aufs Bit.

Annahmen und Abkürzungen: Dahls Gesetz schließt keine kleine Schleife, ein Schlitten, der auf seiner Spindel schwingt, während eine Last an ihm zieht, rückt also mit jeder Schwingung ein wenig weiter, bis das Schwingen abgeklungen ist (12 µm an der um 5° geneigten Spindelachse mit abgeschaltetem Antrieb, `a_presliding_slide_holds_its_load_without_creeping`); keine Dämpfung der Borsten (σ₁ von LuGre), kein Anwachsen des Losbrechens mit der Haltezeit; der Wert wird bei der Geschwindigkeit innerhalb des Schritts ausgewertet; die eigene Reibung der Motorwelle bleibt geglättet. Ein Neuladen (`Sim::reconfigure`) beginnt den Zustand wieder bei 0.

## Schlitten: Reibung des Schmierfilms

Quelle: `ShaftFriction::viscous_at` in [`mech.rs`](../../crates/sim-components/src/mech.rs); gelesen von `RotaryJoint::linear_from_config` in [`joint.rs`](../../crates/sim-components/src/joint.rs).

Wälzkörper in Öl oder Fett bremsen mit (ν n)^(2/3) (Palmgrens drehzahlabhängiges Moment; das heutige Modell von SKF hat den Exponenten 0,6). Die Kurve einer Führung, einer Mutter oder eines Lagers flacht also ab, wo eine viskose Reibung weiter steigt. Mit `effects.film_friction` folgen ihr die Schlitten des Gelenkbaukastens:

```text
F_v(v) = c v_f (|v| / v_f)^(2/3) sign(v)
```

c ist `slide.friction_viscous_n_s_m`, v_f `slide.friction_film_speed_m_s`: Bei v_f geben beide Gesetze dieselbe Kraft, darunter bremst der Film stärker, darüber schwächer. Ausgeschaltet gilt F_v = c v wie zuvor, aufs Bit.

Annahmen: Der Exponent ist der des voll gefüllten Kontakts; ein Fett, das bei hoher Geschwindigkeit nicht mehr nachfließt, bremst weniger, ein warmes ebenso (auf die Reibung der Schlitten wirkt keine Temperatur). Zur Kontrolle des Exponenten aus Herstellerkurven abgelesen: Das Leerlaufmoment der Einbausätze von Harmonic Drive geht zwischen 500 und 3500 min⁻¹ mit der Drehzahl hoch 0,67 bis 0,70 bei −10 °C, 0,50 bis 0,60 bei 20 °C und 0,39 bis 0,51 bei 40 °C (`catalog/tools/harmonicdrive_no_load_readings.csv`). An der gemessenen Kugelgewindeachse bringt das Gesetz keinen klaren Gewinn (docs/de/validierung.md, „Gegen Messdaten“), ihre Konfiguration lässt es deshalb aus.

## Zahneingriff

Quelle: `ToothMesh` in [`mech.rs`](../../crates/sim-components/src/mech.rs).

Eine Kraft längs des Riemens an jeder angetriebenen Scheibe, periodisch im Riemenweg:

```text
F_mesh = F_t · sin(2π · travel / pitch)
```

F_t `belt.tooth_force_n` (0, wenn `effects.tooth_meshing` aus ist), pitch `belt.tooth_pitch_m`. Sie wirkt auf die Scheibe als Moment r · F_mesh(r · Winkel).

## Getriebe

Quelle: `Gearbox` in [`mech.rs`](../../crates/sim-components/src/mech.rs).

Zwischen Motorwelle (Winkel φ) und Riemenscheibe (Winkel θ). Steifigkeit, Dämpfung und Spiel gelten an der Abtriebsseite.

```text
twist    = φ / i − θ
e        = max(|twist| − β/2, 0)                       Verdrehung über die Totzone hinaus; β = backlash_rad
ẇ        = dφ/dt / i − dθ/dt                           Geschwindigkeit der Verdrehung
τ        = sign(twist) · f(e) + z(x) + c_g · ẇ         solange e > 0, sonst 0; z die Hysterese (unten), x = sign(twist) · e
τ_out    = τ · η^t                    t = tanh(τ · ω_out / 0.5 W) ≥ 0, treibend
τ_out    = τ · (η · r_b)^t            t < 0, zurückgetrieben (η · r_b höchstens 1)
τ_rotor  = τ / i                                       Rückwirkung auf die Motorwelle
```

r_b (`Gearbox::back_ratio`) ist der Wirkungsgrad beim Zurücktreiben durch den beim Treiben: 1 bei einem Getriebe, das in beiden Richtungen gleich verliert, so dass die zurücktreibende Last τ / η bekommt; eine Spindel setzt es aus ihrem Steigungswinkel ([Spindeln und Schnecken](#zurückgetriebene-spindeln-und-schnecken)). Ohne Spiel (weder Zahnspiel noch ein Band der Lose) berühren sich die Flanken auch bei der Verdrehung null, wo die Hysterese hält.

Die Feder f(e), wie Getriebehersteller die Verdrehkennlinie bei festgehaltenem Eintrieb messen:

```text
f(e) = K1 · e² / (2 b)                                 e < b: das Band der Lose, die Flanken kommen voll zum Tragen
f(e) = F(e − b/2)                                      darüber
F(x) = K1 · x                                          x ≤ T1 / K1
F(x) = T1 + K2 · (x − T1 / K1)                         bis T2
F(x) = T2 + K3 · (x − T1 / K1 − (T2 − T1) / K2)        darüber
```

**Das Band hinter einem Wandler.** Hinter einer Spindel, Zahnstange oder Trommel (`Converter::apply_back` in [`transmission.rs`](../../crates/sim-components/src/transmission.rs)) liegt die Feder des Wandlers (Nachgiebigkeit c, in m/N) in Reihe mit den Flanken, und über das Band werden die Flanken steifer, die Feder des Wandlers nicht (`Gearbox::band_compliance`). Mit der eigenen Steifigkeit der Flanken k_f = K1 / (1 − c K1) und T_b = k_f b / 2, dem Moment, bei dem sie das Band verlassen:

```text
e = sqrt(2 b T / k_f) + c T                              T < T_b: im Band, quadratisch in sqrt(T)
e = b/2 + T / K1  (und die Abschnitte oben)               darüber; 1 / K1 = 1 / k_f + c
```

Das Band selbst ist der Winkel des Getriebes mal dem Hebel; die Gerade jenseits des Bands behält ihren Versatz b/2. Die Reibung der Hysterese wird so skaliert, dass ihre Schleife am Gelenk so breit ist wie die des Getriebes, 2 · Hebel · T_h / K1, und ihre Umkehrsteifigkeit wird series(K1 + σ) − series(K1). Ohne den Wandler ist c = 0 und f(e) = K1 e² / (2 b) wie oben. Test: `the_gear_behind_a_converter_is_in_series_with_its_spring_over_the_band_and_the_hysteresis` (transmission.rs).

b `lost_motion_band_rad` und T_h = K1 · w / 2 mit w `hysteresis_rad` (`effects.gearbox_lost_motion`, sonst beide 0); T1, T2, K2, K3 `stiffness_t1_nm`, `stiffness_t2_nm`, `stiffness_k2_nm_rad`, `stiffness_k3_nm_rad` (`effects.gearbox_stiffness_curve`, sonst T1 = T2 = ∞: eine Steifigkeit K1 = `stiffness_nm_rad`). Die Verdrehung bei einem Moment T ist dann die von Harmonic Drive: T / K1, T1 / K1 + (T − T1) / K2 oder T1 / K1 + (T2 − T1) / K2 + (T − T2) / K3 (hinter dem Band plus b/2). T_h ist eine Reibung in Flanken und Lagern: Belasten und Entlasten laufen auf Kurven, die im Winkel um 2 T_h / K1 = w auseinanderliegen, der „Hystereseverlust“ von Harmonic Drive (1 Winkelminute bei den Größen 25 und 32 ab Übersetzung 50). Sie ist ein Zustand, Dahls Reibungsmodell über der Kontaktverdrehung x (der Verdrehung jenseits des Spiels, mit Vorzeichen), parallel zur Feder:

```text
dz/dx = σ · (1 − sign(ẋ) · z / T_h)        |z| < T_h, σ = gearbox.hysteresis_stiffness_factor · K1 (1, wo der Schlüssel fehlt)
τ     = f(e) · sign(twist) + c · ẋ + z
```

Jedes Getriebe behält den Anker (x₀, z₀), wo der letzte Grundschritt endete (`Gearbox::commit` aus `after_step` jeder Maschine); innerhalb eines Schritts ist z = s T_h − (s T_h − z₀) exp(−σ |x − x₀| / T_h), s das Vorzeichen von x − x₀, das ist Dahls Gesetz, exakt gelöst für eine Verdrehung, die in einer Richtung läuft. Weit in einer Richtung belastet erreicht z ±T_h, und die Schleife ist beim Moment null w breit; in Ruhe hält das Getriebe das z, mit dem es stehen blieb; bei den kleinen Amplituden eines Frequenzgangs ist z eine Feder σ neben K1 (das Getriebe ist dort K1 + σ steif, nicht blockiert). Die Energie ist die der Feder plus z² / (2σ), die Hysterese nimmt s · ẋ · z² / T_h auf, die Energiebilanz stimmt also mit allem davon. Tests: `the_hysteresis_loop_is_as_wide_as_given_and_holds_its_torque_at_rest` (T_h = 1,4545 N m bei K1 = σ = 1e4 N m/rad: Moment null bei ±1,4545e-4 rad nach Belastung auf ±0,01 rad, −1,4545 N m bei der Verdrehung null gehalten, z = T_h (1 − 1/e) = 0,919419 N m bei x = T_h / σ, 0,290592 W Verlust bei 0,5 rad/s in beiden Richtungen), `a_gear_with_hysteresis_answers_small_signals_as_its_stiffness` (1e-7 rad bei 100 Hz: (K1 + σ) in Phase auf 1 %, fast nichts in Quadratur; die alte, nach der Geschwindigkeit geschaltete Reibung gab in Quadratur das 45-Fache des Federmoments).

Leerlaufmoment (`GearDrag`, `effects.gearbox_drag`), am Eintrieb, zur Reibung der Motorwelle addiert:

```text
T_0(ω, ν)    = T_0,ref · (ν / ν_ref · |ω| / ω_ref)^(2/3) · sign(ω)
η_teeth      = 1 / (1 / η − i · T_0,ref / T_η)                höchstens 1
η(T2, ω, ν)  = T2 / (i · (T2 / (i · η_teeth) + T_0(ω, ν)))    das Wirkungsgradkennfeld des Getriebes
```

T_0,ref `no_load_torque_nm` bei ω_ref `no_load_speed_rpm` und 20 °C (`thermal_feedback.reference_c`), wie die Hersteller es angeben (Neugart: „mittleres Leerlaufdrehmoment“; WITTENSTEIN: T012 „bei n1 = 3000 1/min und 20 °C Getriebetemperatur“; Harmonic Drive: Diagramme über Drehzahl und Temperatur). Der Exponent 2/3 ist Palmgrens Gesetz für das Reibmoment von Wälzlagern in Öl, M0 ∝ (ν n)^(2/3) (Wälzlagerkatalog von SKF), das Drehzahl und Viskosität zugleich trägt. Harmonic Drives Diagramm eines Getriebes der Größe 32 bei 2000 1/min fällt von 20 auf 40 °C von etwa 50 auf 27 N cm, ein Faktor 0,54; das Gesetz mit B = 4000 K gibt 0,56. Mit dem Leerlaufmoment gilt der konfigurierte Wirkungsgrad η (`gearbox.efficiency`) beim Abtriebsmoment T_η `efficiency_torque_nm` bei ω_ref und 20 °C: Der eigene Wirkungsgrad der Zähne η_teeth ist, was davon übrig bleibt. Unter T_η, bei hoher Drehzahl und in der Kälte nimmt das Leerlaufmoment einen größeren Anteil, der Wirkungsgrad fällt also, wie es die Diagramme der Hersteller zeigen (Getriebehandbuch von Siemens: Im Teillastbereich, besonders kalt, ist der Wirkungsgrad stets niedriger). Dieses eine Kennfeld dient Planeten-, Well- und Schneckengetrieben; seine Punkte prüft `the_efficiency_map_falls_at_part_load_slow_speed_and_in_the_cold_as_calculated`. Mit eingeschaltetem Leerlaufmoment nimmt die [thermische Rückwirkung](#thermische-rückwirkung) den viskosen Anteil am Wirkungsgrad als 0: Das Leerlaufmoment ist dieser Anteil.

- **Steifigkeit und Spiel.** Innerhalb der Totzone wird nichts übertragen. Ist `effects.gearbox_backlash` aus, gilt β = 0.
- **Flanken können nicht ziehen.** Mit eingeschaltetem Spiel ist das Moment null, wenn das Dämpfungsglied das Moment umkehren würde, während sich die Flanken trennen (τ · engaged < 0). Mit ausgeschaltetem Spiel ist die Verbindung ein einfaches Feder-Dämpfer-Glied und kann ziehen, wie es eine Kupplung tut.
- **Wirkungsgrad.** Der Verlust liegt auf dem Abtriebsmoment. Treibt das Getriebe die Last (Leistung positiv), bekommt der Abtrieb τ · η; treibt die Last zurück, bekommt er τ / (η · r_b), also τ / η bei einem Getriebe, das in beiden Richtungen gleich verliert. Der Exponent wird unter 0,5 W übertragener Leistung mit tanh ausgeblendet, ein ruhendes Getriebe hat also keinen Momentensprung. Nahe der Leistung null ist diese Ausblendung ein Dämpfer von bis zu τ² |ln η| / 0,5 W auf der Abtriebsdrehzahl; unter einem großen Moment gehalten ist er steifer, als ein Teilschritt h es an der Trägheit J auflöst, die das Getriebe dort treibt, deshalb teilt die Simulation die Teilschritte dieses Grundschritts in ⌈c h / (κ J)⌉, κ = 1 (0,5 gibt bei doppelt so vielen Teilungen dieselben Haltekräfte auf 1e-11, 2 hält ein Hubwerk auf nachgiebigem Grund 3 N daneben), höchstens 256 (`Machine::substeps_wanted`, vom Anfang des Schritts, für ein Getriebe innerhalb von 40 Breiten um die Leistung null; die Gelenkmaschinen und die Datei des Scherenhubtischs geben es an): Das Modell ist dasselbe, und die Ergebnisse konvergieren darauf hin. Ein Hubwerk, das mit 27 kN gegen eine Decke gehalten wird: 28 225,43 N (28 242,9 N bei den einfachen 4 Teilschritten, 28 225,43 N bei 64), Bilanz 4,2e-8 der Einspeisung (vorher 2,3e-4); auf nachgiebigem Grund 5,3e-8 (1,9e-4); eine Plattform auf sechs Beinen bei 52,95 kN gegen eine Platte die Kraft des Laufs mit 64 Teilschritten auf 2e-7 (53,4 kN bei den einfachen 4), Bilanz 2,7e-7, ihr Halten von 1,5 s 187 s statt 40 s. Kein Standardzyklus erreicht das. Ist `effects.gearbox_efficiency` aus, gilt η = 1.
- **Reibung im Zahneingriff** (`effects.gearbox_mesh_friction`, anstelle des ausgeblendeten Faktors). Der Verlust des Wirkungsgrads ist eine Reibung im Eingriff, am Abtrieb gegen das Gehäuse, proportional zum Moment, das das Getriebe überträgt, bei jeder Drehzahl gegen die Bewegung des Abtriebs, und sie haftet in Ruhe:

  ```text
  τ_s     = sign(twist) · f(e) + z                          was Feder und Hysterese übertragen (ohne die Dämpfung)
  μ       = 1 − η                                           η der Wirkungsgrad der Zähne (mit Leerlaufmoment: η_teeth)
  μ_b     = μ                    für r_b = 1;    μ_b = max(0, 1 / (η · r_b) − 1)   für ein Getriebe mit eigenem Rückwirkungsgrad
  F       = clamp(σ_m · (θ − a), lower, upper)              [−μ_b |τ_s|, μ |τ_s|] für τ_s ≥ 0, darunter [−μ |τ_s|, μ_b |τ_s|]
  τ_out   = τ − F
  a      ← θ − F / σ_m                                       am Ende jedes Schritts (`Gearbox::commit`)
  ```

  σ_m ist `gearbox.mesh_stiffness_factor` mal K1 (1, wo der Schlüssel fehlt), a der Anker, wo der letzte Schritt endete. Vorwärts gleitend bekommt der Abtrieb τ_s (1 − μ) = η τ_s, wie mit dem Wirkungsgrad; zurückgetrieben nimmt er τ_s (1 + μ), der Wirkungsgrad beim Zurücktreiben folgt also als 1 / (1 + μ) = 1 / (2 − η): 0,833 bei η = 0,8, wo der ausgeblendete Faktor in beiden Richtungen η gibt. Ein Getriebe mit r_b ≠ 1 (Steigungswinkel einer Spindel oder Schnecke) wird mit genau η r_b zurückgetrieben, wie es der ausgeblendete Faktor hat (`the_mesh_friction_is_bounded_by_the_back_efficiency_when_driven_back`). In Ruhe steht ein Getriebe, das eine Last L hält, solange τ_s zwischen L / (2 − η) und L / η liegt: Es hält alles dazwischen und bricht hebend bei L / (i η) am Motor los und senkend bei L / (i (2 − η)) (`a_held_gear_stands_inside_its_friction_band_and_breaks_away_at_its_ends`). Um die Last null nimmt die Reibung μ K |x| von einem Umkehrpunkt A₁ zum nächsten μ K (A₁² + A₂²) / 2 der K (A₁² − A₂²) / 2 der Feder: Das Reibungsgesetz allein behält (1 − μ) / (1 + μ) der Amplitude je Periode, ζ = ln((1 + μ) / (1 − μ)) / 2π = 6,45 % bei η = 0,8 (`a_ring_around_zero_load_decays_by_the_hand_calculated_damping`, mit einer steifen Borste). Mit der Borste K1 wendet die Reibung zuerst, indem sie auf 2 K haftet, von der Schranke bei A bis zur anderen bei x₁ = A (1 − μ) / (1 + μ), und gleitet dann auf K (1 − μ) und K (1 + μ): A₂² / A² = ((1 + μ²)(1 − r²) + (1 − μ) r²) / (1 + μ) mit r = (1 − μ) / (1 + μ), 7/9 je Halbperiode bei η = 0,8, eine Periode behält also 7/9, und ζ = ln(9/7) / 2π = 4,0 % (`the_shipped_bristle_rings_down_by_its_hand_calculated_ratio`), wo der ausgeblendete Faktor einem kleinen Schwingen (unter seinen 0,5 W) etwa 1 % lässt. Mit dem Leerlaufmoment (`effects.gearbox_drag`) ergeben die beiden das Wirkungsgradkennfeld oben: das η des Katalogs am Bemessungspunkt, weniger bei Teillast (`mesh_friction_and_drag_give_the_catalogue_efficiency_and_less_at_part_load`: 0,9 bei 50 N m, 0,774527 bei 5 N m). Die Leistung F ω der Reibung wird als ihr Verlust gebucht, dort, wohin der Verlust des Getriebes geht (seine Verlustzeile, `part_heating`, `thermal_feedback`, das η und damit μ setzt); der Speicher F² / (2 σ_m) der Borste, höchstens (μ τ)² / (2 σ_m) (4e-7 J an den Winden des ebenen Seilroboters), zählt dabei mit und nicht in `Gearbox::energy`. Stattdessen die Rate des Speichers zu buchen, haftend oder gleitend, wie am Ende eines Schritts entschieden, verfehlte 1,80 J der 38,17 J des ebenen Seilroboters: Innerhalb eines Schritts steht der Anker, und die Reibung gleitet durchgehend an ihrer Schranke, auch wo die Enden sagen, dass sie haftet. Abkürzungen: σ_m ist K1, solange der Faktor nicht gesetzt ist, wie die Dahl-Steifigkeit der Hysterese (das Vorgleiten nimmt μ der Verdrehung). Die Energiebilanz wählt ihn nicht: Ist die Reibung mit ihrer ganzen Leistung gebucht, schließen die Riemenachsen, deren leichte Scheiben zuerst am Gehäuse haften, ihre Durchläufe bei K1, 3 K1 und 10 K1 gleichermaßen (die Einzelachse mit unter 1e-6 ihres Durchlaufs nicht zugeordnet, das T-Portal mit 4e-6, wie bei ausgeschalteter Reibung; Getriebeverlust je Durchlauf 3,04659 J an der Einzelachse bei allen dreien, 8,70004, 8,70027 und 8,70029 J am T-Portal, gegen 3,04944 und 8,82445 J bei ausgeschalteter Reibung); die 1,4 und 2,0 %, die sie bei 10 K1 verfehlten, waren die der früheren Buchung. An den Riemenmaschinen ist sie im Auslieferungszustand aus, an den Robotern, den Seilrobotern und dem Mover an. Hinter einer Spindel, Zahnstange oder Trommel (`Converter::apply_to`) wird σ_m begrenzt, wo sich die Borste an der leichteren aus der Rotorträgheit, an der Last gesehen, und der eigenen des Abtriebs schneller einstellen würde als mit einem Viertel der Grenzrate der Borsten (2e8 N/m bei den 0,32-kg-Trommeln der Seilroboter; kein mitgeliefertes Getriebe erreicht sie); vor dem ersten Schritt eines Getriebes und in einer Maschine, die ihre Getriebe nicht nach jedem Schritt übernimmt (die Arme des Deltas mit vier Armen, die Getriebe eines starren Modells), bleibt der ausgeblendete Faktor; die Getriebe der starren Modelle behalten ihn.
- **In Ruhe** unter einem Abtriebsmoment ist die Verdrehung τ / k_g + β/2 auf der passenden Seite; ohne eines ist sie 0, die Mitte des Spiels (`Gearbox::static_twist`).

Annahmen: Die Steifigkeit σ der Hysterese bei einer Umkehr ist K1, wo `gearbox.hysteresis_stiffness_factor` fehlt, wie in jeder mitgelieferten Datei (kein Hersteller veröffentlicht die Form der Schleife bei einer Umkehr), die Getriebe von D3 und D2 (eine halbe Winkelminute) sind bei kleinen Amplituden also doppelt so steif: Der Drehzahlregler des D3 hat damit seinen Durchtritt bei 305 Hz und ohne sie bei 259 Hz (die alte, nach der Geschwindigkeit geschaltete Reibung hielt ihn bei 19 Hz fest). Innerhalb eines Grundschritts folgt eine Verdrehung, die umkehrt, der Kurve vom Anfang des Schritts, nicht der Umkehr nach Dahl (die Schritte sind 62,5 µs lang). Der Zustandsvektor der Maschine enthält z nicht: Ein von außen gesetzter Zustand (das Anhalten bei einem Zusammenstoß, `adopt_state`) behält den Anker des Getriebes von vorher. Das Band der Lose steht im Winkel des Getriebes; hinter einer Spindel oder Zahnstange ist seine Dehnung durch die Feder des Wandlers weggelassen. Das Leerlaufmoment wirkt mit ihrer Reibung auf die Motorwelle, sein Verlust ist aber der des Getriebes (`ShaftFriction::drag_power`): Er steht in dessen Verlustzeile, und mit `part_heating` erwärmt er das Getriebe (`the_gearbox_drag_warms_the_gearbox_to_its_resistance_times_the_drag_power`: die Einzelachse in Konstantfahrt mit 250 rad/s am Motor, 0,107342 N m Leerlaufmoment, 26,8355 W, 53,671 K bei 2 K/W). Der Zahnwirkungsgrad einer Schnecke fällt nicht mit der Gleitgeschwindigkeit. Der Zahnwirkungsgrad ist höchstens 1: Wo das Leerlaufmoment des Katalogs bei seiner Bezugsdrehzahl mehr ist als sein ganzer Verlust (die SP+ 100: 0,93 N m bei 3000 1/min, wo 6 % von 259 N m bei Übersetzung 20 0,78 N m sind), erreicht das Getriebe 93,3 % statt 94 % bei T2N und 20 °C. Die eigene Trägheit des Getriebes (`gearbox.inertia_at_input_kgm2`) dreht mit dem Rotor: J_rotor in den Gleichungen ist `motor.rotor_inertia_kgm2` plus sie.

### Zurückgetriebene Spindeln und Schnecken

Quelle: `BallScrew`, `WormGear`, `Converter::apply_back` in [`transmission.rs`](../../crates/sim-components/src/transmission.rs); [`sim-netlist/src/worm.rs`](../../crates/sim-netlist/src/worm.rs).

Ein Gewinde mit Steigungswinkel β (γ bei einer Schnecke) und Reibungswinkel ρ verliert treibend anders als zurückgetrieben. Das Getriebe trägt den Unterschied als sein Rückverhältnis r_b = η_back / η (oben): Ein dahinter angesetzter Wandler multipliziert den Wirkungsgrad des Getriebes mit seinem eigenen η und r_b mit η_back / η (`Converter::apply_back`, mit `effects.gearbox_efficiency`).

```text
Kugelgewinde (THK), tan β = Steigung / (π d):   η      = (1 − μ tan β) / (1 + μ / tan β)      die Mutter treibend
                                                 η_back = (1 − μ / tan β) / (1 + μ tan β)      die Last treibt die Spindel
Schnecke, ρ' = atan(μ / cos α_n):               η      = tan γ / tan(γ + ρ')                  die Schnecke treibt
                                                 η_back = tan(γ − ρ') / tan γ                  das Rad treibt
```

- **Spindel** (`effects.screw_lead_efficiency`; eine Konfiguration ohne den Schalter hat ihn aus). μ ist `screw.friction_coefficient`, d `screw.nominal_diameter_m`; die beiden Wirkungsgrade ersetzen `screw.efficiency`, eine zusammengefasste Zahl des Katalogs (das Reibmoment der Muttervorspannung steht für sich). Ausgeschaltet sind beide `screw.efficiency`. Eine Spindel, deren η_back 0 oder kleiner ist (tan β ≤ μ), hemmt sich selbst und wird abgelehnt. Test: `the_screw_driven_back_loses_by_thks_back_efficiency_and_a_locking_one_is_refused` (μ = 0,003, tan β = 0,318310: 0,9896302 zurück gegen 0,9897172 treibend).
- **Schnecke im Rundtisch des Gelenkbaukastens** (`table.gear = "worm"`, `[worm]` `lead_angle_deg`, `friction_coefficient`, `pressure_angle_deg`, beide Winkel unter 45°): Das Getriebe bekommt η und r_b = η_back / η. Eine Schnecke mit η_back ≤ 0 wird abgelehnt. Test: `a_worm_gear_has_the_hand_calculated_efficiencies` (γ = 5°, μ = 0,05, α_n = 20°: η_back = 0,38997; bei 2° unter 0).
- **Schneckenstufe in einer Maschinendatei** (`machine.worm`, mit `effects.gearbox_efficiency` gezählt; das Getriebe des Motors behält dann nur, was eine Spindel oder Zahnstange dahinter verliert). Eine Schnecke, die sich zurücktreiben lässt, multipliziert das Abtriebsmoment des Getriebes treibend mit η^t und zurückgetrieben mit η_back^t, t = tanh(τ ω / 0,5 W) wie die Ausblendung des Getriebes (`worm::factors`). Mit `effects.thermal_feedback` erwärmen sich beide Wirkungsgrade nach dem Gesetz des Getriebes, 1 − η → (1 − η) f, vorwärts mindestens 0,01; eine selbsthemmende Schnecke bleibt selbsthemmend.
- **Selbsthemmende Schnecke** (η_back ≤ 0, nur Maschinendateien). Das Coulombsche Gesetz am Eingriff ohne Ausblendung. Mit o, dem Moment, das das Rad aufnimmt, und s, dem Vorzeichen der Drehzahl, bremst der Eingriff mit

  ```text
  D = (1 / η − 1) · s o            auf der treibenden Flanke, s o > 0
  D = (1 − η_back) · (−s o)        auf der durchziehenden Flanke, s o < 0
  ```

  also ist immer D ω ≥ 0: Zurückgetrieben muss der Motor drücken, mit −η_back des Lastmoments durch i. Elastisches Modell (`worm_drag`): Die Bremskraft wirkt auf den Rotor, auf den Werten, die das Moment der Getriebefeder gibt (`worm::levels`), nie längs der Bewegung; wo der Wert den Rotor innerhalb von `STICK_TIME_S` (1 ms) anhalten würde, nimmt sie die Drehzahl des Rotors über diese Zeit heraus, in Ruhe hält sie also alles zwischen den beiden Werten: Eine selbsthemmende Schnecke hält ihre Last ohne Motormoment. Starres Modell (`rigid_locking`): o ist eine Unbekannte neben den Beschleunigungen; die durchziehende Flanke nimmt ihre Last aus dem Moment, das das Rad in Ruhe hält (`overhauling_drag`), weil ein schweres Rad auf dieser Flanke keine eindeutige starre Lösung hat (Painlevé-Paradoxon); unter einer Raddrehzahl von `STICK_SPEED` (1e-3 rad/s) haftet sie und verzögert mit −v / `STICK_TIME_S`.

### Das Lager, das den Schub der Spindel aufnimmt

Mit seinen Tragzahlen unter `[screw]` (`parts.screw_bearing`; `transmission::ThrustBearing`) wird das zweiseitig wirkende Axial-Schrägkugellager neben der Mutter beurteilt. Seine zwei Kugelreihen teilen sich die Axialkraft F wie die Hälften der Mutter, Punktkontakte gegeneinander mit der Vorspannung P: die belastete P · (1 + F / (2√2 P))^1,5, die andere F weniger, und F allein ab 2√2 P, wo die andere Reihe lose wird (SKF nennt 2,8 P). Es ist die ganze Vorspannung; die der Mutter sinkt auf 0,6 davon (ISO 3408-5). Die Lebensdauer jeder Reihe ist die der ISO 281, (C / P_i)³ · 10⁶ Umdrehungen mit P_i ihrer Axiallast, beide zusammengefasst wie die Hälften der Mutter (`screw-bearing-life`); die höchste Last der stärker belasteten steht gegen C0 / `static_safety_factor` (`screw-bearing-static`), die Drehzahl der Spindel gegen die des Lagers (`screw-bearing-speed`).

### Steifigkeit der Spindel über den Hub

Quelle: `BallScrew::travel`, `TravelCompliance`, `Gearbox::at`, `Gearbox::travel_force` in [`transmission.rs`](../../crates/sim-components/src/transmission.rs) und [`mech.rs`](../../crates/sim-components/src/mech.rs).

Die axiale Steifigkeit eines Kugelgewindetriebs ist die Welle zwischen Festlager und Mutter in Reihe mit der Mutter und den Stützlagern (THK, Hiwin):

```text
1 / K_screw(a) = c_shaft(a) + 1 / K_nut + 1 / K_bearing
c_shaft(a)     = a / (E A)                    fest-frei, fest-gestützt, gestützt-gestützt (ein Ende hält sie axial)
               = a (L − a) / (E A L)          fest-fest
a              = |s − q_b|                    begrenzt auf [L/1000, L]
```

mit A, dem Kernquerschnitt, E = 2,06e11 Pa, q dem Weg des Gelenks und q_b `screw.fixed_bearing_at_m`, dem Weg, bei dem das Festlager steht. Ohne `effects.screw_stiffness_with_position` (aus, wo es fehlt; an in den mitgelieferten Konfigurationen mit Spindel und den Maschinendateien, aus im Datensatz der vermessenen Spindel, deren Anpassung mit dem Wert des fernen Endes gemacht wurde) bekommt das Getriebe für den ganzen Hub K_screw an der weichsten Stelle (`BallScrew::softest_position`: a = L, oder L/2 bei fest-fest). Mit ihm wird das Getriebe weiterhin dort gebaut, und mit der Mutter bei s liegen seine Federn K1, K2, K3 je in Reihe mit dc = c_shaft(a) − c_shaft(softest), und die Reihenfeder des Bands ist c + dc (`Gearbox::at`; das eigene k_f der Flanken bleibt).

**Der Übertragungsfehler** (`effects.transmission_error`, aus; `mech::TransmissionError`). Teilungsfehler, exzentrische Räder und der Eingriff der Zähne bringen den unbelasteten Abtrieb vom Rotorwinkel geteilt durch die Übersetzung ab, jedes Mal um denselben Betrag, wenn die Räder an derselben Stelle stehen:

```text
φ_out = s + e(s)        s = θ / i
e(s)  = Σ A_k sin(n_k s + p_k)
```

mit n_k `gearbox.transmission_error_orders` (je Umdrehung des Abtriebs), A_k `transmission_error_amplitudes_rad` und p_k `transmission_error_phases_deg`; Σ n_k A_k muss unter 1 bleiben, sonst drehte der Abtrieb zurück. Feder, Spiel und Hysterese des Getriebes wirken auf φ_out minus Gelenk, und das Flankenmoment T kommt als T (1 + e′(s)) / i auf den Rotor zurück: die Übersetzung des Augenblicks, so dass T φ̇_out am Abtrieb die Leistung des Rotors ist und der Fehler selbst keine Arbeit leistet. Eine Zahnstange, Spindel oder Trommel hinter dem Getriebe nimmt den Fehler als Weg mit, A_k r über n_k / r. Der Fehler hängt allein vom Ort ab. An einem Zahnstangenantrieb gemessen, sagt die langsame Fahrt zwischen den Flanken die Fahrten mit 0,3 m/s auf 1,3 µm Effektivwert voraus; an einem Zykloidgetriebe bleiben Größe und Phase über Richtung, Geschwindigkeit und Temperatur gleich, nicht aber unter Last ([gegen Messdaten](validierung.md#gegen-messdaten)), was das Modell weglässt.

**Die Hysterese über den Hub.** Die Hysterese (`gearbox.hysteresis_rad`, ihre Dahl-Steifigkeit `gearbox.hysteresis_stiffness_factor` mal K1) ist eine Reibung über die eigenen Flanken des Getriebes, sie wirkt also auf die eigene Verdrehung des Getriebes, die die Kraft der Feder angibt (F / K_g), nicht auf die Verdrehung x durch Getriebe und Spindel, die bei gleicher Kraft mit der Welle wächst. `Converter::apply_back` rechnet sie an der weichsten Stelle auf x um: eine Reibung T_h K1 l / K_g am Gelenk, eine Schleife, die in x 2 T_h / K1 breit ist, σ′ = series(K1 + σ) − K1. Mit der Mutter bei s lebt ihr Zustand auf y = r x, r = K1(s) / K1 (K1 x an der weichsten Stelle und K1(s) x sind dieselbe Kraft), mit T_h und σ der weichsten Stelle; in x sind das r T_h, r² σ und der Anker (y₀ / r, r z₀) (`Gearbox::at`, `commit`). Die Verdrehung des Ankers bleibt y₀ mit r daneben (`Gearbox::twist_scale`): Die Verzweigung vergleicht x r mit y₀, dem Produkt, das `commit` gespeichert hat, so dass sie am Anker nicht an der Rundung hängt, und dort richtet sie sich nach der Rate der eigenen Verdrehung des Getriebes y′ / r = x′ + x (r′ / r) s′, die eine Mutter, die bei stehender Verdrehung fährt, allein umkehrt. Die Reibung folgt K1, wie der Aufbau es hat, die Schleife behält ihre Breite in x, und eine längs des Hubs getragene Last lässt den Zustand, wo er war: Auf der Verdrehung x mit den Werten des fernen Endes zog eine konstante Kraft ihn auf, denn die Verdrehung änderte sich um F dc (1 − e^{-2} = 0,865 der Reibung am fernen Ende rutschten an einer 4/3 so steifen Stelle auf 0,131 zurück, gegen die 1,153, die sie dort jetzt hält). Die Umkehrsteifigkeit r² σ′ ist der Reihenwert der weichsten Stelle, anderswo in zweiter Ordnung von σ / K1 neben series(K1 + σ) − K1(s) (beides eigene Schätzungen des Getriebes: kein Hersteller veröffentlicht die Form der Schleife bei einer Umkehr). Der Speicher z² / (2σ′) ist der der weichsten Stelle in y; die Lage verschiebt y um x r′(s) gegen die Reibung z / r, Arbeit, die der Rotor leistet: Der Rotor spürt z x r′ / r je Einheit von s (r′ / r = −K1(s) c′(s)), und `loss_power` bucht die Änderung des Speichers längs y als gespeichert (`Gearbox::hysteresis_place`), verloren geht also z (z / T_h) y′ / r und nichts unter 0. Keine mitgelieferte Konfiguration hat eine Hysterese hinter einer Spindel, deren Steifigkeit der Mutter folgt (dort ist `effects.gearbox_lost_motion` aus oder `hysteresis_rad` 0), es verschiebt sich also keine mitgelieferte Zahl.

Die Borste der Reibung im Zahneingriff (`gearbox.mesh_stiffness_factor` mal K1) ist eine Steifigkeit der eigenen Flanken des Getriebes, wie es die Dahl-Steifigkeit der Hysterese ist, und folgt seit dem 21. November 2026 wie diese K1 über den Hub: σ_m r mit der Mutter bei s (`Gearbox::at`), und `commit` setzt ihren Anker nach der Borste dort (`the_mesh_bristle_behind_a_screw_follows_the_nut`: nach dem Gleiten um 1,5e-6 m zurückgezogen 0,186667 N, wo der Anker des fernen Endes 0,315556 las). Ihre Schranke μ |held| folgt der Mutter über die Kraft der Feder. Ihr Speicher F² / (2σ_m) bleibt aus der Bilanz (`loss_power`: die ganze Leistung F w der Reibung wird als Verlust gebucht; als Rate gebucht verfehlte der Speicher an einem in Seilen hängenden Schlitten 1,80 J von 38,17 J, weil am Ende eines Schritts nicht bekannt ist, ob er haftete oder glitt), höchstens (μ |held|)² / (2σ_m) je Getriebe. Ein Bilanzlauf mit eingeschalteter Reibung im Zahneingriff des Gelenkbaukastens (Spindelachse, SCARA; ihre Spindeln folgen der Mutter): nicht zugeordnet −8,97e-6 J vorher, −8,80e-6 J nachher von 215,3 J im Zyklus der Spindelachse, −1,73e-7 und −1,78e-7 J von 89,5 J in dem des SCARA; ihre Getriebeverluste gleich auf 1e-6 (die Spindel des SCARA 0,8233404 auf 0,8233412 J), denn die Borste ist ein Faktor, den kein Hersteller veröffentlicht und dessen Zehntel bis Zehnfaches sie gleich lassen.

**Der Dämpfer über den Hub.** `screw.axial_damping_ratio` ζ ist der Dämpfungsgrad der Masse m hinter der Mutter an der eigenen axialen Feder K_screw der Spindel, wo die Mutter auch steht: c_c = 2ζ √(K_screw(a) m). Das ist der Grad, den ein Verlustfaktor η = 2ζ der Spindel (Mutter, Lager, Werkstoff der Welle) bei dieser Eigenschwingung ebenso gibt, η K / ω mit ω = √(K / m), ein struktureller Verlust und ein auf seinem Grad gehaltener viskoser Dämpfer stimmen also überein; ein konstant gehaltener Dämpfer c ließe den Grad mit √(K_far / K) fallen, wo die Spindel steifer ist. Mit der Mutter bei s ist c_c = c_c(softest) √(K_screw(a) / K_screw(softest)), und der Dämpfer des Getriebes und der der Spindel in Reihe werden für K_screw(a) neu ausgelegt (`TravelCompliance::dampers`, mit den Formeln von `Converter::apply_back`, `mech::series_dampers`): der Dämpfer b, K_m und τ des Maxwell-Arms. Ein Arm, den der Aufbau in den Dämpfer eingefaltet hat (τ unter 10 µs an der weichsten Stelle), bleibt eingefaltet, sein K_m τ an der Stelle. Der Speicher K_m (x − u)² / 2 des Arms ändert sich bei festem Zustand u mit s wie der der Feder, um (x − u)² K_m′(s) / 2: Der Rotor spürt es, und `loss_power` bucht es als gespeichert (`Gearbox::arm_place`), verloren geht also die eigene Leistung der Dämpfer. Die Säule des Wafer-Handlers (mit dem Dämpfer der Kupplung in Reihe) schwingt mit 0,0421, 0,0410, 0,0404 bei der Mutter 0,1, 0,2, 0,3 m vom Lager und mit 0,0401 am fernen Ende; mit den festgehaltenen Dämpfern des fernen Endes waren es 0,0293, 0,0333, 0,0368.

**Wo die Mutter steht, und ihre Energie.** Die Mutter sitzt auf dem Punkt der Welle, den der Rotor zu ihr gedreht hat, s = φ / i (der Weg q des Gelenks plus die Verdrehung): Die Welle zwischen Lager und Mutter ist das Material, das der Rotor eingedreht hat, ihre Länge folgt also dem Rotor, nicht der Last. Bei gehaltenem Moment T der Feder und gehaltener Verdrehung e ändert sich ihre Energie mit s um ∂V/∂s = −T² c′(s) / 2 (ihre Ergänzungsenergie hält c T² / 2 der Nachgiebigkeit des Wandlers, für jede Kennlinie des Getriebes in Reihe). Die Mutter gibt also allein die Kraft T der Welle weiter, wie sie eine freigeschnittene Mutter hat, und die Rückwirkung auf den Rotor ist (T − T² c′ / 2) / i (`Gearbox::travel_force`): Neue Welle in die belastete Länge zu drehen nimmt oder gibt diese Energie. Das Glied wird in `loss_power` als gespeichert gebucht, nicht als verloren. In Ruhe trägt die Feder die Last F, verdreht wie bei s = q plus der Verdrehung (`static_twist_at`), und der Rotor hält F − F² c′ / 2 (`Gearbox::held_at`): die Säule des Wafer-Handlers (110 N) um 2e-4 N weniger, 1,9e-6 ihres Gewichts.

Die Eigenformen, das Gleichgewicht und der Strang des Planers (`RotaryJoint::train_at`, `Machine::trains` von `chain.rs`, des Wafer-Handlers und der Maschinendateien) nehmen die Steifigkeit in der Lage (`chain.rs`, der Wafer-Handler, der Hub des Parallel-SCARA, die Antriebe der Maschinendateien). Die Lagetoleranz von `chain.rs` (`rest_sag`) nimmt die Verdrehung an der Mutter in jeder ihrer Lagen (`static_twist_at`); die des Wafer-Handlers und des Parallel-SCARA (ihr eigenes `rest_sag`, eine Zugabe ohne Lage) nehmen die Spindel, wo sie auf dem Hub am weichsten ist (`Gearbox::softest`: ein Ende des Wegs oder die Mitte der Welle, wo beide Enden gehalten sind und der Weg sie erreicht), nicht das ferne Ende der Welle jenseits des Hubs (`the_rest_sag_takes_the_screw_where_it_is_softest_on_the_stroke` in beiden Crates); im Auslieferungszustand bestimmen andere Glieder beide Zugaben, unverändert (beim Wafer-Handler die Untergrenze von 0,1 mm, beim Parallel-SCARA das Spiel der Arme, 0,2596 mm). Die Stabilitätsreserven (`sim-cli margins`) werden in der Startlage und in jeder Lage gemessen, an der der Zyklus hält (unten, Klappern über ein Spiel). Die Verdrehung eines Strangs in der Anpassung (`identify::fit_joints`) nimmt die Feder, wo die Mutter ist, beim Motorwinkel der Aufzeichnung durch die Übersetzung (`Machine::twist_at`, die von `JointMachine`; als Vorgabe `twist`, dessen Steifigkeit über den Hub gleich bleibt): Die Spindelachse verdreht sich bei 1 N m mit der Mutter bei 0,3 m um 2,5804e-4 rad mehr als bei 0,1 m, von Hand i² T Δs / (E A) (`the_fits_twist_behind_a_screw_is_the_springs_at_the_nut`); `twist` allein behält den Wert des fernen Endes. In der Startlage mit eingeschaltetem Schalter bei der Steifigkeit dort, nicht der weichsten: An den mitgelieferten Konfigurationen bleiben alle in Ordnung, die Amplitudenreserven verschieben sich um −0,7 bis +3,4 dB (Tripod 18,90 auf 18,20 dB, Spindelachse 17,62 auf 17,15 dB, Pinole des SCARA 15,66 auf 19,10 dB; 26. November 2026).

Tests: `the_screw_compliance_along_the_travel_is_the_stiffness_at_the_nut` (dc und seine Steigung gegen `BallScrew::stiffness`, beide Lagerungen), `a_gear_behind_a_screw_takes_the_nuts_travel_force_from_its_energy` (die Kraft am Abtrieb und die Rückwirkung auf den Rotor sind die Steigungen der Energie durch das Band und die drei Abschnitte; die des Rotors liegt ohne T² c′ / 2 um bis zu 1,2e-4 daneben), `the_column_rings_stiffer_with_the_nut_near_its_bearing` (die Säule des Wafer-Handlers 438,4518, 386,1882, 349,0392, 320,8907 Hz mit der Mutter 0,1 bis 0,4 m vom Lager, von Hand; in Ruhe bewegt sich nichts), `the_energy_closes_with_the_screw_stiffness_following_the_nut` (verlustfreie Energie und die Verlustbilanz mit eingeschaltetem Schalter), `the_hysteresis_behind_a_screw_acts_on_the_gears_own_twist` (die Reibung, die Breite der Schleife, der unter einer Kraft über den Hub getragene Zustand, der Verlust gegen die hineingesteckte Leistung abzüglich der Rate des Speichers), `the_budget_closes_with_a_hysteresis_behind_the_screw` (der Zyklus des Wafer-Handlers mit einer Hysterese von 1e-3 rad: 6,4e-6 J von 48,13 J nicht zugeordnet, ohne sie 4,7e-6 J).

## Endanschläge

Quelle: `HardStop` in [`mech.rs`](../../crates/sim-components/src/mech.rs).

Für eine Achse, deren Hub von 0 bis S läuft:

```text
beyond = pos − clamp(pos, 0, S)
F      = −k_s · beyond − c_s · v        nur solange F zurück in den Hub drückt, sonst 0
```

Ein Anschlag hält nie fest. Ist `effects.hard_stops` aus, gibt es keinen.

**Ein Stoßdämpfer vor dem Anschlag** (`mech::Buffer`, `hard_stop.buffer_*`, `parts.buffer`), über seinen Hub s:

```text
F = −k_b · beyond − c_b · v                                  innerhalb von s
F = −k_b · beyond − k_s · (beyond − s) − (c_b + c_s) · v     dahinter (am oberen Ende; am unteren ebenso)
c_b = sqrt(2 · W · m_max) / s
```

k_b ist die Rückstellfeder. Allein am Dämpfer c_b kommt eine Masse m, die mit der Energie W eintrifft, sqrt(2 W m) / c_b = s · sqrt(m / m_max) weit, jede Masse bis m_max steht also innerhalb von s. Ein selbsteinstellender Stoßdämpfer hält seine Kraft gleichmäßiger; die Spitze des linearen Dämpfers ist bei gleicher Energie bis zu doppelt so hoch, für die Maschine auf der sicheren Seite. `verdicts` beurteilt je Achse in Metern, ohne einen Aufprall zu simulieren, die Energie E = ½ m v² + F_Antrieb · s der Achse bei ihrer höchsten Geschwindigkeit und Motoren mit Spitzenmoment gegen W (`buffer-energy`) und die effektive Masse 2 E / v² gegen den Bereich, für den der Stoßdämpfer gebaut ist (`buffer-mass`, höchstens 1: der größere ihrer Anteile, an der größten Masse oder der kleinsten an ihr). m ist, was die Motoren in der Mitte des Wegs drehen und schieben, ihre Läufer eingeschlossen; an einer Maschine, deren Achsen sich Schlitten teilen (Lineardelta), liegt alles auf einem Stoßdämpfer, auf der sicheren Seite.

Der Dämpfer greift sofort, wenn die Achse berührt, ein Sprung in der Kraft, den ein Teilschritt darüber hinweg bei jedem Kontakt mit einem Fehler integriert (etwa in der dritten Potenz des Teilschritts). Ein Grundschritt, in dem eine Achse die Fläche eines Anschlags überqueren kann (die, auf die sie zufährt, liegt näher als zwei Schritte bei ihrer Geschwindigkeit) oder der in einem Anschlag beginnt (`HardStop::met_within`), bekommt 16-mal feinere Teilschritte (`mech::STOP_SUBSTEPS`, `Machine::substeps_wanted`), an jeder Maschine mit Anschlägen: Gelenke, Schlitten, Wagen, die Fahrwerke und das Hubwerk des Krans, die Winden der Seilroboter, Pneumatikzylinder. Eine Achse, die in einem Anschlag ruht, wird die ganze Zeit feiner geteilt: Dass der einfache Schritt den steifen Kontakt dort hält, ist nicht für jede Maschine gezeigt. Für einen Pneumatikzylinder ist es das (die Konfiguration wird sonst abgelehnt), und Zylinder ruhen die meiste Zeit in ihren Anschlägen. Bei ihnen wird deshalb nur geteilt, wo der Anschlag greift oder loslässt (`HardStop::substeps_at_the_face`): Der Zyklus der Pneumatikachse läuft damit 7-mal so schnell, mit denselben Ergebnissen bis auf 5e-5. Der Oberarm des Palettierers, der in seinen Anschlag schwingt, behält seine Energie über 10 s auf 5,3e-9 J von 2,8 mJ (vorher 1,3e-5 J); jede Maschine und Maschinendatei, aus der Ruhe nahe einem Achsende in einen Anschlag gedrückt, behält sie auf höchstens 6e-7 der Arbeit des Drückens (`a_machine_driven_into_a_stop_keeps_its_energy`; ohne die Teilung bis 2e-4, die Kniehebelpresse). Von den Standardzyklen trifft nur der der Pneumatikachse auf Anschläge (ihre Zylinder enden daran); die anderen werden nicht geteilt.

## Antrieb und Motor

Quelle: [`drive.rs`](../../crates/sim-components/src/drive.rs). Ein Antrieb je Motor; alle haben dieselben Einstellungen. Die Regelkreise schließen über den eigenen Geber des Motors.

### Wicklung

Der Motor ist eine einzige Ersatzwicklung mit Widerstand R, Induktivität L und der Gegen-EMK des drehenden Rotors:

```text
L · di/dt = u − R · i − k_e · ω
τ         = k_t · i − T_Fe(ω)
```

k_e = k_t in SI-Einheiten (`effects.back_emf` aus: k_e = 0). T_Fe ist das Schleppmoment der Eisenverluste an der Welle, 0 ohne `effects.iron_loss` ([Eisenverluste](#ergänzungen-des-motormodells-vom-14-november-2026)); mit Feldschwächung kommt zu k_t i das Reluktanzmoment, mit `effects.magnet_temperature` skalieren beide Konstanten mit dem Fluss der Magnete. In jedem Grundschritt wird die Spannung u (und der Widerstand R bei der Temperatur, mit der der Schritt beginnt) gehalten, und der Strom wird zusammen mit der Mechanik integriert (siehe [Integrator](#integrator)), mit ω, der Motordrehzahl in jeder Stufe der Integration:

```text
di/dt = (u − R · i − k_e · ω) / L           im integrierten Zustand, mit dem Moment k_t · i(t) an der Welle
E_el  = ∫ u · i dt                           elektrische Energie des Schritts; P = E_el / dt, negativ, solange der Motor zurückspeist
E_cu  = ∫ R · i² dt,   W = ∫ τ · ω dt         Kupferverluste und Wellenarbeit des Schritts
```

Mit eingeschalteter Gegen-EMK ist in jedem Augenblick u · i = R i² + d(½ L i²)/dt + τ · ω + T_Fe ω (auch bei Sättigung, siehe unten), elektrische Energie, Kupferverluste, gespeicherte Energie der Wicklung und Arbeit an der Welle schließen sich also bis auf den Fehler der Integration (die [Energiebilanz](#energiebilanz) prüft es). Vor dem 12. November wurde der Strom über einen Grundschritt exakt mit der Drehzahl an dessen Anfang gerechnet, seine Leistung nach der Trapezregel genommen, und die Mechanik drehte unter dem Moment des Stroms am Ende des Schritts. Dieses gehaltene Moment war ein numerischer Phasenvorsprung von einem halben Schritt: An ungedämpften elastischen Konfigurationen brachte er 3 bis 5 % der Einspeisung in die Mechanik, und an gedämpften verdeckte er einen Teil des Schwingens (Spitzenmoment des Motors am T-Portal in der Standardkonfiguration 3 % niedriger, an der Einzelachse 8 %; siehe [PROGRESS](../development/PROGRESS.md)).

Annahmen: keine drei Phasen, keine PWM, keine Totzeit des Umrichters. Feldschwächung (die Wicklung als q-Achse eines d-q-Modells) und Eisenverluste sind eigene Effekte, unten ([Feldschwächung](#feldschwächung)). Unterhalb des Stromregelkreises gibt es nichts.

### Sättigung des Moments

`effects.torque_saturation`: Die Drehmomentkonstante fällt mit dem Quadrat des Stroms auf `torque_constant_at_max_current_nm_a` bei `max_current_a`:

```text
τ = k_t · i · (1 − s · min(1, (i / i_max)²)),      s = 1 − k_t,max / k_t
```

Der Stromsollwert ist die Umkehrung dieser Kurve, auf `max_current_a` begrenzt (Newton-Verfahren von unten; exakt bis auf die Rundung). Der Motor gibt also das geforderte Moment, bis zu seinem Maximalmoment bei seinem Maximalstrom. Eine Kurve, die mehr als ein Drittel ihrer Drehmomentkonstante verliert (s > 1/3), fällt schon vor dem Maximalstrom wieder ab; der Sollwert bleibt dann am Scheitel der Kurve stehen, i_max / sqrt(3 s).

Die Konstante der Gegen-EMK fällt mit der Drehmomentkonstante: e = k_e · ω · (1 − s · min(1, (i / i_max)²)). Die elektrische Leistung u · i ist dann Kupferverlust plus Wellenleistung, mit Sättigung wie ohne.

**Eine eigene Konstante der Gegen-EMK.** `drive.back_emf_constant_v_s_rad` (optional; fehlend oder 0: gleich der Drehmomentkonstante, das Verhalten der mitgelieferten Konfigurationen) ist die gedruckte Spannungskonstante des Herstellers im Maßstab der einen Wicklung (√3 mal die Konstante des Effektivwerts der Leiterspannung, wie `catalog` sie umrechnet). Die Servowicklung hat dann k_e ≠ k_t: Die Wicklungsgleichung, die Vorsteuerung der Gegen-EMK im Stromregelkreis, die Spannungsgrenzen (`voltage_limited_current`, `d_current_for` und `field_weakened_torque` der Feldschwächung) und die Leistung u · i des Zwischenkreises nehmen k_e, das Moment bleibt k_t i. Die elektrische Leistung ist dann Kupferverlust plus Wellenleistung plus (k_e − k_t) · i · ω (mal den Faktoren für Sättigung und Magnete, die beide Konstanten teilen). Ein wirklicher Motor hat eine Flussverkettung: Die beiden gedruckten Konstanten unterscheiden sich, weil sie getrennt gemessen werden, die Spannungskonstante im Leerlauf mit kalten Magneten (etwa 20 °C), die Drehmomentkonstante am Bemessungspunkt mit warmen Magneten (ihr Fluss fällt um etwa 0,1 % je Kelvin) und mit den von der Welle abgezogenen Eisenverlusten und der Sättigung der Last. (k_e − k_t) · i · ω ist deshalb kein Verlust, den der Motor hat, sondern die Buchführung des Modells, beide Konstanten zugleich zu nehmen: die Spannungsseite (vorsichtig für die Spannungsgrenzen) und die Momentenseite, jede wie gedruckt. Der Antrieb bucht es als `Drive::emf_loss` (die Energien der Wicklung je Schritt abzüglich Kupfer, Welle und gespeicherter Energie, exakt), und die Energiebilanz zeigt es als Zeile `emf.<motor>` neben den Kupferverlusten, wo eine Konstante getrennt von k_t gesetzt ist oder die Eisenverluste die Welle bremsen (die Leistung dieses Schleppmoments steht in derselben Zeile); der Anteil der Konstanten hat das Vorzeichen von i ω: treibend positiv (er steht dann grob für die Eisenverluste), bremsend negativ, die Wicklung gibt (k_e − k_t) |i| ω mehr zurück, als die Welle gibt, was kein wirklicher Motor tut; über einen Zyklus ist dieser Anteil (k_e / k_t − 1) mal die Nettoarbeit der Welle (`sim-cli analyze single-axis --set drive.back_emf_constant_v_s_rad=0.5175 --set effects.iron_loss=false`, k_e 15 % über k_t: 11,34 J von 90,50 J Einspeisung, die Bilanz schließt auf 2e-9 davon). Das Wicklungsmodell erwärmt es nicht (die Bemessungsübertemperatur des Katalogs enthält die wirklichen Verluste schon). Ein Schrittmotor behält eine Konstante für beides, und ein Asynchronmotor hat keine: Der Schlüssel wird nur für den Servomotor gelesen. Test: `drive::tests::a_back_emf_constant_apart_from_the_torque_constant_costs_voltage_and_books_the_difference` (k_e 0,5, k_t 0,45, R 4 Ω: 2,25 N m bei 340 rad/s an 190 V, wo gleiche Konstanten 4,1625 N m geben; 100 rad/s bei 2 A nehmen 116 W auf = 16 W Kupfer + 90 W Welle + 10 W Verlust).

### Erwärmung der Wicklung

`effects.winding_heating`: eine thermische Masse. ϑ ist die Übertemperatur der Wicklung über ihrer Umgebung.

```text
R(ϑ)     = R · (1 + 0.0039 · ϑ)                          Kupfer
I_rated  = motor.rated_current_a
P_rated  = R(ϑ_rated) · I_rated²                              mit effects.iron_loss: R(ϑ_rated) · I_0², I_0 = motor.stall_current_a
dϑ/dt    = ( ϑ_rated · (P_cu + P_Fe) / P_rated − ϑ ) / τ_th     P_cu = E_cu / dt, das mittlere R(ϑ) · i² des Schritts
```

P_Fe ist die Wärme der Eisenverluste ([Eisenverluste](#ergänzungen-des-motormodells-vom-14-november-2026), ohne sie 0). Beim Bemessungsstrom stellt sich die Wicklung auf `rated_temperature_rise_k` ein; mit den Eisenverlusten im Stillstand beim Stillstandsstrom und bei Bemessungsdrehzahl beim Bemessungsstrom. Der wärmere Widerstand gilt in der Wicklungsgleichung oben. Ein abgeschalteter Antrieb hat keinen Strom, seine Wicklung kühlt also nach derselben Gleichung mit P_cu = 0 ab: ϑ fällt alle τ_th um den Faktor e (`a_disabled_winding_cools_by_the_exponential`). Einmal je Grundschritt gerechnet (explizites Euler-Verfahren; mit dt / τ_th von 3,5e-8 ist sein Fehler weit unter allem, was sich zeigt). Die thermische Zeitkonstante beträgt eine halbe Stunde, ein simulierter Zyklus erwärmt die Wicklung also kaum; die Analyse gibt deshalb die Übertemperatur an, auf die sich die Wicklung *einstellen* würde (siehe [Größen der Analyse](#größen-der-analyse)).

Annahmen: Wärme aus Kupferverlusten und, mit `effects.iron_loss`, aus Eisenverlusten; die Umgebung hat eine feste Temperatur; kein Gehäuse, keine zweite thermische Masse (siehe aber die drei Knoten unten); die Drehmomentkonstante ändert sich nicht mit der Temperatur (siehe aber die Magnettemperatur unten).

### Thermische Knoten des Motors

`effects.motor_thermal_nodes` (in den mitgelieferten Konfigurationen aus; als aus gelesen, wo eine Konfiguration keinen Schalter hat): drei Knoten, die Wicklung ϑ_w, Ständer und Gehäuse ϑ_h und die Umgebung, als zwei Wärmekapazitäten in einer Kette. Die Widerstände ergeben zusammen den des Modells mit einem Knoten, R = ϑ_rated / P_rated, und die Wärmekapazitäten auch, C = τ_th / R; die Wicklung hat den Anteil s = `motor.winding_resistance_share` des Widerstands und die Zeitkonstante τ_w = `motor.winding_time_constant_s` gegen das Gehäuse (beide `[estimate]`: Siemens veröffentlicht je Motor eine thermische Zeitkonstante, das τ_th des Katalogs):

```text
R_w = s · R            C_w = τ_w / R_w
R_h = (1 − s) · R      C_h = C − C_w = (τ_th − τ_w / s) / R          τ_w < s · τ_th, sonst wird die Konfiguration abgelehnt
τ_w · dϑ_w/dt               = s · P_cu · R − (ϑ_w − ϑ_h)
(τ_th − τ_w / s) · dϑ_h/dt  = (ϑ_w − ϑ_h) / s − ϑ_h / (1 − s)
```

Der stationäre Zustand ist ϑ_w = P · (R_w + R_h), der des Modells mit einem Knoten, und ϑ_h = P · R_h: Die eingeschwungene Übertemperatur, die die Analyse angibt und `motor-thermal` beurteilt, ist die der Wicklung und ändert sich nicht; die Analyse gibt daneben die eingeschwungene Übertemperatur des Gehäuses an (`MotorLoad::housing_rise`). Unterwegs erwärmt sich die Wicklung viel schneller als der eine Knoten: Mit s = 0,25, τ_w = 60 s, τ_th = 1800 s steht sie bei einem Verlust, der sich auf 100 K einstellt, nach 60 s bei 16,2 K (ein Knoten: 3,3 K) und nach 1800 s bei 78,3 K (ein Knoten: 63,2 K). Eine warm gestartete Wicklung (`start_temperature_rise_k`, der Warmstart) beginnt mit ihrem Gehäuse dort, wo diese Übertemperatur es einstellt. Das Modell mit einem Knoten bleibt der Ersatz bei ausgeschaltetem Schalter.

Test: `three_thermal_nodes_settle_at_the_sum_of_the_resistances_and_step_as_by_hand` (drive.rs; die Sprungantwort aus ihren beiden Eigenwerten, −7,36e-4 und −1,935e-2 1/s, bei 60 s und 1800 s, und der stationäre Zustand 100 K / 75 K).

### Stromregler

In jedem Grundschritt:

```text
i_meas   = i + noise
e_i      = i(τ_cmd) − i_meas                       i(τ): τ / k_t, oder die Umkehrung der Sättigungskurve
u_wanted = K_pi · e_i + I_i + e                    der Antrieb addiert die Gegen-EMK e, die er bei seiner gemessenen Drehzahl ω_f erwartet:
                                                   e = k_e · ω_f · (1 − s · min(1, (i / i_max)²)), gesättigt (unten) beim
                                                   Strom i der Wicklung am Schrittanfang, nicht dem gemessenen
u        = clamp(u_wanted, −U_q, +U_q)             U_q = sqrt(U_max² − u_d²): die q-Achse bekommt, was die d-Achse vom Spannungskreis lässt
u_applied = u, `drive.current_delay_cycles` Grundschritte später    (effects.drive_delay; ohne 0)
I_i     += (K_pi / T_ni) · e_i · dt                nur solange u nicht begrenzt ist (Anti-Windup)
```

Die d-Achse kommt zuerst. Ihre stationäre Spannung ist u_d = R · i_d − p · ω · L · i, die Reaktanz des q-Stroms mit der Polpaarzahl p (`motor.pole_pairs`; keine Reaktanz, wo die Konfiguration keine angibt) und, mit `effects.field_weakening`, der d-Strom i_d des eigenen Modells der Wicklung (unten). Ohne Feldschwächung ist i_d = 0, und die Wicklung erfüllt höchstens (R i + k_E ω)² + (p ω L i)² ≤ U_max² (die Spannungsgrenze des Drehmoment-Drehzahl-Diagramms, `DriveParams::voltage_limited_current`; die Testwicklung mit kt = kE = 0,45, R = 4 Ω, L = 10 mH, 4 Polpaaren und 190 V hat 3,474 N m bei 300 rad/s, 2,709 bei 330 und 1,956 bei 360, wo das reaktanzfreie R i + k_E ω ≤ U bei 300 die 4,275 der Stromgrenze gab), und das Bremsen mit Spitzenmoment wird auf dem Strom gehalten, den dieser Kreis zulässt (darüber kann die q-Spannung der Gegen-EMK nicht entgegenwirken, und der Strom läuft davon). Über der Drehzahl, bei der k_E ω allein U übersteigt, lässt der Kreis (k_E ω − R i)² + (p ω L i)² ≤ U² ein Intervall von Bremsströmen; sein kleineres Ende ist der Strom, den die Dioden des Umrichters erzwingen (`forced_braking_current`) und den der Antrieb mit `effects.torque_limit` nicht unterschreitet; wo der Kreis keinen lässt, der nächste Strom R k_E ω / (R² + (p ω L)²) (Test `braking_above_the_back_emf_equal_to_the_voltage_solves_the_voltage_circle`: 3,9743 bis 12,7267 A bei 450 rad/s, der Stromregler schwingt sich auf den kleineren ein). Mit Feldschwächung folgt der d-Strom seinem Sollwert mit der Spannung, die ihn bewegt und die zuerst im Kreis gehalten wird (d-Achse zuerst), und der q-Sollwert bleibt auf den Sollwerten innerhalb des Kreises des Strangstroms, i_q,ref² + i_d,ref² ≤ min(Motor, Maximalstrom des Antriebs)², mit dem d-Sollwert und nicht dem vorhandenen d-Strom, wie ein Antrieb seinen Stromsollwertzeiger begrenzt (Test `the_current_circle_holds_the_q_reference_with_the_d_reference`: Antrieb mit 5 A, d-Strom −2 A, q-Sollwert 5 A im Stillstand, wo der d-Sollwert 0 ist, und 4,1922 A bei 500 rad/s, wo er −2,725 A ist; aus dem d-Strom nach dem Verzugsanteil des Zyklus waren es 4,7512 und 4,5092 A). Die Ströme selbst folgen über den Stromregler und können über dem Kreis stehen, während der Antrieb bei vollem Strom in die Feldschwächung geht: Die Einzelachse mit dem 1FK2205-4AF bei 200 m/s² auf 2 m/s (`sim-cli run single-axis --motor 1FK2205-4AF --set axis.x.max_acceleration_m_s2=200 --set axis.x.max_velocity_m_s=2 --set axis.x.max_jerk_m_s3=1e6 --move 0.9`, der Fall des Audits) erreicht 10,944 A gegen die 10,9 A des Antriebs, 0,41 %, 8,75 ms lang darüber zwischen 0,0226 und 0,0332 s (439 bis 645 rad/s); mit dem Kreis aus dem d-Strom erreichte sie 10,980 A, 0,74 %. Was bleibt, ist der Nachlauf des q-Reglers hinter seinem fallenden Sollwert (der d-Sollwert wächst mit der Drehzahl, der q-Sollwert fällt mit bis zu 270 A/s): mit doppelter Stromverstärkung (`drive.current_kp_v_a` 80) 10,926 A, 0,24 %. Ohne Feldschwächung steht der q-Sollwert auf dem Kreis still, und der q-Strom überschwingt ihn beim Beschleunigen um höchstens 0,03 % und beim Bremsen um 0,2 %. `motor.<id>.voltage` ist für jede Motorart die Amplitude des Raumzeigers der Strangspannung: Die Zeiger des Asynchron- und des Schrittmotors sind Strangamplituden, der des Servomotors (u, u_d), in den Einheiten der Wicklung vom Dreifachen des Effektivwerts der Strangspannung, wird mit sqrt(2) / 3 multipliziert (ein Zwischenkreis U gibt höchstens sqrt(3/2) · U, das ist U / sqrt(3) am Strang).

U_max ist sqrt(3/2) mal `drive.bus_voltage_v`, mit `effects.dc_link` sqrt(3/2) mal die augenblickliche Zwischenkreisspannung, mit ausgeschaltetem `effects.voltage_limit` unbegrenzt; mit `drive.overmodulation` beides mal dem Faktor für Blockbetrieb unten. Der Faktor: Die eine Wicklung führt den Effektivwert I des Strangstroms, und u · i ist die Leistung aller drei Stränge, 3 · U_phase · I, u ist also das Dreifache des Effektivwerts der Strangspannung. Ein Zwischenkreis U gibt eine Strangamplitude von U / sqrt(3), das ist als Effektivwert U / sqrt(6), und 3 / sqrt(6) = sqrt(3/2). `drive.bus_voltage_v` ist die Zwischenkreisspannung selbst, und die Energiebuchführung des Zwischenkreises unten arbeitet unskaliert mit ihr. Mit K_pi = L / T und T_ni = L / R folgt der Strom seinem Sollwert mit der Zeitkonstante T (0,25 ms in den Standardkonfigurationen).

**Übermodulation** (`drive.overmodulation`, ein Schlüssel des Antriebs, in den mitgelieferten Konfigurationen aus und auch, wo er fehlt). Der Umrichter geht in den Blockbetrieb (Rechteckbetrieb), und das Modell hebt die Spannungsgrenze auf die Grundschwingung des Rechtecks an, ohne seine Oberschwingungen:

```text
U_max = g · sqrt(3/2) · U_dc       g = 2 sqrt(3) / π = 1.10266   Drehstrombrücke (Servo, Asynchron): 2 U / π des Blockbetriebs durch U / sqrt(3)
                                   g = 4 / π                     die H-Brücken eines Schrittmotors: das Rechteck ±U durch U
```

Sie wirkt überall, wo die Spannungsgrenze wirkt: im Stromregler, im d-Strom der Feldschwächung, in der Spannungsgrenzkurve des Drehmoment-Drehzahl-Diagramms. Der lineare Abfall der [Drehmoment-Drehzahl-Kennlinie](#drehmoment-drehzahl-kennlinie) gilt an der sinusförmigen Grenze, U_max / g; bei der angehobenen Spannung verschieben sich seine beiden Drehzahlen wie bei jeder anderen Spannung. Test: `overmodulation_raises_the_voltage_limit_to_the_six_step_fundamental` (440 rad/s, e = 198 V, R = 4 Ω an 190 V Wicklungsspannung: (190 · 1,10266 − 198) / 4 = 2,87625 A, 1,29431 N m, wo die sinusförmige Grenze keinen lässt).

**Erzwungener Bremsstrom.** Ohne Feldschwächung und mit `effects.torque_limit` fordert der Antrieb beim Bremsen über der Drehzahl, bei der k_E ω allein U_max übersteigt, nicht weniger als den Strom, den die Dioden des Umrichters erzwingen (`forced_braking_current`):

```text
i_forced = (R e − sqrt(a U² − x² e²)) / a,     e = k_E |ω|, x = p |ω| L, a = R² + x²     0, solange e ≤ U
i_forced = R e / a                              wo a U² < x² e² (der Kreis lässt keinen Strom)
```

höchstens den Maximalstrom des Motors; ein Sollwert, der weniger bremst oder treibt, wird in Richtung der Drehzahl auf −i_forced gesetzt.

### Drehzahlregler

In jedem Drehzahlreglertakt T_v:

```text
ω_raw    = (encoder − encoder_before) / T_v        oder die wahre Drehzahl bei idealem Geber
ω_f     += α_v · (ω_raw − ω_f)                     α_v = 1 − exp(−T_v / velocity_filter_s); 1 bei ausgeschaltetem Filter
ω_cmd    = K_v · e_pos + w_v · (ω_set + α_set · t) Drehzahlsollwert, zwischen den Profiltakten interpoliert
e_ω      = ω_cmd − ω_f
τ_wanted = K_p · e_ω + I_ω + w_τ · τ_ff + τ_fr(ω_set + α_set · t)
                                                   PI-Anteil und Vorsteueranteil sind die Signale
                                                   motor.<id>.torque_feedback und .torque_feedforward
τ_filt  += α_τ · (τ_wanted − τ_filt)               Filter des Momentensollwerts
τ_notch  = notch(τ_filt)                           mit effects.notch_filter
τ_cmd    = clamp(τ_notch + τ_inj, Momentenbereich bei ω_f), `drive.velocity_delay_cycles` Drehzahlreglertakte später
                                                   (effects.drive_delay; τ_inj ist die Testaufschaltung der Analyse, sonst 0)
I_ω     += (K_p / T_n) · e_ω · T_v                 außer wo das weiter in die Grenze drückt (Anti-Windup)
```

### Stromgrenze des Antriebs

`effects.drive_current_limit` (in den mitgelieferten Konfigurationen an): Der Antrieb gibt nicht mehr als seinen maximalen Ausgangsstrom `ratings.drive_max_current_a` (ein mit Namen genannter Antrieb setzt ihn). Der Momentenbereich des Drehzahlreglers oben wird auf das Moment dieses Stroms eingeengt, wo es unter dem des Motors liegt:

```text
torque range = [low, high] ∩ [−τ(I_drive), +τ(I_drive)]      τ(i) = k_t · i · (1 − s · min(1, (i / i_max)²)), die Sättigungskurve
```

Der Stromsollwert i(τ_cmd) bleibt so innerhalb von min(Motor, Maximalstrom des Antriebs), und der Integrator des Drehzahlreglers hält an, solange der Sollwert auf der Grenze liegt, dasselbe Anti-Windup wie an der Grenze des Motors; ebenso bei ausgeschaltetem `effects.torque_limit`. Ein Zyklus, der mehr verlangt, als der Antrieb gibt, zeigt es dann: Die Achse beschleunigt mit dem, was der Strom des Antriebs hergibt, a = (k_t · I_drive · i / r − F_friction) / m_total, bleibt hinter ihrem Plan zurück und holt später auf. `drive-peak-current` beurteilt den Strom, den der Drehzahlregler verlangt (i(τ_demand), unter Sättigung höchstens der Maximalstrom des Motors), ein an der Grenze des Antriebs gehaltener Zyklus besteht sie also nicht, wie einer an der Grenze des Motors `motor-peak` nicht besteht. Die Forderung, die ein Schleppfehler aufgebaut hat, kann dann auch `motor-peak` durchfallen lassen. Ohne den Grenzwert oder bei ausgeschaltetem Effekt wird nichts gehalten, und der Maximalstrom des Antriebs wird nur beurteilt. `check_limits` (die Warnung, dass die Achsgrenzen mehr von einem Motor verlangen, als er hat) nimmt ebenfalls das Moment dieses Stroms, wo es unter der Kennlinie liegt.

Tests: `the_drive_current_limit_holds_the_torque_to_the_lower_of_motor_and_drive` (drive.rs: 5 A bei 0,45 N m/A halten 3,8 N m auf 2,25 N m; 10,9 A lassen die 3,8 des Motors), `a_move_held_at_the_drive_current_limit_accelerates_at_the_hand_calculated_rate` (Einzelachse, 0,5 A: a = (0,225 · 250 − 15) / 6,125 = 6,735 m/s²; mit dem Motor bei 0,18 N m, unter dem Antrieb, 4,898 m/s²; der mitgelieferte Zyklus besteht bei 70 % seines Spitzenstroms `drive-peak-current` nicht und bleibt weiter zurück).

### Überlast des Antriebs

`effects.drive_overload` (in den mitgelieferten Konfigurationen aus; als aus gelesen, wo eine Konfiguration keinen Schalter hat): SINAMICS-Antriebe geben ihren Maximalstrom nur kurze Zeit und gehen dann auf ihren Grundlaststrom zurück. Seit dem 14. November 2026 hat das Abbild zwei Knoten, wie die Leistungsteile von SINAMICS einen langsamen Kühlkörper und die schnellen Chips darauf modellieren: x = x_s + x_c, x_s' = ((1 − w) q − x_s) / τ_drive, x_c' = (w q − x_c) / τ_c, q = (i / I_rated)², w = `ratings.drive_chip_share` und τ_c = `drive_chip_time_constant_s` (`[estimate]`, 0,3 und 1 s; w = 0 ist der eine Knoten unten). Die Abschaltschwelle wird r² − (r² − 1) ((1 − w) exp(−t_max / τ_drive) + w exp(−t_max / τ_c)); `repeating_peak` wiederholt jeden Knoten für sich. Handrechnung: `the_two_node_overload_image_trips_after_the_hand_calculated_time` (3-A-Modul, 9 A für 0,25 s: Schwelle 1,66914, bei 6 A aus der Bemessungslast nach 0,8203 s, wo ein Knoten 0,6811 s braucht). Der Antrieb führt ein thermisches Abbild seines Leistungsteils (i²t), in jedem Grundschritt exakt gerechnet mit dem Effektivwert i des Strangstroms (mit Feldschwächung die Hypotenuse aus q- und d-Strom):

```text
x' = ((i / I_rated)² − x) / τ_drive            x = 1 bei gehaltenem Bemessungsstrom
trip = r² − (r² − 1) · exp(−t_max / τ_drive)   r = I_max / I_rated: der Maximalstrom aus der Bemessungslast für t_max
x ≥ trip  → limit = I_base, bis wieder x ≤ 1
```

I_rated, I_max und I_base sind `ratings.drive_rated_current_a`, `drive_max_current_a` und `drive_base_load_current_a` (ein mit Namen genannter Antrieb setzt sie: Der Grundlaststrom eines S120 Motor Module ist der des Katalogs, etwa das 0,85-Fache seines Bemessungsstroms; Siemens veröffentlicht für den S210 keinen, darum wird das 0,85-Fache seines Bemessungsstroms genommen, `[estimate]`); τ_drive = `drive_overload_time_constant_s` und t_max = `drive_max_current_time_s` sind `[estimate]` (10 s und 0,25 s in den mitgelieferten Konfigurationen: Die Lastspiele von Siemens stehen nicht in den Katalogdateien). Solange er abgeregelt ist, wird der Momentenbereich des Drehzahlreglers auf das Moment von I_base eingeengt, wie bei der Stromgrenze des Antriebs oben.

`drive-overload` beurteilt die Spitze des Abbilds, wenn sich der Zyklus lange wiederholt, gegen die Abschaltschwelle. Das Abbild ist linear in seinem Anfang: Eines, das bei x₀ beginnt, liegt zu jedem t um (x₀ − x_start) · exp(−t / τ) über dem des gemessenen Durchlaufs, und der Anfang, zu dem ein sich wiederholender Durchlauf zurückkehrt, ist x₀ = f / (1 − exp(−T / τ)), mit f = x_end − x_start · exp(−T / τ), dem, was der Durchlauf hinzugefügt hat (`analysis::repeating_peak`; einmal je Millisekunde abgetastet). Wo das Abbild im Durchlauf abgeregelt hat, war der Antrieb nicht mehr linear; die Prüfung besteht dort ohnehin nicht.

Tests: `a_step_at_twice_the_rated_current_clamps_after_the_hand_calculated_time` (drive.rs: 3 A Bemessung, 2,6 A Grundlast, 9 A für 0,25 s, τ = 10 s: Schwelle 1,19752; 6 A aus dem kalten Zustand werden nach −10 s · ln(1 − 1,19752 / 4) = 3,558 s auf 2,6 A begrenzt, und das Abbild ist nach weiteren 5,842 s wieder bei 1), `the_overload_image_of_a_repeated_cycle_peaks_at_the_hand_calculated_level` (1,5 I_rated gehalten: 2,25; 2 I_rated für 0,5 s von 1 s: 2,04999).

w_v und w_τ sind die Faktoren der Vorsteuerung (0 bei ausgeschaltetem Schalter). Das Kerbfilter ist ein Biquad mit der Mittenfrequenz `notch_frequency_hz` und Q = Frequenz / Bandbreite.

**Stabilitätsreserven.** `Drive::torque_injection` ist ein Testmoment d, das vor der Grenze zu τ_notch addiert wird; die Messfunktion eines Antriebs arbeitet ebenso. Während die Maschine eine Lage hält (die Startlage und jede Lage, an der der Zyklus hält, unten), gibt ein Sinus d an einem Motor die Antwort u = τ_notch des Reglers und das wirkende Moment e = u + d, beide über ganze Perioden mit Sinus und Kosinus im Drehzahlreglertakt korreliert (mindestens 0,1 s Einschwingen, 0,1 s Messen). Dann ist L = −U / E der Frequenzgang des offenen Kreises an diesem Motor, mit allem darin: Drehzahlfilter, PI, Momentenfilter, Verzögerungen, Stromregler, die elastische Mechanik (die Regelkreise der anderen Motoren geschlossen) und der Lageregler darum herum; und |S| = |E| / |D| = 1 / |1 + L|. `analysis::loop_margins` folgt der Phase von L längs der Frequenzachse ohne Sprünge und verschiebt sie um ganze Umdrehungen, so dass sie beim ersten Durchtritt der Verstärkung zwischen −360° und 0° liegt (ohne Durchtritt: beim niedrigsten Punkt zwischen −270° und 90°). Daraus liest sie, in log |L| und Phase zwischen den Punkten interpoliert, die Phasenreserve 180° + ∠L bei jedem Durchtritt der Verstärkung (die kleinste zählt; negativ: instabil) und die Spitze von |S|. Die Stabilität ist eine Nyquist-Zählung der Durchtritte durch die negative reelle Achse (die Phase durch −180° oder ein ungerades Vielfaches) jenseits von −1, |L| > 1: Ein fallender ist ein Umlauf um −1, ein späterer steigender hebt den letzten noch nicht aufgehobenen fallenden auf. Die Zählung beginnt mit der Phase 0 bei der Verstärkung des niedrigsten Punkts, wie der kleine Kreis der Nyquist-Kurve um s = 0 die Phase je Integrator um −90° dreht, ein Kreis, dessen Integratoren unterhalb des gemessenen Bereichs über −180° hinaus nacheilen, zählt diesen Durchtritt also auch. Der Kreis ist stabil, wenn kein fallender Durchtritt übrig bleibt. Die Amplitudenreserve ist −20 log |L| am ungünstigsten nicht aufgehobenen fallenden Durchtritt: Die mit |L| < 1 (in der Praxis über dem Durchtritt der Verstärkung) geben eine positive Reserve, ein mit |L| > 1 übrig gebliebener eine negative (L umläuft −1, instabil). Ein fallender Durchtritt jenseits von −1, den ein steigender aufhebt (die Phase unter dem Durchtritt der Verstärkung über −180° hinaus und zurück gedreht), ist die bedingt stabile Art: Gefährlich wäre dort eine sinkende Verstärkung, und die Reserve dafür wird nicht angegeben. Ein Punkt, an dem die Momentengrenze erreicht wurde oder an dem sich der Kreis von selbst bewegte (was an e weder der aufgeschaltete Sinus noch eine Konstante ist, ist im Effektivwert größer als die Aufschaltung), ist keine Messung von L: Er ist NaN, die Reserven sind ungültig und NaN (`LoopMargins::valid`, `stable`); `sim-cli margins` sagt `FAIL` bei einem ungültigen oder instabilen Kreis. Tests: `margins_are_signed_and_say_an_unstable_loop_is_unstable` (L = ωc e^(−jωτ) / (jω): 100 Hz, 0,5 ms: 72°, 13,979 dB; 200 Hz, 0,5 ms: 54°, 7,959 dB; 300 Hz, 1 ms: −18°, −1,584 dB; 400 Hz, 1 ms: −54°, −4,082 dB), `a_conditionally_stable_loop_is_stable` (L = K (1 + s/a)² / (s (1 + s/b)² (1 + s/c)), a, b, c = 2π · 300, 30, 3000 Hz: stabil bei K = 3e5, 6,1e5, 1,2e6 mit 30,7°, 41,6°, 42,4°), `a_lead_with_positive_phase_at_the_first_point_keeps_its_phase_margin` (ein voreilender Kreis vom Typ 0: 24,0° bei 1516 Hz, nicht −336°), analysis; `an_unstable_velocity_loop_is_reported_unstable` (Einzelachse mit 0,3 N m s/rad), axis. `velocity_loop_margins` tut das für jeden Motor an 60 Punkten von 10 Hz bis zu einem Viertel des Drehzahlreglertakts (2 kHz), und wo bei 10 Hz |L| < 1 ist (der Durchtritt der Verstärkung unter dem Band: ein Kreis mit weichem Getriebe von wenigen Hertz), im selben Abstand weiter nach unten, bis |L| > 1 ist, bis 1 Hz, dazu die Resonanzen der Maschine in der Startlage (`Machine::modes`) in diesem Band, dazu, in bis zu 8 Runden, die geometrische Mitte je zweier Nachbarn, deren Antwort sich um mehr als 30° dreht oder um mehr als 3 dB ändert und die mehr als 0,1 % auseinanderliegen (`refinement`), jeden Punkt in einer eigenen Simulation aus einer eingeschwungenen Momentaufnahme, mit einem Zehntel des eigenen Bemessungsmoments jedes Motors, für die Konfiguration und für jeden Wert aus `[bounds]` an seiner unteren und an seiner oberen Grenze (`sim-cli margins MACHINE [--bands]`). Nicht jeder dieser Punkte wird gemessen (seit dem 22. Dezember 2026, `loop_search`): Eine Reserve liest sich zwischen zweien oder dreien von ihnen ab, darum schätzt zuerst ein Gleitsinus von 0,2 s mit derselben Amplitude die ganze Antwort (das Verhältnis der Fourier-Integrale von −u und e über die Aufzeichnung; unter dem Band berichtigt um das, was die Schätzung der Konfiguration, wie sie ist, danebenlag), und nur die Punkte werden gemessen, von denen die Schätzung mit mindestens 2 dB und 15° Raum für ihren Fehler sagt, dass sie eine Reserve bestimmen könnten, darunter beide Enden jedes Durchtritts der Verstärkung, bei denselben Frequenzen; wo die gemessenen Punkte einen größeren Fehler zeigen, wächst der Raum auf das 1,5-Fache davon, und über 6 dB oder 40° wird der Kreis ganz gemessen. Zwei Kreise, deren Momente in diesem Gleitsinus nie um mehr als 1e-4 seiner Amplitude auseinanderliegen, werden einmal gemessen (eine Grenze, die ein Motor nicht spürt, durch Symmetrie gleiche Motoren). Die Reserven sind die der ganzen Antwort (`a_few_points_give_the_margins_of_*`, control). Der Frequenzgang der Regelkreise in der App und `velocity_loop_responses` messen jeden Punkt. Die Drehzahlverstärkungen aller drei Konfigurationen wurden damit gewählt (siehe das [Benutzerhandbuch](benutzerhandbuch.md#regler-einstellen-und-input-shaping-nutzen)). Die Messung läuft mit ausgeschaltetem `effects.gearbox_efficiency`: Im Stillstand wirkt die Ausblendung des Wirkungsgrads mit der übertragenen Leistung (η^tanh(P / 0,5 W)) als großer Dämpfer auf das kleine Testmoment und würde den Kreis verdecken. `gearbox_drag`, `gearbox_lost_motion` und `motor_stiction` sind darin aus demselben Grund aus (seit 24. Dezember 2026): Im Stillstand dämpfen sie das Testmoment, nicht die fahrende Achse, und an der Riemenachse stünden 81,6° Phasenreserve statt 56,6°. Und sie läuft mit ungerundeten und rauschfreien Motorgebern (`Controller::unrounded_encoders`), die Drehzahl weiterhin deren Differenz je Drehzahlreglertakt: Über einigen hundert Hertz bewegt das Testmoment den Motor um weniger als ein Inkrement (die 3 N der Moverstrecke ihre 1,05 kg bei 1,6 kHz um 0,03 µm gegen Inkremente von 1 µm), und gelesen wurde die Rundung, nicht der Kreis: Die sechs Mover der Moverstrecke gaben mit der Nutzlast 16,3 bis 32,9 dB über die Lagen (13,4 bis 34,7 dB mit ausgeschalteter Kraftwelligkeit, 21,0 bis 26,8 in der Startlage), jeder so, wie er in seinem Inkrement stand, wo der Kreis 17,13 dB hat (16,96 bis 17,29 dB mit der Kraftwelligkeit, ±2 % der Kraft mit dem Ort des Movers in seiner Polteilung, ±0,17 dB), die Linearmotorachse 24,03 dB, 35,07 dB bei ausgeschalteter Welligkeit, wo sie 22,10 dB hat (`the_loop_margins_do_not_read_the_encoder_counts`, control). Ein idealer Geber (`effects.encoder_resolution` aus) täte es nicht: Seine Drehzahl ist die wahre, ohne den Verzug der Differenz um einen halben Takt, und die Moverstrecke läse 11,39 dB. Ohne Durchtritt der Verstärkung im gemessenen Band ist die Phasenreserve NaN (nicht messbar) und die Amplitudenreserve unendlich. Die Reibung nahe dem Stillstand dämpft den Kreis bei dieser Amplitude (die Coulomb-Reibung des Motors ist über 0,5 rad/s geglättet), die Reserven sind bei ausgeschalteter Reibung, wie in einer Konstantfahrt, also niedriger.

**Klappern über ein Spiel.** Innerhalb des Spiels eines Getriebes sieht die Messung den Rotor allein, ohne die Last: Ein dort stabiler Kreis kann mit anliegenden Flanken instabil sein. Dazwischen steigt die Beschreibungsfunktion des Spiels (die Federkraft einer Totzone der halben Breite δ unter einer sinusförmigen Verdrehung der Amplitude A, k (1 − (2/π)(asin(δ/A) + (δ/A)√(1 − (δ/A)²))) für A > δ) von 0 auf die Steifigkeit k der Flanken; wo der Kreis mit anliegender Last bei irgendeiner wirksamen Steifigkeit −1 erreicht, gibt es also eine Amplitude, bei der der Rotor in einem Grenzzyklus von Flanke zu Flanke schwingt: Er klappert. Ob dieser Grenzzyklus erreicht wird und ob er bleibt, ist eine Frage großer Signale, darum entscheidet `analysis::backlash_hammering` sie durch einen Zeitlauf, mit eingeschaltetem `effects.gearbox_backlash`, an der Konfiguration der Messung (Getriebewirkungsgrad aus): Aus der eingeschwungenen Startlage wird zu dem, was der Regler verlangt, ein Sinus vom eigenen Bemessungsmoment des Motors addiert, dessen Frequenz in 0,2 s logarithmisch von 10 Hz bis zu einem Viertel des Drehzahlreglertakts steigt (er führt den Rotor bei jeder Frequenz nacheinander über das Spiel), und dann weggenommen. Der Kreis klappert, wenn in beiden Fenstern von 0,1 s zwischen 0,1 und 0,3 s nach dem Gleitsinus das verlangte Moment im Effektivwert um mehr als das Testmoment der Reservenmessung um sein Mittel schwingt (ein Zehntel des Bemessungsmoments, die Größe, über der ein Punkt als von selbst bewegt zählt), das spätere Fenster mindestens halb so stark wie das frühere (kein abklingendes Schwingen), und wenn derselbe Lauf mit ausgeschaltetem Spiel darunter bleibt (sonst ist das Spiel nicht die Ursache). Angegeben werden die Frequenz (Durchgänge durch das Mittel im späteren Fenster) und die Spitze des verlangten Moments um sein Mittel. `velocity_loop_margins` rechnet das je Motor und Lauf, und `LoopMargins::stable` ist falsch für einen Kreis, der klappert, wie auch immer seine Kleinsignalreserven sind; `sim-cli margins` sagt dann `FAIL` und nennt den Motor auf dem Fehlerstrom („hammers across the backlash at 650 Hz, 0.77 N m“), der Reiter für die Regelkreise in der App in Rot. Ein fallender Gleitsinus löste es nicht zuverlässig aus (er endet bei niedriger Frequenz, wo der Kreis den Rotor hält), ein einzelner Momentenpuls nur manchmal; der steigende löste es in allen acht Varianten aus, die bei 0,08 und 0,1 versucht wurden (Bemessungs- oder Spitzenmoment, ab 10 oder 100 Hz, in 0,05 oder 0,2 s). Test: `the_tool_turn_hammering_across_its_play_is_found_by_the_margins`, Fünfgelenk: Der Kreis seiner Werkzeugdrehung liest bei 0,08 N m s/rad, die Reibung des Rotors an ihrer oberen Grenze von 0,1 N m, innerhalb des Spiels 74,7° und 11,55 dB und klappert bei 690 Hz mit 1,38 N m; mit den 0,05 N m der Konfiguration löst es schon das Testmoment aus, und die Messung ist ungültig, seit das Schleppmoment des Getriebes und das Losbrechen der Welle nicht mehr in ihr sind (24. Dezember 2026). Bei 0,1 klappert er bei 680 Hz; bei den mitgelieferten 0,025 und bei 0,06 nicht. **Die Reserve über das Spiel** (`analysis::play_margin`, `LoopMargins::play_margin_db`, die letzte Spalte von `sim-cli margins`): wie weit die Verstärkung eines Kreises steigen darf, bis er klappern kann. Auch sie ist ein Zeitlauf, darum ist alles in ihr, was der Kreis hat (Stromregler, Totzeiten, Abtastung, die Maschine): Bei der Verstärkung, bei der der Kreis auch ohne Spiel instabil ist (seine Amplitudenreserve, höchstens 20 dB), stößt der Gleitsinus von oben die Schwingung an, dann fällt die Verstärkung um 2 dB/s in Schritten von 0,1 dB, bis das verlangte Moment im Effektivwert nicht mehr als das Testmoment schwingt. Die Verstärkung, bei der sie erlischt, ist die kleinste, bei der eine Schwingung über das Spiel bleibt, wenn etwas sie angestoßen hat. Die Reibung ist dabei aus, mit Rippel, Zahneingriff und Lose (`linear::in_motion`): Die erste Harmonische einer Coulomb-Kraft, 4F / (πAω), verblasst mit wachsender Schwingung, auf ihren Beitrag ist also kein Verlass. Leer, wo nicht das Spiel die Verstärkung begrenzt: Keine Schwingung bleibt, oder sie bleibt mit zusammengehaltenen Flanken ebenso weit hinab (die Arme des Fünfgelenks: mit Spiel bis 4,7 dB, ohne bis 3,7 dB). Die Werkzeugdrehung des Fünfgelenks: −4,86 dB bei 0,08 und +2,82 dB bei 0,033, beide mit der Nachstellzeit von 10 ms, die sie bis zum 25. Dezember 2026 hatte; beide legen den Einsatz auf 0,0457 N m s/rad (wie seither mitgeliefert, 0,025 mit 40 ms: +5,31 dB); der Anstoß allein löst es bei ausgeschalteter Reibung ab einem Wert zwischen 0,046 (ruhig) und 0,047 aus, auf 5 % genau (`the_margin_across_the_play_says_where_the_tool_turn_hammers`), mit eingeschalteter Reibung zwischen 0,06 (ruhig) und 0,07 (klappernd), weil die Reibung eine Schwingung von einigen rad/s am Rotor noch dämpft.

Bis zum 25. Dezember 2026 wurde die Reserve aus der Kleinsignalantwort mit der Beschreibungsfunktion des Spiels berechnet: κ(A) = 1 − (2/π)(asin(δ/A) + (δ/A)√(1 − (δ/A)²)) auf die ganze Impedanz c + k/s des Getriebes. Das legte den Einsatz auf 0,049, um 5 bis 8 % zu günstig. Der Stromregler fehlte darin nicht (die gemessene Antwort enthält ihn), die Flanken fehlten: Sie drücken und können nicht ziehen, und bei 500 Hz ist der Dämpfer des Getriebes, c ω = 245 N m/rad am Rotor, stärker als seine Feder, k = 129; kurz nach dem Scheitel der Verdrehung würde die Kraft also zum Zug und wird abgeschnitten. Der Dämpfer wirkt nur in der schließenden Hälfte jedes Kontakts. Mit dem Abschneiden in der ersten Harmonischen gibt dieselbe Bilanz 0,0413 bei 490 Hz (im Test), mit den Harmonischen 3 bis 7 dazu 0,0436 bei 475 Hz: Eine Beschreibungsfunktion trifft diesen Einsatz nur auf etwa 10 %, daher der Zeitlauf. Die Zahl wird genannt, nicht beurteilt: Das Urteil gibt der Anstoß bei der Verstärkung, wie sie ist. **Über die Lagen des Zyklus** (`analysis::margin_poses`): Die Reserven, die Reserve über das Spiel und die Anstöße werden in der Startlage und in jeder anderen Lage gemessen, an der der Zyklus hält (die Ziele von `cycle.segment`, jedes einmal; ohne Zyklus die Startlage allein), jede Lage ein eigener Lauf, in `sim-cli margins` `start.pose=[...]` genannt (der Lauf der Startlage bleibt ""), mit den Resonanzen der Maschine in dieser Lage unter seinen Punkten; `--bands` ändert die Grenzen nur in der Startlage (Werte der Konfiguration, nicht Lagen: Grenzen mal Lagen vervielfachten die 8600 s des mitgelieferten Durchlaufs). `LoopMargins::stable` wird je Lauf beurteilt, ein Kreis, der in irgendeiner Lage nicht besteht, sagt also `FAIL`; auf dem Fehlerstrom nennt `sim-cli margins` je Motor die kleinste Phasenreserve, Amplitudenreserve und Reserve über das Spiel über die Lagen mit der Lage. `backlash_hammering` stößt den Kreis in jeder Lage an und gibt das stärkste Klappern mit seiner Lage an (`Hammering::pose`, ein Index in `margin_poses`). Die Werkzeugdrehung des Fünfgelenks klappert mit 0,1 N m s/rad am stärksten in der Startlage (2,39 N m, mit der Nutzlast) und ebenso stark über der Aufnahme (bei [−0,1525, −0,5, 0,095, π/2]); ihre Reserve über das Spiel ist 5,31 dB mit der Nutzlast und 5,61 dB ohne sie. Die niedrigsten Reserven des T-Portals liegen nicht in der Startlage: Motor A 51,1° und 9,18 dB bei [0,1, 0,05] (|S| 1,93), Motor B 55,9° und 9,57 dB bei [0,9, 0,35], gegen 57,7° und 9,93 / 9,84 dB am Start (26. November 2026). Laufzeit von `sim-cli margins` auf 4 Kernen: das Fünfgelenk 26,8 s nur in der Startlage, 99,4 s über seine vier Lagen; das T-Portal 8,6 s und 31,8 s.

### Lageregler

In jedem Lagereglertakt T_p, mit t, der Zeit, seit der Profiltakt die Sollwerte geschrieben hat:

```text
φ_target = φ_set + ω_set · t + α_set · t² / 2      effects.fine_interpolation; ohne sie bleibt φ_set stehen
φ_cmd   += β · (φ_target − φ_cmd)                  β = 1 − exp(−T_p / precontrol_balance_s); 1, wenn sie 0 ist
e_pos    = φ_cmd − φ_measured                      Motorgeber oder der lastseitige Maßstab (effects.load_encoder)
K_v · e_pos wird bis zum nächsten Lagereglertakt gehalten  Signal motor.<id>.speed_from_position
```

Ein Geberwert je Grundschritt dient beiden Reglern: Lageregler und Drehzahlregler desselben Schritts sehen denselben Messwert mit demselben Rauschen.

#### Feininterpolation und Vorsteuerung

Ein SINAMICS S120 oder S210 in DSC (Dynamic Servo Control) schließt den Lageregelkreis im Antrieb im Takt des Drehzahlreglers, mit Kv, dem Lagesollwert der Steuerung und deren Drehzahlvorsteuerung, während der Interpolator der Steuerung (IPO) sie alle 2 bis 8 ms schickt. Zwischen zwei Sollwerten interpoliert der Antrieb. `effects.fine_interpolation` tut das hier: Der Lagesollwert läuft aus dem letzten Telegramm als pos + v t + a t²/2 weiter, und dessen Ableitung ist die Drehzahlvorsteuerung, auf der der Drehzahlregler schon als v + a t weiterlief, die beiden stimmen also überein, und der Schleppfehler sieht die Stufen des Sollwerts nicht. Beim nächsten Telegramm liegt die Extrapolation um j T³/6 des Rucks daneben (4 ms, 1000 rad/s³: 11 µrad), gegen v T eines gehaltenen Sollwerts (100 rad/s: 0,4 rad). Der kubische Feininterpolator von Siemens braucht das nächste Telegramm und verzögert um einen IPO-Takt; dieser hier braucht keines und ist, wo die Beschleunigung stetig ist, ebenso glatt. `drive.position_cycle_s` darf gleich `velocity_cycle_s` sein. Ohne den Schalter (ein Lageregler in der Steuerung, im IPO-Takt) bleibt der Sollwert stehen, und seine Stufen v T gehen über Kv ins Moment (Messungen vom 14. November in PROGRESS).

Die Sollwerte von Drehzahl und Beschleunigung der Motoren kommen aus der inversen Kinematik in der Solllage, um einen Augenblick h = 1 ms längs des Plans verschoben, x ± v h + a h²/2: Die erste Differenz ist die Drehzahl, die zweite die ganze Beschleunigung, J⁻¹ a plus das Glied d(J⁻¹)/dt · v, das eine nichtlineare Kinematik (die Deltas, die Arme) bei Geschwindigkeit hinzufügt.

Die Momentenvorsteuerung (`effects.torque_feedforward`, Gewicht `drive.torque_feedforward_factor`) ist je nach `drive.torque_feedforward_model`:

- `rigid`: die inverse Dynamik des starren Modells bei Lage, Geschwindigkeit und Beschleunigung des Sollwerts, mit Schwerkraft und zwischen den Motoren gekoppelt. Was eine Steuerung mit Dynamikmodell als Momentenvorsteuerung schickt. Die mitgelieferten Konfigurationen nehmen es.
- `inertia`: J_k · α_set,k je Motor, J_k das Moment, das das starre Modell für eine Einheitsbeschleunigung des Motors k allein bei `start.pose` braucht, abzüglich dessen, was es in Ruhe braucht. Was die eigene Drehzahl-/Momentenvorsteuerung eines Antriebs mit eingetragenem Lastträgheitsmoment tut (S120 p1498), wie es die Inbetriebnahme einer Riemenachse oder eines Portals gewöhnlich hinterlässt: keine Schwerkraft (die nimmt der Integrator des Drehzahlreglers; an einer senkrechten Achse gibt die Steuerung sie oft als Zusatzmoment), keine Geschwindigkeitsglieder, keine Kopplung, eine Trägheit für den ganzen Arbeitsraum.
- aus (`effects.torque_feedforward = false`): der Drehzahlregler allein.

`effects.friction_feedforward` addiert die Reibkennlinie τ_fr beim Drehzahlsollwert, S120 p3820-p3839: Punkte (ω_i, τ_i) bei steigenden Drehzahlen, dazwischen und von (0, 0) zum ersten linear, hinter dem letzten gehalten, mit dem Vorzeichen der Drehzahl. Ein wirklicher Antrieb nimmt sie bei zehn konstanten Drehzahlen auf (p3845); eine Konfiguration nimmt die aufgenommenen Punkte. Mit `drive.friction_feedforward_model = "machine"` addiert sie anstelle der Kennlinie die Reibung aus dem eigenen Modell der Maschine längs des Plans (`Machine::planned_friction`), von der Steuerung in jedem Profiltakt ausgerechnet und mit den Sollwerten geschickt: die Führungen unter der Last in Ruhe mit ihren um den geplanten Weg gebogenen Borsten (σ₀ dz = v dt innerhalb von g(v), ihr exakter Schritt über den Takt, plus b v; `Lugre::planned`), so dass sie bei einer Umkehr innerhalb des Vorgleitwegs wenden und gebogen bleiben, wenn der Plan hält, wie die der Führung selbst (bis zum 22. Dezember 2026 eine Funktion der Geschwindigkeit, g(v) tanh(v / v_s) + b v, die beim Halten losließ, [Validierung](validierung.md#reibungsvorsteuerung-in-den-mitgelieferten-konfigurationen)); die Reibung im Zahneingriff des Getriebes und das Vorgleiten der Gelenke ebenso, wo diese Effekte an sind (`Gearbox::planned_friction_at_rotor`, `ShaftFriction::planned`), die Reibung der Motorwelle mit dem Leerlaufmoment des Getriebes, die Reibung der Gelenke, Umlenkrollen, die Energiekette und die Trommeln, jede bei ihrer eigenen Geschwindigkeit über die Jacobi-Matrix der Kinematik und über die Übersetzungen zum Motor getragen, und durch den Wirkungsgrad des Getriebes in der Richtung dessen, was das Getriebe in Ruhe überträgt (Reibung plus das Gewicht, das es hält, oder die Spannung eines Seils). Bei konstanter Geschwindigkeit ist das `Machine::steady_friction`. Der Verlust des Getriebes auf dem Gewicht ist darin, an den Gelenkmaschinen auch der Verlust auf den Trägheits- und Geschwindigkeitsmomenten; ausgelassen ist: dieser Verlust an den anderen Maschinen, zusätzliche Führungslast durch Beschleunigung, die Bremse und die Anschläge, und die Dämpfung, die bei konstanter Geschwindigkeit keine Arbeit leistet. Jede eingebaute Maschine gibt sie an, ebenso die Riemen-, Spindel- und Zahnstangenmaschinen, Koppelgetriebe und Deltas der Maschinendateien (ohne das Bremsen einer selbsthemmenden Schnecke) und der Scherenhubtisch. Bei konstanter Geschwindigkeit trägt der Integrator des Drehzahlreglers dann nichts (`the_machine_friction_feedforward_is_the_steady_friction_and_the_integrator_carries_nothing`, Einzelachse: 0,197548 N m bei 1 m/s von Hand; ein solcher Test je Maschinen-Crate). Wo sie in den mitgelieferten Konfigurationen an ist und was sie dort bewirkt, steht in der [Validierung](validierung.md#reibungsvorsteuerung-in-den-mitgelieferten-konfigurationen).

`drive.precontrol_balance_s` symmetriert die Drehzahlvorsteuerung (S120 p2536, das PT1 der Drehzahlvorsteuerung des Lagereglers): Der Lagesollwert geht durch ein Verzögerungsglied erster Ordnung, bevor der Lageregler ihn vergleicht. Die Drehzahlvorsteuerung bewegt den Motor über den geschlossenen Drehzahlregelkreis, der um etwa seine Ersatzzeitkonstante nacheilt; den Sollwert um ebenso viel zu verzögern lässt dem Lageregler weniger zu korrigieren. Der Schleppfehler ist dann der gegen den symmetrierten Sollwert. Die Totzeit p2535 ist nicht modelliert. In den mitgelieferten Konfigurationen aus (0), wie ein Antrieb in Betrieb genommen kommt.

`effects.load_encoder` schließt den Lageregelkreis über ein lastseitiges Messsystem (direktes Messsystem des S120): die Werkzeugachsen, wie das elastische Modell sie hat, in Schritten von `drive.load_encoder_step`, durch die inverse Kinematik in Motorwinkel umgerechnet. Der Drehzahlregler bleibt am Motorgeber. Riemendehnung, Verdrehung des Getriebes und Spiel liegen dann innerhalb des Lageregelkreises, und der Schleppfehler ist der der Last.

Tests: `fine_interpolation_runs_the_setpoint_on_between_profile_cycles`, `the_friction_feedforward_is_the_characteristic_at_the_speed_setpoint`, `balancing_lags_the_position_setpoint_by_its_time_constant` (drive.rs); `the_constant_inertia_feedforward_is_j_times_the_motor_acceleration`, `a_load_side_encoder_measures_the_following_error_at_the_load`, `both_loops_read_one_encoder_sample_per_step`, `a_long_profile_cycle_with_fine_interpolation_keeps_the_peak_torque` (Regelungstests von sim-machines).

### Elektronische Kurvenscheibe

Eine Maschine mit einer Kurvenscheibe (`Machine::cam`, die Kurbel- und Kurvenmaschinen von `machine-crank-cam` mit
`cam.run = true`) fährt sie als ihren Zyklus: Die Steuerung bringt einen Leitwert m mit einer sin²-Rampe von `cam.ramp_s`
aus der Ruhe auf seine Geschwindigkeit V (m' = V sin²(π t / 2T), m'' = V π / (2T) sin(π t / T)), danach konstant, und
nach einem Halt mit der gespiegelten Rampe herunter. Der Sollwert der Folgeachse ist s(m) + Versatz, ihre
Geschwindigkeit s'(m) m' und ihre Beschleunigung s''(m) m'² + s'(m) m'' (`cam::slave_motion`), s aus
`sim_components::cam` (Abschnitte nach VDI 2143 oder ein kubischer Spline durch eine Tabelle). Der Versatz hält die
Folgeachse, wo sie beim Anlaufen der Kurvenscheibe steht; der Leitwert behält seine Lage zwischen den Läufen. Diese
Sollwerte gehen wie die jeder anderen Bewegung durch die inverse Kinematik, die Momentenvorsteuerung und die Antriebe.
Ein Durchlauf des Zyklus ist eine Periode des Leitwerts, sobald der Leitwert seine Geschwindigkeit hat, die Analyse misst
also die zweite stationäre Periode. Die Spitzen der Kurvenscheibe bei der Geschwindigkeit V, |s'| V, |s''| V² und
|s'''| V³, werden gegen die Achsgrenzen geprüft (`limit-cam-*`). Die Prozesskraft eines Mechanismus
(`Mechanism::process_torque`: eine Presskraft, ein Schnitt) ist eine generalisierte Kraft am Gelenk außerhalb des starren
Modells: in der Dynamik, nicht in der Vorsteuerung, in der Aufteilung des Moments unter dem Rest, und ihre an den Prozess
abgegebene Leistung ist `power.process`.

### Drehmoment-Drehzahl-Kennlinie

```text
fade     = clamp( (ω₀ − |ω|) / (ω₀ − ω_rated), 0, 1 )
treibend : |τ| ≤ peak_torque · fade        in Drehrichtung
bremsend : |τ| ≤ min(peak_torque, τ(i_brake))   i_brake der Bremsstrom, den der Spannungskreis zulässt (`voltage_limited_current`)
```

ω₀ `no_load_speed_rad_s`. Volles Moment bis zur Bemessungsdrehzahl, linear fallend auf null bei der Leerlaufdrehzahl. Das Bremsen wird nur auf dem Spitzenmoment gehalten, ohne den Kreis, wo die Konfiguration kein `motor.pole_pairs` hat oder die Spannung unbegrenzt ist. Mit ausgeschaltetem `effects.torque_limit` ist der Momentensollwert nicht begrenzt; die Analyse urteilt trotzdem gegen die Kennlinie. Beurteilt wird der Ausgang des Drehzahlreglers vor dieser Grenze (`torque_demand`), ein Antrieb, der auf der Grenze sitzt, zeigt sich also als Auslastung über 1. Diese Kennlinie ist eine eigene, konfigurierte Grenze; die Spannungsgrenze der Wicklung wirkt zusätzlich. Sie gilt bei der Spannung der Konfiguration (der sinusförmigen Grenze von `drive.bus_voltage_v`); bei einer anderen (ein einbrechender Zwischenkreis, `drive.overmodulation`) verschieben sich ω_rated und ω₀ je um das Verhältnis der Drehzahlen, bei denen der Spannungskreis (R i + k_E ω)² + (p ω L i)² = U² den Strom des jeweiligen Punkts (`voltage_limited_current` bei der gedruckten Spannung) bei der neuen und bei der gedruckten Spannung gerade noch lässt, geschlossen nach ω aufgelöst, so dass R, L und k_E eingehen; ohne R skalieren die Drehzahlen mit der Spannung (Test `the_linear_fade_follows_r_and_ke_at_another_voltage`: 314 und 420 rad/s bei 190 V werden bei 152 V zu 235,5 und 335,6 rad/s, 1,3504 N m bei 300 rad/s). Mit Feldschwächung folgt die Kennlinie stattdessen aus dem d-q-Modell (unten).

### Feldschwächung

`effects.field_weakening` (in den mitgelieferten Konfigurationen seit dem 14. November 2026 an; als aus gelesen, wo eine Konfiguration keinen Schalter hat): der permanenterregte Synchronmotor in d-q-Achsen. Die eine Wicklung oben ist die q-Achse, in ihrem Maßstab (Strom der Effektivwert des Strangstroms, Spannung das Dreifache des Effektivwerts der Strangspannung, R, L und U_max sind also die der Wicklung: das Dreifache der Strangwerte des Datenblatts); die d-Achse hat denselben Maßstab. Die Flussverkettung ist ψ = k_e / p, aus der Drehmomentkonstante; p = `motor.pole_pairs`, L_q = `motor.inductance_h`, L_d = `motor.d_inductance_h`. Mit der elektrischen Drehzahl ω_e = p · ω:

```text
u_q = R · i_q + L_q · di_q/dt + k_e · ω + ω_e · L_d · i_d
u_d = R · i_d − ω_e · L_q · i_q
u_q² + u_d² ≤ U_max²                    Spannungskreis (der Zwischenkreis über die Modulation, wie oben)
i_q² + i_d² ≤ I_max²                    Stromkreis (der Maximalstrom des Motors; der Antrieb hält den q-Sollwert mit dem d-Sollwert darin, i_q,ref² + i_d,ref² ≤ I_max², der Stromregler folgt)
τ = k_t · i_q + p · (L_d − L_q) · i_d · i_q
```

Über der Eckdrehzahl setzt der Antrieb einen negativen d-Strom: den kleinsten, der die stationäre Spannung für den q-Sollwert in den Kreis bringt, aus (c₀ + a · i_d)² + (R · i_d − b · i_q)² = U_max² mit c₀ = R · i_q + k_e · ω, a = ω_e · L_d, b = ω_e · L_q (`DriveParams::d_current_for`). Der Stromregler der q-Achse addiert ω_e · L_d · i_d zu der Gegen-EMK, die er erwartet, und bekommt, was u_d von der Spannung lässt, sqrt(U_max² − u_d²). Der d-Strom wird wie die Spannung über den Grundschritt gehalten: u_d · i_d kommt zur elektrischen Leistung, R · i_d² zu den Kupferverlusten (und damit zur Erwärmung), das Reluktanzmoment zur Welle, so dass u_q · i_q + u_d · i_d = R (i_q² + i_d²) + L_q · i_q · di_q/dt + τ · ω weiterhin schließt. Das thermische Abbild des Antriebs, der Effektivstrom der Analyse und `drive-current` sehen den Strangstrom sqrt(i_q² + i_d²).

Die Drehmoment-Drehzahl-Kennlinie ist dann das größte Moment innerhalb beider Kreise bei jeder Drehzahl, über d-Ströme von 0 bis −I_max (Goldener Schnitt), bis `drive.peak_torque_nm`, treibend und bremsend getrennt; `motor-peak`, die Kurve des Berichts und das Diagramm der App nehmen sie. Zu hohen Drehzahlen hin geht der beste d-Strom gegen den charakteristischen Strom −ψ / L_d.

Katalog: Siemens veröffentlicht R, L, k_E und die Polpaare der 1FK7 und 1FT7 (`motors_s120_electrical.csv`, `motors_s120.csv`); ein mit Namen genannter Motor setzt `pole_pairs` und nimmt L_d = L_q (Oberflächenmagnete, `[estimate]`). Für die 1FK2 und 1FT2 ist nichts davon veröffentlicht (nicht in den Projektierungshandbüchern des S120 02/2022, den Betriebsanleitungen des S210 06/2020 und 09/2022 noch im Datenblatt je Artikel des Konfigurators); R, L und k_E eines mit Namen genannten 1FK2 oder 1FT2 sind aus Siemens' Tabelle der Ankerkurzschlussbremsung errechnet (`siemens/winding_derived.csv`, `[derived]`): Die Gleichungen des Kurzschlusses, nach den dreien aufgelöst, treffen den gedruckten Widerstand von 40 Motoren 1FK7 auf das 0,86- bis 1,09-Fache, und die 7,56 N m, die Siemens für den 1FK2105-4AF bei 6000 1/min in der Feldschwächung zeichnet, kommen als 7,5 N m heraus.

Tests: `field_weakening_gives_the_hand_calculated_torque_above_the_voltage_limit` (drive.rs: 0,45 N m/A, 190 V, 9,5 A, 4 Polpaare, 10 mH, R → 0, bei 500 rad/s: Die Kreise schneiden sich bei i_d = −5,625 A, i_q = 7,6557 A, 3,4451 N m, wo die abfallende Kennlinie keines hat; der Stromregler schwingt sich dort mit |u| = 190 V ein, und die Leistungsbilanz schließt), `the_d_q_model_holds_the_published_points_of_a_1fk7` (1FK7042-2AF7 an 600 V: die Bemessungswerte 2,6 N m bei 2,0 A und 314,16 rad/s auf 6 % und innerhalb der Kennlinie ohne d-Strom; bei n_max,inv = 670,2 rad/s bleibt Moment, wo die abfallende Kennlinie bei 538,9 rad/s endet; der beste d-Strom bei 942,5 rad/s auf 1 % bei −ψ / L_d = −3,247 A). Die Drehmoment-Drehzahl-Kennlinien von Siemens selbst sind nur als Diagramme gedruckt und stehen nicht in den Katalogdateien, das Modell ist also nicht gegen Kennlinienpunkte geprüft.

Annahmen: Der d-Strom folgt seinem Sollwert sofort (kein Zustand der Wicklung in der d-Achse; aber siehe die [Dynamik der d-Achse](#ergänzungen-des-motormodells-vom-14-november-2026)); die Gegen-EMK in der Wahl des d-Stroms und in der Kennlinie ist ungesättigt, das eigene Modell des Antriebs vom Motor, während die der Wicklung gesättigt ist: Der d-Strom lässt eine Spannungsreserve von bis zum Anteil der Sättigung an der Gegen-EMK. Gesättigt genommen liegt der stationäre Punkt auf dem Spannungskreis, wo das Bremsen jenseits der Kennlinie instabil ist (die q-Spannung, die der Kreis lässt, fällt mit steigendem Bremsstrom schneller, als R und der Rückgang der Gegen-EMK ihn halten): Die Testwicklung mit 11 % Sättigung lief bei 400 rad/s auf 18,8 A ihrer 9,5 A davon; die Reserve kostet sie bei 380 rad/s 3,6 % des Moments (3,3255 gegen 3,4514 N m); die Momentengrenze des Drehzahlreglers und der Stromregler nehmen die augenblickliche Zwischenkreisspannung (`Drive::max_voltage`), die Kennlinien des Planers und der Analyse die Nennspannung; keine MTPA unter der Eckdrehzahl für L_d < L_q über das hinaus, was die Suche der Kennlinie findet; `check_limits` beurteilt die Achsgrenzen gegen die Maximaldrehzahl und die Kennlinie bei dieser Drehzahl, nur als Warnung (siehe [die Prüfung der Achsgrenzen](#achsgrenzen-und-motoren)).

### Achsgrenzen und Motoren

`check_limits` (`Sim::limit_violations`, die Warnung beim Start) beurteilt jeden Motor nach seinem eigenen Antrieb und Motor (`[drive.<id>]`, `[motor.<id>]`, `[parts.<id>]`): die Motordrehzahl mit jeder Achse bei ihrer höchsten Geschwindigkeit, in jeder Kombination der Richtungen, in der mittleren Lage, gegen seine Maximaldrehzahl (`drive.max_speed_rad_s`), und das starre Moment mit jeder Achse bei ihrer höchsten Beschleunigung gegen seine Drehmoment-Drehzahl-Kennlinie bei dieser Drehzahl (und das Moment des Maximalstroms des Antriebs, wo es niedriger ist). Es ist eine Warnung, kein Prüfurteil: Sie nimmt alle Achsen zugleich an ihren Grenzen, was ein Zyklus nicht verlangen muss. Die Katalogsuche und die Optimierung nahmen sie vor dem 14. November als Vorauswahl, gegen die gemeinsame Bemessungsdrehzahl und das gemeinsame Spitzenmoment, und schlossen damit Motoren aus, die jedes Prüfurteil bestanden (am EXCT-30 an 400 V 32 von 84, darunter der 1FT2205-2AC, der 157 seiner 209 rad/s Bemessungsdrehzahl dreht). Jetzt simulieren sie jeden Kandidaten, und die Prüfurteile beurteilen, was der Zyklus verlangt: `motor-peak` gegen die Kennlinie, `motor-speed` gegen die Maximaldrehzahl.

### Messeffekte

| Effekt | Modell |
| --- | --- |
| `encoder_resolution` | Die Lage wird auf ganze Inkremente von 2π / `encoder_counts_per_rev` gerundet. Die Drehzahl ist die Differenz zweier Lagen je Drehzahlreglertakt |
| `sensor_noise` | Gaußsches Rauschen (die Summe von zwölf gleichverteilten Zahlen) auf der Lage, `encoder_noise_counts` Inkremente Standardabweichung, vor dem Runden; und auf dem gemessenen Strom, `current_noise_a`. Pseudozufällig aus `noise_seed`, ein Strom je Motor, Läufe wiederholen sich also |
| `velocity_filter`, `torque_filter` | Tiefpässe erster Ordnung, einmal je Drehzahlreglertakt gerechnet |
| `drive_delay` | Die Spannung wirkt `current_delay_cycles` Stromreglertakte nach ihrer Berechnung, der Momentensollwert `velocity_delay_cycles` Drehzahlreglertakte danach. Ganze Takte |

### Zwischenkreis und Bremschopper

`effects.dc_link`: ein Zwischenkreis je Antrieb, aus `[ratings]` aufgebaut.

```text
E      = ½ · C · U² − P · dt                            die Kondensatoren geben, was der Motor aufnimmt, und nehmen, was er zurückspeist
fed    = clamp( E − ½ · C · U_bus², 0, P_line · dt )    mit effects.regenerative_supply: die Einspeisung speist zurück
burned = clamp( E − fed − ½ · C · U_th², 0, P_peak · dt )   der Chopper schaltet über der Schwelle den Widerstand ein
U      = sqrt( 2 · (E − fed − burned) / C )             aber nie unter die Zwischenkreis-Nennspannung: der Gleichrichter speist aus dem Netz
drawn  = ½ · C · U_bus² − (E − fed − burned)            was der Gleichrichter in den Kreis gibt, wo es positiv ist
line   = drawn / η_line                                 was er dem Netz entnimmt; η_line = ratings.line_module_efficiency
mains  = η_line · fed                                   was eine rückspeisefähige Einspeisung dem Netz gibt
loss   = (1 / η_line − 1) · drawn + (1 − η_line) · fed  der Verlust der Einspeisung (oder des Gleichrichters eines S210), Bilanzzeile line_module
trip   : U > dc_link_overvoltage_v, and U < dc_link_undervoltage_v where it is given
```

`ratings.line_module_efficiency` (höchstens 1) wird mit `effects.dc_link` gelesen; die mitgelieferten Konfigurationen haben 0,98. Ohne simulierten Zwischenkreis gibt die Versorgung verlustfrei, was die Motoren aufnehmen.

Die Energie statt der Spannung zu rechnen ist für jede Schrittweite exakt. P ist die elektrische Energie E_el des Schritts durch dt (siehe [Wicklung](#wicklung)). Schaltet ein Antrieb ab, gehen alle Antriebe aus wie bei einem Disable-Befehl und bleiben aus bis Enable. Ohne den Effekt bleibt die Zwischenkreisspannung auf `drive.bus_voltage_v`.


### Ergänzungen des Motormodells vom 14. November 2026

**Dynamik der d-Achse und warmer Widerstand.** Mit Feldschwächung springt der d-Strom nicht mehr auf seinen Sollwert: Er folgt ihm, wie es der eingestellte Stromregler tut, mit der Zeitkonstante L_d / K_p (das T_n = L / R des Reglers kürzt die der Wicklung), exakt je Grundschritt, soweit es der Spannungskreis zulässt: Die d-Spannung, die ihn bewegt, wird innerhalb von U_max gehalten (d-Achse zuerst), und die q-Achse bekommt den Rest. Nur auf dem Rückweg zu weniger Feldschwächung wartet die d-Achse auf die q-Achse: Sie bekommt, was die q-Spannung vom Kreis übrig lässt, mindestens aber das, was i_d hält (bis zum 25. Dezember 2026 nahm sie dort den ganzen Kreis, und bei einem abrupten Halt aus der Höchstgeschwindigkeit lief der Bremsstrom der Zahnstangenachse auf 25 A statt ihrer 18 A davon, 21 N m statt 15 N m; Test `an_abrupt_stop_from_the_top_speed_keeps_to_the_motors_current`). Ein q-Sollwert jenseits dessen, was die beiden Kreise zusammen lassen (über der Kennlinie), bekommt den d-Strom des größten q-Stroms, der hineinpasst, nicht einen, der den Stromkreis füllt und kein Moment lässt. Der Sollwert des d-Stroms und u_d nehmen den Widerstand der Wicklung bei ihrer Temperatur, wie es die Integration der Wicklung tut. Tests: `the_d_current_follows_its_setpoint_with_the_current_loop_time_constant` (0,25 ms: −3,5289 A von −5,625 A nach vier Takten, die 199 V des ersten Takts auf dem Kreis von 190 V gehalten; −3,5557 A unbegrenzt), `the_d_current_takes_the_warm_resistance`, `braking_at_the_voltage_limit_does_not_run_away` (die −19,1 N m bei 42,5 A und 400 rad/s des Audits im alten Code, jetzt innerhalb von 3,8 N m, 9,5 A und 190 V bei 380 bis 450 rad/s, treibend und bremsend, mit und ohne Sättigung).

**Spannungsgrenze aus R, L und dem Zwischenkreis.** `the_voltage_limit_gives_the_hand_calculated_torque_from_r_l_and_the_dc_link`: Eine Wicklung von der Größe des 1FK2205-4AF an 540 V (R = 2 Ω, L = 15,67 mH, seine Schätzung bis zum 24. Dezember 2026, jetzt 4,33 Ω und 19,1 mH aus der Tabelle von Siemens zur Ankerkurzschlussbremsung hergeleitet; 4 Polpaare) hat nach einer Handsuche über den d-Strom 15,614 N m bei 600 rad/s und 17,818 N m bei 500 rad/s, wo der alte lineare Abfall keines und 1,595 N m gab. Der Stromregler und die Momentengrenze des Drehzahlreglers nehmen in jedem Augenblick die Spannung des Zwischenkreises (`DriveParams::torque_range_at`), ein einbrechender Zwischenkreis begrenzt also das Moment bei hoher Drehzahl: `a_dc_link_ten_percent_low_lowers_the_velocity_loops_torque_limit_at_speed` (der Motor des Feldschwächungstests bei 500 rad/s, 171 V von 190: i_d = −6,38711 A, i_q = 7,03241 A, 3,16459 N m gegen 3,4451 N m; ohne Feldschwächung skalieren die Drehzahlen des Abfalls mit der Spannung, 1,91195 gegen 3,22642 N m bei 330 rad/s). Die Kennlinie des Planers nimmt die Nennspannung.

**Eisenverluste.** `effects.iron_loss` (in den mitgelieferten Konfigurationen an): Die statischen Daten von Siemens (M_0 bei I_0) und die Bemessungsdaten (M_N bei I_N, n_N) gelten beide für die Bemessungsübertemperatur von 100 K, bei Bemessungsdrehzahl nehmen Eisen- und die anderen drehzahlabhängigen Verluste also P_Fe,N = R(ϑ_rated) (I_0² − I_N²). Über der Drehzahl P_Fe = P_Fe,N (n / n_N)^1,5 (Hysterese mit der Frequenz, Wirbelströme mit ihrem Quadrat; ein Exponent steht für beide, weil kein Hersteller die Aufteilung druckt). Die Kupferverluste werden dann auf den Stillstandsstrom bezogen, bei dem sie allein die Wicklung auf ihre Bemessungsübertemperatur bringen. Die Eisenverluste erwärmen den einen Knoten oder mit `motor_thermal_nodes` den des Gehäuses. Mit zwei Knoten sieht die Wicklung die Übertemperatur des Gehäuses, (1 − s) R des ganzen Widerstands R (s `motor.winding_resistance_share`), es braucht also P_Fe,N = R(ϑ_rated) (I_0² − I_N²) / (1 − s), um den Bemessungspunkt auf die Bemessungsübertemperatur zu bringen: Die Wicklung stellt sich auf R_th (P_Cu + (1 − s) P_Fe) = R_th P_Cu(I_0) ein. Das Signal `motor.<id>.iron_loss` und `MotorLoad::iron_loss` sind diese Wärme, mit zwei Knoten lesen sie also das 1 / (1 − s)-Fache des einen Knotens (das 1,43-Fache bei s = 0,3): die Wärme, die in diesem Modell die Wicklung über das Gehäuse auf die Bemessungsübertemperatur bringt, kein zweites Maß der Verluste des Motors. Bis zum 13. Dezember 2026 hatte das Modell mit zwei Knoten das P_Fe,N des einen, und der Bemessungspunkt stellte sich unter der Bemessungsübertemperatur ein: 88,7 K bei s = 0,3 und 81,1 K bei s = 0,5 statt 100 K am 1FK2103-4AH. Das Gehäuse stellt sich dann am Bemessungspunkt auf (1 − s) (Bemessungsübertemperatur + s R_th P_Fe,N) ein, über dem (1 − s)-Fachen der Bemessungsübertemperatur, das es beim Stillstandsstrom hat (79,17 K gegen 70 K bei s = 0,3 mit R 4 Ω, I_0 3 A, I_N 2,5 A): Mit `magnet_temperature`, dessen Bezug das Gehäuse am Stillstandspunkt ist (die Drehmomentkonstante ist M_0 / I_0), ist der Fluss am Bemessungspunkt 1 + α 9,17 K, 1,1 % weniger bei −0,12 %/K, wo der eine Knoten ihn bei 1 hat. Tests: `iron_loss_at_a_speed_is_the_hand_calculated_share_of_the_rated_loss` (R 4 Ω, I_0 3 A, I_N 2,5 A: 15,29 W bei Bemessungsdrehzahl, 1,911 W bei einem Viertel; eingeschwungen 100 K bei Bemessungsstrom und -drehzahl und beim Stillstandsstrom im Stillstand), `two_thermal_nodes_with_the_iron_loss_settle_the_rated_point_at_the_rated_rise` (s = 0,3: 21,843 W, die Wicklung bei 100 K, das Gehäuse bei 79,167 K), `the_rated_point_settles_at_the_rated_rise_with_one_and_two_thermal_nodes` (der 1FK2103-4AH an 400 V mit einem Knoten und mit s = 0,3 und 0,5).

Dieselben Verluste bremsen die Welle eines Servomotors. Auch der gedruckte Bemessungspunkt enthält sie: Die Welle gibt M_N bei I_N und n_N, k_t I_N (mit der Sättigung des Modells) − M_N ist also, was Eisen und Reibung dort nehmen. Das Schleppmoment bei Bemessungsdrehzahl ist T_N = k_t I_N − M_N − die eigene Reibung des Motors bei n_N (`motor.friction_*` mit `motor_friction`), mindestens 0, und über der Drehzahl T_N ω / √(|ω| ω_N), seine Leistung folgt also demselben (n / n_N)^1,5; glatt durch den Stillstand. Die Welle bekommt das Luftspaltmoment abzüglich davon, die Bilanz bucht seine Leistung in der Zeile `emf.<motor>`, und auch der drehende Rotor eines abgeschalteten Antriebs hat es (seine Arbeit über den Schritt ist die integrierte: das über den Schritt gehaltene Moment mal dem gedrehten Winkel oder, nach einem Abschalten mit gesperrten Impulsen, das mit den Stufen des Schritts integrierte Schleppmoment). Diese Leistung und P_Fe,N oben sind absichtlich zwei Zahlen: P_Fe,N ist die Wärme, wie die Wicklung sie spürt, in Watt Kupferverlust, die Leistung des Schleppmoments das, was die Welle verliert. Über die 144 Zeilen der 1FK7/1FT7 in `motors_s120.csv` mit gedrucktem Wicklungswiderstand ist die Leistung der Momentenlücke (k_t I_N − M_N) ω_N im Median das 2,9-Fache von R (I_0² − I_N²), und die Verluste jenseits des Kupfers aus dem gedruckten Wirkungsgrad stehen auf der Seite der Lücke (im Median das 0,75-Fache davon, das 2,3-Fache der thermischen Aufteilung): Eisen und Lager sitzen näher am Gehäuse und erwärmen die Wicklung weniger als ihr eigenes Kupfer. Die thermische Aufteilung als Schleppmoment zu nehmen, wie zuerst geschrieben, ließ die Welle um den Rest der Lücke (im Median zwei Drittel davon) über dem gedruckten Bemessungsmoment; die Lücke als Wärme zu nehmen brächte den Bemessungspunkt über seine Bemessungsübertemperatur. Im Katalog des S210 haben 97 der Zeilen, die die Konfiguration der Einzelachse nehmen kann, ein Schleppmoment; bei den anderen gibt die Sättigungskurve des Modells bei I_N höchstens 2,91 % weniger als M_N (der 1FT2108-5SB an 230 V), was kein Schleppmoment beheben kann. Tests: `the_iron_loss_drags_the_shaft_and_the_budget_closes_with_it` (T_N 0,1 N m: 0,05 N m bei einem Viertel der Bemessungsdrehzahl, die Bilanzzeile 31,4 W bei Bemessungsdrehzahl, die Wärme 15,29 W), `every_catalogue_motor_reaches_its_rated_point_inside_the_voltage_limit` (die Welle bei I_N und n_N ist auf den 97 Zeilen M_N auf 1e-9).

**Magnettemperatur.** `effects.magnet_temperature` (aus): k_t und k_e skalieren mit 1 + α (ϑ − ϑ_rated), α = `motor.magnet_temperature_coefficient_1_k` (−0,0012/K), ϑ die Übertemperatur der Wicklung (mit `motor_thermal_nodes` die des Gehäuses). Das k_t des Katalogs gilt bei der Bemessungsübertemperatur; ein kalter Motor hat 12 % mehr. Mit `motor_thermal_nodes` haben die Magnete die Übertemperatur des Gehäuses, die im Bemessungszustand das (1 − s)-Fache der Bemessungsübertemperatur ist, und der Fluss wird damit verglichen: 1 im Bemessungszustand (vorher wurde die Übertemperatur des Gehäuses mit der Bemessungsübertemperatur der Wicklung verglichen, 1,03 bei s = 0,25). Test: `cold_magnets_give_the_hand_calculated_torque_per_amp`.

**S1-Prüfung.** `motor-s1` (nur Servomotoren) beurteilt das effektive Moment bei der mittleren Drehzahl gegen die S1-Kennlinie:

```text
gedruckte Kennlinie (ω_k, T_k):  T_S1(ω) = T_k−1 + (T_k − T_k−1) (|ω| − ω_k−1) / (ω_k − ω_k−1)    T_1 unter ω_1, das letzte T hinter dem letzten ω
Gerade:                          T_S1(ω) = max(0, k_t I_0 + (M_N − k_t I_0) |ω| / ω_N)                   über die Bemessungsdrehzahl hinaus fortgesetzt
```

Die gedruckte Kennlinie ist `motor.s1_curve_speed_rad_s` und `motor.s1_curve_torque_nm`: gleich viele Punkte, mindestens zwei, Drehzahlen ab 0 oder darüber steigend, Momente nicht negativ, sonst wird die Konfiguration abgelehnt; beide fehlend oder leer: die Gerade (`drive::s1_curve_of`, `s1_interpolated`). Ein in `[parts]` genannter Motor des S210 bringt die Kennlinie mit, die `catalog/siemens/s1_curves_s210.csv` für ihn hat, aus dem Diagramm von Siemens digitalisiert: 88 der 96 Motoren, jeder an einer Versorgung (400 V, wo er einen Bemessungspunkt bei 400 V hat, sonst 230 V), und nur, wenn der Motor an dieser Versorgung genannt ist; an einer anderen Versorgung oder bei einem Motor ohne Kennlinie werden die Schlüssel herausgenommen, und es gilt die Gerade (`catalog::set_s1_curve`). Die Gerade braucht `motor.stall_current_a` (I_0, gelesen, ob `effects.iron_loss` an ist oder nicht); ohne ihn gibt es kein Prüfurteil `motor-s1`, und das Diagramm zeichnet das Bemessungsmoment waagerecht. `motor-speed` beurteilt die Spitzendrehzahl gegen `drive.max_speed_rad_s`. Test: `the_s1_check_judges_the_rms_torque_at_the_mean_speed_by_hand` (1FK2205-4AF: 5,4832 N m bei 157,08 rad/s auf der Kennlinie des Diagramms, 5,3 N m auf der Geraden), `the_printed_s1_curve_is_read_linearly`.

**Erwärmung des Bremswiderstands.** `effects.braking_resistor_heating` (mit `dc_link`): ϑ' = (ϑ_rated P / P_continuous − ϑ) / τ_R, exakt gerechnet. Test: `the_braking_resistor_warms_by_the_hand_calculated_rise_in_a_pulse` (100 kW für 1 s am Widerstand von 1,5 kW, τ_R 60 s, 200 K: 220,38 K, 72,15 K am Ende seines Zyklus von 68 s).

**Verlust der Einspeisung beim Bezug.** Mit simuliertem Zwischenkreis bezieht die Einspeisung (ebenso der Gleichrichter eines S210, mit oder ohne `effects.regenerative_supply`) für P in den Zwischenkreis P / η aus dem Netz; die Differenz ist ihr Verlust (`Drive::line_loss`, Bilanzzeile `line_module`; bei η = 0,98 sind es 1 / 0,98 − 1 = 2,04 % dessen, was der Gleichrichter in den Kreis gibt). Test: `a_regenerative_supply_feeds_back_into_the_mains_up_to_its_power` (49 W treibend: 50 W bezogen, 0,1 J in 0,1 s verloren; η = 1 bezieht die 4,9 J, die der Motor nimmt, wie vor dem 14. November 2026).

**Enable ohne Zwischenkreis.** Ein Antrieb, der beim Halten einer Last eingeschaltet wird, nimmt die L i² / 2 seiner Wicklung in seinem ersten Schritt aus der Versorgung (`Drive::enable_energy`); mit simuliertem Zwischenkreis kommt sie wie zuvor aus dem Kreis.

Signale je Motor: `d_current`, `housing_temperature`, `drive_overload_image`, `drive_overload_chip`, `iron_loss`, `braking_resistor_temperature` (0, wo ihr Effekt aus ist).

**Rückspeisefähige Einspeisung.** `effects.regenerative_supply` (mit `effects.dc_link`, als Vorgabe aus): Die Einspeisung, ein Active Line Module wie an einem SINAMICS S120, hält den Zwischenkreis von oben auf der Nennspannung, wie der Gleichrichter es von unten tut. Was die Motoren zurückspeisen, geht bis `ratings.line_module_max_power_w` ins Netz; davon kommt `line_module_efficiency` dort an (`Drive::mains_power`), und der Rest ist der Verlust der Einspeisung (`Drive::line_loss`). Nur was über ihre Leistung hinausgeht, lädt die Kondensatoren und erreicht den Chopper. Die mitgelieferten Werte sind das kleinste Active Line Module des S120 im Katalog (16 kW Bemessung, 35 kW maximal) und ein Wirkungsgrad von 0,98 aus seinen 0,28 kW Verlust bei Bemessungsleistung. Handrechnung: `a_regenerative_supply_feeds_back_into_the_mains_up_to_its_power` (41 W zurückgespeist: in 0,1 s bei 190 V 4,018 J ins Netz und 0,082 J verloren; auf 20 W begrenzt laden die anderen 21 W 470 µF auf 212,217 V); an jeder Konfiguration ist die zurückgespeiste Energie der Wirkungsgrad mal dem, was die Motoren generatorisch gaben (`the_regenerative_supply_feeds_back_what_the_motors_regenerate`).

**Abgeschaltet.** Der Zwischenkreis eines abgeschalteten Antriebs entlädt sich über seinen Entladewiderstand und den Eigenverbrauch des Antriebs, C dU/dt = −U / R_b: In jedem Schritt U ← U · exp(−dt / τ) mit τ = `ratings.dc_link_discharge_time_constant_s`, exakt für jeden Schritt, dann der Schritt oben mit P = 0, so dass ihn der Gleichrichter auf der Nennspannung abfängt und eine rückspeisefähige Einspeisung sofort nimmt, was darüber liegt (`a_disabled_drives_dc_link_discharges_by_the_rc_exponential`: 220 V sind mit τ = 0,2 s nach 0,05 s 171,336 V und nach 69,9 ms die Nennspannung).

Annahmen: Der Gleichrichter hält die Zwischenkreisspannung als Quelle mit einem Wirkungsgrad bei jeder Leistung; keine Welligkeit; der Chopper ist ein idealer Leistungsbegrenzer bis `braking_resistor_peak_w`, kein geschalteter Widerstand; der Widerstand erwärmt sich nur mit `effects.braking_resistor_heating` (oben), sonst wird seine Dauerleistung gegen die mittlere Leistung des Zyklus beurteilt; die Einspeisung ist ein idealer Leistungsbegrenzer mit einem Wirkungsgrad bei jeder Leistung, in beiden Richtungen; der Entladewiderstand nimmt nur auf, solange der Antrieb abgeschaltet ist (eingeschaltet ist seine Leistung, U² / R_b ≈ 0,1 W bei 155 V, weggelassen).

**Gemeinsamer Zwischenkreis.** `effects.shared_dc_link` (mit `effects.dc_link`): Die Antriebe einer Maschine haben einen Zwischenkreis, wie mit einem Line Module an einem SINAMICS S120. Nach den Stromreglern aller Antriebe läuft ein Schritt derselben Energiebilanz mit der Summe ihrer Leistungen:

```text
E = Σ ½ C U_k² − Σ P_k · dt        C_link = n · C
```

danach Chopper, Gleichrichter und Abschaltung wie oben, einmal, mit einem Widerstand von `braking_resistor_peak_w`. Jeder Antrieb hat dann die Spannung des Kreises und meldet die Leistung des Widerstands und die Abschaltung als seine eigene, die Bremsprüfungen zeigen also für jeden Motor dieselben gemeinsamen Werte; `dc-link-energy` vergleicht den Anteil eines Antriebs an der gespeicherten Energie mit dem Anteil eines Antriebs am freien Raum, das ist dasselbe Verhältnis wie für den ganzen Kreis. Was ein bremsender Motor zurückspeist, nimmt ein treibender auf: Nur die Nettoleistung lädt die Kondensatoren. Bei laufender Maschine eingeschaltet legt die Summe oben die Energien von Kreisen verschiedener Spannung zusammen (die Spannungen springen auf die gemeinsame; es entsteht und verschwindet keine Energie). Weitere Annahmen über die obigen hinaus: Die Kapazität ist die Summe der Antriebe (die eigene eines Line Module zählt nicht), und die Stromschienen haben keinen Widerstand.

### Schrittmotor

`motor.kind = "stepper"`. Quelle: [`stepper.rs`](../../crates/sim-components/src/stepper.rs). Ein zweiphasiger Hybridschrittmotor in seiner üblichen sinusförmigen Form hinter einem gesteuerten Takt-Richtungs-Antrieb (`drive.stepper_control = "open_loop"` oder ohne diesen Schlüssel; mit Geber: [geregelter Schrittmotor](#geregelter-schrittmotor)). Mit N Rotorzähnen (`motor.rotor_teeth`, 50 für 1,8°) und dem elektrischen Winkel des Rotors e = N (θ − θ₀), gezählt von dort, wo der Antrieb eingeschaltet wurde:

```text
τ         = k_t (i_b cos e − i_a sin e) − T_d sin 4e        T_d: effects.detent_torque, motor.detent_torque_nm (4 N Perioden je Umdrehung)
L di_a/dt = u_a − R i_a + k_e ω sin e
L di_b/dt = u_b − R i_b − k_e ω cos e
```

R, L und k_t sind die einer Phase (`resistance_ohm`, `inductance_h`, `torque_constant_nm_a`), k_e = k_t (0 mit ausgeschaltetem `effects.back_emf`). Beide Phasenströme werden mit der Mechanik integriert wie die Wicklung des Servomotors; die elektrische Leistung ist u_a i_a + u_b i_b, die Kupferverluste R (i_a² + i_b²), die Wellenarbeit die des ganzen Moments, das Rastmoment eingeschlossen (diesen Anteil geben die Magnete: siehe „Enable und Rastmoment“).

**Antrieb.** Der Schrittgeber führt den Lagesollwert zwischen den Profiltakten weiter (pos + v t + a t²/2; im Drehzahlbetrieb oder in der Halterampe eines Fehlers integriert er den Drehzahlsollwert) und zählt ihn in Mikroschritten von 2π / (4 N `drive.microsteps`). Der Stromzeiger der Amplitude I = `drive.stepper_current_a` steht auf dem vorgegebenen elektrischen Winkel e_c: i_a = I cos e_c, i_b = I sin e_c, also τ = k_t I sin(e_c − e): Der Rotor sitzt auf der magnetischen Feder des Haltemoments T_hold = k_t I, beim Lastwinkel δ = e_c − e. Die Steifigkeit bei kleinen Winkeln ist N T_hold, die Resonanz sqrt(N T_hold / J) / 2π. Hinter dem Kippwinkel δ = π/2 wird die Feder schwächer; hinter π fällt der Rotor in das nächste Gleichgewicht, vier Vollschritte (eine elektrische Umdrehung) weiter, und der gesteuerte Antrieb zählt weiter: Die Lage ist endgültig verloren. Es gibt keinen Drehzahlregler: Der Antrieb nimmt keinen Momentensollwert an (der Momentenbetrieb wird abgelehnt, `error-open-loop`).

Der Chopper stellt in jedem Grundschritt die Spannungen, die beide Ströme bis zum Ende des Schritts gegen die Gegen-EMK vom Anfang des Schritts auf ihre Sollwerte bringen (die exakte Lösung über den Schritt, wie es ein stromgeregelter Chopper über seine PWM-Perioden tut), den Spannungszeiger innerhalb der Versorgung U gehalten (`drive.bus_voltage_v`, mit `effects.dc_link` der simulierte Zwischenkreis). Bei hoher Drehzahl bleibt der Strom also zurück und mit ihm das Moment.

**Kippmomentkurve.** Im stationären Zustand bei der elektrischen Frequenz N ω, mit Zeigern (die Gegen-EMK E = k_e ω als reelle Achse, Z = R + j N ω L): τ = k_t Re(I) und V = Z I + E. Das Kippmoment ist k_t mal dem größten Re(I) innerhalb von |I| ≤ I und |Z I + E| ≤ U, dem am weitesten rechts liegenden Punkt der Schnittmenge zweier Kreisscheiben (bremsend: E mit dem anderen Vorzeichen). Es ist das Haltemoment bis (R I + k_e ω)² + (N ω L I)² = U² und fällt darüber. Es ist die Drehmoment-Drehzahl-Kennlinie des Schrittmotors: „motor-peak“ beurteilt das abgegebene Moment dagegen (gesteuert fordert nichts ein Moment), und das Diagramm zeigt sie.

**Enable und Rastmoment.** Das elektrische Raster (die elektrische Null und die des Rastmoments) gehört dem Rotor: Das erste Enable legt es dorthin, wo der Rotor steht, spätere behalten es, und die Zählung des Antriebs beginnt auf dem Vollschritt des Rasters, der dem Rotor am nächsten liegt, wohin ihn die magnetische Feder dann durch die Dynamik des Modells zieht (kein Sprung des Zustands); die Zählung bleibt um so viel neben dem Sollwert der Steuerung, wie die eines gesteuerten Antriebs (`Stepper::re_enabled`, `Phases::offset`; Test `an_enable_keeps_the_grid_and_pulls_the_rotor_to_the_nearest_full_step`). Das Rastmoment ist das der Magnete und wirkt bei ein- wie bei ausgeschaltetem Antrieb (seit dem 22. November; vorher gab ein abgeschalteter Antrieb keines): Abgeschaltet addiert die Steuerung −T_d sin 4e beim Winkel am Schrittanfang zum Schleppmoment des Eisens und hält es über den Schritt, wie sie es mit dem Schleppmoment tut (`Controller::update`). Es ist konservativ, sein Potential U = −T_d cos(4e) / (4N) (`Stepper::detent_potential`). Seine Arbeit ist Teil der Wellenarbeit, und was die Magnete dafür geben, die Änderung von U im Schritt vom Winkel des Rotors am Anfang bis zu dem am Ende, wird als `emf_loss` des Antriebs gebucht (die Bilanzzeile „emf“, `Drive::detent_moved`; abgeschaltet die Arbeit des gehaltenen Moments wie beim Schleppmoment): U wird nie gespeichert, bei Enable oder Disable entsteht und verschwindet also nichts, und die Bilanz schließt innerhalb eines Schritts (`the_budget_closes_inside_one_step_with_the_detents_potential`, 1e-9 J, und das U des Schritts von Hand auf 1e-15 J). Vor dem 22. November war U nur bei eingeschaltetem Antrieb gespeichert, bei jedem Schalten kamen also bis zu T_d / (4N) ungebucht in die Bücher oder verließen sie: an der Schrittmotorachse ohne ihre Verluste, verfahren, 50 ms abgeschaltet und wieder eingeschaltet, 9,8e-5 J offen, jetzt 2,3e-6 J, dieselben Bewegungen mit ausgeschaltetem Rastmoment 2,1e-6 J (`the_steppers_detent_neither_appears_nor_vanishes_at_a_disable_or_an_enable`, sim-machines). Ein Antrieb, dessen Impulse eine Abschaltung weggenommen hat, läuft ebenso mit dem Schleppmoment des Eisens und dem Rastmoment aus (`Sim::advance_with_windings`).

Annahmen: sinusförmige Phasen (keine Stromformen für Voll- oder Halbschritt); `drive.overmodulation` hebt die Grenze der H-Brücken auf die Grundschwingung des Rechtecks, 4/π der sinusförmigen, ohne die Oberschwingungen; keine Eisenverluste; die Form des Rastmoments ist seine erste Harmonische. Tests (`stepper::tests`): Haltemoment k_t I und der Lastwinkel asin(0,99) unter dem 0,99-Fachen davon; die Resonanz 112,5 Hz bei N = 50, T_hold = 1 N m, J = 1e-4 kg m² auf 1 %; die Eckdrehzahlen 31,89 rad/s (Strom, unbelastet) und 39,70 rad/s (Moment); eine Last von 1,3 T_hold rutscht um ganze Vielfache von vier Vollschritten; ruckbegrenzte Rampen mit 80 % des Kippmoments bleiben im Tritt und fallen mit 110 % heraus, unter der Eckdrehzahl und bei 55 rad/s (0,793 N m von Hand).

**Stromabsenkung im Stillstand** (`effects.standstill_current_reduction`, im Auslieferungszustand aus). Hat der Schrittgeber `drive.standstill_delay_s` lang keinen Schritt gegeben, senkt der Antrieb die Amplitude des Stromzeigers auf `drive.standstill_current_share` von `drive.stepper_current_a` und hebt sie mit dem nächsten Schritt wieder (Schrittmotorantriebe bieten das als Haltestrom neben dem Fahrstrom mit einer Verzögerung dazwischen, etwa IHOLD, IRUN und TPOWERDOWN der TMC-Treiber von Trinamic). Das Haltemoment fällt mit dem Strom, die Kupferverluste mit seinem Quadrat; der Lastwinkel unter einer stehenden Last steigt auf asin(T / (Anteil · T_hold)), und eine Last über dem Anteil zieht den Motor aus dem Tritt. `motor-peak` beurteilt einen Stillstand gegen das Moment des Anteils, sobald der Strom abgesenkt ist. Anteil und Verzögerung sind `[estimate]`: Es sind Einstellungen.

### Geregelter Schrittmotor

`motor.kind = "stepper"` mit `drive.stepper_control = "closed_loop"`. Quelle: [`stepper_foc.rs`](../../crates/sim-components/src/stepper_foc.rs). Derselbe Motor, dieselben zwei Phasen und dasselbe Rastmoment, mit einem Geber an seiner Welle und einem feldorientierten Antrieb: Lage- und Drehzahlregler, Vorsteuerungen, Filter und Überwachung sind die des Servomotors. Im Koordinatensystem des Rotors beim elektrischen Winkel e = N (θ_Geber − θ₀):

```text
i_d = i_a cos e + i_b sin e        L di_d/dt = u_d − R i_d + N ω L i_q
i_q = i_b cos e − i_a sin e        L di_q/dt = u_q − R i_q − N ω L i_d − k_e ω
τ   = k_t i_q − T_d sin 4e         |i| ≤ min(motor.max_current_a, ratings.drive_max_current_a),  |u| ≤ U
```

(Bodson, Chiasson, Novotnak, Rekowski, „High-performance nonlinear feedback control of a permanent magnet stepper motor“, IEEE Transactions on Control Systems Technology 1, 1993.) Der Momentensollwert verlangt i_q = τ / k_t; i_d ist 0. Ein PI-Regler je Achse (`drive.current_kp_v_a` = L / T, `current_tn_s` = L / R) gibt den Strom an, den jede Achse am Ende des Stromreglertakts haben soll, und die Spannungen, die die Phasen dorthin bringen, während sich der Rotor weiterdreht, werden exakt ausgerechnet wie die des gesteuerten Choppers: Fünfzig elektrische Umdrehungen je Umdrehung sind 0,3 rad in einem Takt von 62,5 µs bei 1000 min⁻¹, zu viel für eine Entkopplung, die einen Takt zu spät kommt. `drive.current_delay_cycles` hält die Spannungen zurück wie beim Servomotor. Der Spannungszeiger wird innerhalb der Versorgung gehalten, die d-Achse zuerst; eine Achse, die gekürzt wird, hält ihren Integrator an. Das Rastmoment kennt der Antrieb nicht: Der Drehzahlregler arbeitet dagegen.

**Feldschwächung** (`effects.field_weakening`): Über der Drehzahl, bei der die Spannung aufgebraucht ist, nimmt ein negatives i_d die Gegen-EMK zurück, das kleinste, das die Spannung für das verlangte i_q übrig lässt, innerhalb des Stromkreises. Die Rotorzähne sind die Polpaare, und beide Achsen haben die Induktivität der Wicklung (`motor.pole_pairs` und `d_inductance_h` gehören dem Servomotor und werden nicht gelesen). Festo druckt das Spitzenmoment des EMMT-ST bei 48 V ohne und mit ihr, ein Motor mit Namen bringt also die Kurve mit, die zum Schalter passt: Der EMMT-ST-57-M gibt ohne sie über 2600 min⁻¹ nichts und mit ihr 0,24 N m bei 3782 min⁻¹.

**Kennlinie und Prüfurteile.** Die Kennlinie ist k_t mal dem höchsten i_q, das die beiden Kreise im stationären Zustand lassen, bis zu `drive.peak_torque_nm` und der gedruckten Kurve des Herstellers. Ein geregelter Rotor fällt unter einer Last, die er nicht tragen kann, nicht aus dem Tritt, er eilt nach; es gibt also keinen Lastwinkel zu beurteilen (`stepper-synchronism` wird nicht gemacht). `stepper-torque-reserve` verlangt, dass der Anteil der Kennlinie, der an der ungünstigsten Stelle des Zyklus frei bleibt, 1 − max(|τ| / τ_max(ω)), mindestens `ratings.stepper_torque_reserve` ist. Ein Schleppfehler, ein Überstrom, ein Halt oder ein Fehler wirkt wie an einem Servomotor ([Überwachungen des Antriebs](#hindernisse-und-kollision)). Ein Geber, der gerutscht ist oder stillsteht, oder ein falscher Kommutierungswinkel dreht den Stromzeiger gegen das Feld um N mal den Winkel an der Welle: 1,8° an der Welle sind 90° und kein Moment.

Annahmen: eine Induktivität für beide Achsen (kein Reluktanzmoment), keine Sättigung, keine Eisenverluste, der Antrieb kennt R, L und k_e genau. Tests (`stepper_foc::tests`, `motor_kinds.rs`, `catalog_elements.rs`): [Validierung](validierung.md).

### Asynchronmotor

`motor.kind = "induction"`. Quelle: [`induction.rs`](../../crates/sim-components/src/induction.rs). Das übliche d-q-Modell mit Ständer- und Läuferfluss als Zuständen, in dem Koordinatensystem, das der Umrichter mit der elektrischen Kreisfrequenz ω_k dreht, amplitudeninvariant (die Länge eines Zeigers ist die Amplitude eines Strangs), p Polpaare, ω_r = p ω:

```text
dψ_s/dt = u_s − R_s i_s − j ω_k ψ_s           ψ_s = L_s i_s + L_m i_r,   L_s = L_m + L_σs
dψ_r/dt = −R_r i_r − j (ω_k − ω_r) ψ_r         ψ_r = L_m i_s + L_r i_r,   L_r = L_m + L_σr
τ       = 3/2 p (ψ_s × i_s)                    P = 3/2 u_s · i_s,   Kupferverluste 3/2 (R_s |i_s|² + R_r |i_r|²)
```

R_s ist `motor.resistance_ohm` (mit `effects.winding_heating` erwärmt), R_r, L_m, L_σs, L_σr sind `motor.rotor_resistance_ohm`, `magnetizing_inductance_h`, `stator_leakage_inductance_h`, `rotor_leakage_inductance_h`. Die vier Flüsse werden mit der Mechanik integriert; die Energie schließt mit der magnetischen Energie 3/4 (ψ_s · i_s + ψ_r · i_r). Der Strom des Antriebs ist der Effektivwert des Strangstroms |i_s| / √2; die Amplitude der Strangspannung ist höchstens U_dc / √3.

**U/f** (`drive.induction_control = "vf"`): gesteuert, die Frequenz folgt dem Drehzahlsollwert, ω_k = p ω_set, und die Spannung steigt von der Anhebung (`drive.vf_boost_v`, Volt zwischen den Leitern bei 0 Hz) auf die Bemessungsspannung bei Bemessungsfrequenz (`motor.rated_voltage_v`, `rated_frequency_hz`) und bleibt darüber dort. Mit `drive.vf_slip_compensation` wird die Frequenz um den Bemessungsschlupf (aus der Drehzahl des Typenschilds `drive.rated_speed_rad_s`) mal dem geschätzten durch das Bemessungsmoment angehoben; der Umrichter schätzt das Moment aus seiner eigenen Luftspaltleistung, 3/2 u · i abzüglich der Kupferverluste des Ständers, durch die synchrone Drehzahl, in erster Ordnung mit `drive.slip_compensation_filter_s` gefiltert (fehlend: L_r / R_r des Läufers; ungefiltert schwingt die Kompensation mit einigen Hertz). Der Läufer bleibt auf der Moment-Schlupf-Kurve des Ersatzschaltbilds zurück; die Kloss'sche Formel τ = 2 τ_b / (s / s_b + s_b / s) gilt bei vernachlässigtem R_s.

**Feldorientiert** (`"foc"`): Der Antrieb modelliert den Läuferfluss, dψ̂/dt = (R_r / L_r)(L_m i_sd − ψ̂), dreht sein Koordinatensystem mit ihm um den Schlupf, den das Modell gibt, ω_k = ω_r + R_r L_m i_sq / (L_r ψ̂), und regelt i_sd für den Fluss (den Bemessungsfluss bis zur Bemessungsfrequenz, darüber mit 1/ω fallend: Feldschwächung, und schwächer nur, wo Spannungs- und Stromkreis bei diesem Fluss keinen Raum für das verlangte Moment lassen: der größte Fluss, der ihn lässt, `control_flux`) und i_sq für das Moment τ = 3/2 p (L_m / L_r) ψ i_sq, beide innerhalb der Stromgrenze (die kleinere aus `motor.max_current_a` und der des Antriebs). PI-Stromregler mit der Entkopplung, die das Modell gibt: σ L_s di/dt = u − R_σ i + Kopplung, σ L_s = L_s − L_m² / L_r, R_σ = R_s + (L_m / L_r)² R_r; `drive.current_kp_v_a` = σ L_s / T und `current_tn_s` = σ L_s / R_σ geben dem Stromregelkreis die Zeitkonstante T. Darüber laufen Drehzahl- und Lageregler des Servoantriebs.

**Momentenkennlinie.** Die Kippkurve: die Thevenin-Form des Ersatzschaltbilds mit R_s, τ_b = 3/2 p / ω_e · U_th² / (2 (R_th + |R_th + j (X_th + X_σr)|)), bei der Spannung der U/f-Kennlinie (U/f) oder der des Umrichters (feldorientiert, dann auch die Stromgrenze beim Flusssollwert), und das Spitzenmoment `drive.peak_torque_nm`. U/f nimmt das Maximum über den Schlupf: Die Ständerfrequenz läuft dem Läufer um ihn voraus, die Spannung ist also die des U/f-Gesetzes bei ω_r + Schlupf, und die Kurve ist das beste Moment der Schaltung über diesen Schlupf, treibend und generatorisch getrennt (bei 10 rad/s 17,95 N m treibend, wo das Kippmoment bei der Frequenz des Läufers selbst 7,79 gab; generatorisch bei Bemessungsspannung und -frequenz −52,0 N m gegen −27,1). Feldorientiert nimmt die Kurve den Fluss des größten Moments (`flux_setpoint`): den Bemessungsfluss bis zur Bemessungsfrequenz und darüber mit 1/ω fallend, und schwächer, wo der Spannungskreis U_dc / sqrt(3) des Umrichters und der Stromkreis bei schwächerem Fluss mehr Moment lassen, der Scheitel von ψ · i_q(ψ) (i_q das Größte, das beide Kreise bei ψ lassen, i_d = ψ / L_m, treibend; ein Goldener Schnitt findet den Scheitel, und gesucht wird nicht, wo es der Bemessungsfluss ist: die Spannung bindet nicht, und i_d ist höchstens die Stromamplitude durch √2). Die Regelung behält den Bemessungsfluss (über der Bemessungsfrequenz seine Grenze 1/ω), solange die Kreise bei ihm Raum für das verlangte Moment lassen, und schwächt ihn nur so weit, wie dieses Moment es braucht, auf den größten Fluss, der ihn lässt (`control_flux`, ein eingeschlossenes Sekantenverfahren, Illinois, zwischen der Grenze und dem Fluss des größten Moments: eine Handvoll Auswertungen, wo eine Bisektion 30 brauchte); nach dem Moment der Kurve gefragt setzt sie den Fluss der Kurve, und der q-Strom wird auf dem gehalten, was die Kreise beim gesetzten Fluss lassen, Kurve und abgegebenes Moment stimmen also überein (in einem Lauf auf 1 % bei 110 bis 150 rad/s am Zwischenkreis von 540 V, `asked_for_the_curves_torque_the_field_oriented_control_delivers_it`). An einem Zwischenkreis von 540 V lässt der Bemessungsfluss 0,995 Wb bei 115 rad/s 23,05 N m und 0,774 Wb 27,29 N m, den die Regelung setzt, wenn dieses Moment verlangt wird (vorher sagte die Kurve 25 N m, und ein mit 0,9 der Spannung auf der d-Achse gehaltener Fluss gab kein rundes Moment); bei 140 rad/s 7,24 N m gegen 20,68 N m bei 0,650 Wb; bei 60 rad/s bindet der Stromkreis, und der Bemessungsfluss bleibt. Der U/f-Durchlauf ist gegen das Kippmoment nach Thevenin bei fester Frequenz und gegen einen dichten Durchlauf geprüft (`the_v_f_scan_agrees_with_the_thevenin_breakdown_and_a_dense_sweep`). Der Maximalstrom des Antriebs begrenzt die Kurve über die Ströme, nicht über die Drehmomentkonstante des Servomotors. **Wärme**: Die Kupferverluste von Ständer und Läufer erwärmen die eine Wicklung; Bezug sind die Kupferverluste am Punkt des Typenschilds (Bemessungsspannung, -frequenz und -schlupf) aus dem Ersatzschaltbild, die sie auf ihre Bemessungsübertemperatur bringen (`Drive::thermal_current`).

**Eisenverluste und Wärme.** Mit `effects.iron_loss` verliert das Eisen des Ständers P_Fe = `motor.rated_iron_loss_w` · (|ψ_s| ω_N / U_N)² · (f / f_N)^1,5: der Fluss im Quadrat, der Exponent der Frequenz zwischen Hysterese (1) und Wirbelströmen (2), wie beim Servomotor. Der Umrichter speist das zusätzlich zu P; der Strom dafür neben dem Magnetisierungsstrom bleibt weg. Den Bemessungswert druckt kein Hersteller: Ein Motor mit Namen nimmt 20 % seiner Verluste P (1/η − 1) bei voller Last, den Durchschnitt üblicher Motoren (eine Schätzung, 15 bis 25 %), und R_s verliert diesen Anteil, wo es aus den Verlusten folgt. Aus den Wirkungsgraden bei Teillast folgt er nicht: Neben dem Kupferverlust des Magnetisierungsstroms bleibt bei den Motoren mit sechs und acht Polen im Leerlauf nichts übrig. Mit `effects.motor_thermal_nodes` heizt nur das Kupfer des Ständers die Wicklung: Der Kupferverlust des Läufers und der des Eisens gehen in den Knoten des Gehäuses, von dessen Übertemperatur die Wicklung 1 − s sieht. Am Punkt des Typenschilds stellt sich der Motor so oder so auf seine Bemessungsübertemperatur ein. Der Widerstand des Läufers wird nicht erwärmt (bei Volllast ist er wärmer als der Ständer, sein Verlust und der Schlupf sind also etwas zu klein), und sein Eisen, das nur die Schlupffrequenz sieht, verliert nichts.

Annahmen: keine Sättigung von L_m, keine Stromverdrängung in den Läuferstäben (R_r konstant); U/f ohne Stromgrenzregler; der feldorientierte Antrieb kennt die Parameter des Motors genau (keine Verstimmung, außer die Werte der Konfiguration unterscheiden sich von denen des Motors, was sie hier nicht können). Tests (`induction::tests`, ein vierpoliger Motor von 1,5 kW mit runden Zahlen): synchrone Drehzahl 1500 1/min und Bemessungsschlupf 4 % vom Typenschild; Kloss mit R_s = 0 bei drei Schlüpfen auf 0,2 % (τ_b = 37,96 N m bei s_b = 0,2846) und das Kippmoment mit R_s, 27,10 N m, gegen den Scheitel der Kurve; der Anlaufstrom 22,385 A Amplitude (15,83 A effektiv); ein Lastsprung von 5 N m kostet unter U/f von Hand 2,947 rad/s Schlupf (auf 6 %) und kompensiert weniger als 0,4 rad/s; der Fluss baut sich mit L_r / R_r = 134 ms auf (63,2 % nach einer, 95 % nach drei); ein Momentensprung antwortet mit den 0,5 ms des Stromregelkreises.

**Maschinendateien und Prüfurteile.** [`machines/stepper-axis.toml`](../../machines/stepper-axis.toml) (ein NEMA-23-Schrittmotor an einer kleinen Riemenachse, 48 V, 16 Mikroschritte), [`machines/stepper-servo-axis.toml`](../../machines/stepper-servo-axis.toml) (dieselbe Achse mit einem geregelten EMMT-ST-57-M von Festo, dreimal so schnell) und [`machines/induction-lift.toml`](../../machines/induction-lift.toml) (ein vierpoliger Motor von 1,5 kW, Getriebe 10, senkrechtes Riemenhubwerk, feldorientiert), mit `[estimate]`-Werten. Die S1-Prüfung von Siemens („motor-s1“) gilt einem Servomotor und wird für die anderen Arten nicht gemacht; „stepper-synchronism“ beurteilt den höchsten Lastwinkel eines Schrittmotors über den Durchlauf gegen den Kippwinkel π/2 (über π hat er Schritte verloren). Tests: `crates/sim-machines/tests/motor_kinds.rs`.
### Start, Disable, Enable

Ein Antrieb beginnt in Ruhe und gibt schon das Moment, das die Last hält, eine hängende Achse sackt also nicht ab: Der Integrator des Drehzahlreglers, das Momentenfilter und die Verzögerung halten dieses Moment, Integrator, Ausgang und Verzögerung des Stromreglers die Spannung R(ϑ) · i, die seinen Strom hält, mit dem Widerstand der Wicklung bei ihrer Starttemperatur (vor dem 14. November 2026 dem kalten: Eine warm gestartete oder eingeschaltete Wicklung begann mit einem Sprung von (R(ϑ) − R) i). Beim Start ist das Haltemoment das Gleichgewicht der Maschine in der Lage, in der das Werkzeug steht (seit dem 15. November 2026; vorher in der Lage, die die Motorgeber lesen, der Vorwärtstransformation der Motorwinkel, die durch die Verdrehung des Getriebes oder die Dehnung eines Riemens einige Mikrometer daneben liegt: an der Einzelachse mit ihrem Spiel 8,7 µm, 5,3e-4 N m gegen 0,8e-4 N m Rastmoment und Zahneingriff). Ein Enable hat keinen Maschinenzustand und hält in der Lage, die die Geber lesen. Beim Start hat der Zwischenkreis die Nennspannung: Die ½ L i² des Haltestroms wird ihm nur bei einem Enable entnommen (unten). Abgeschaltete Antriebe haben kein Moment, keinen Strom und keine Spannung; ihre Wicklungen kühlen ab (mit `effects.winding_heating`), und ihre Zwischenkreise entladen sich (mit `effects.dc_link`). Der Strom in einer Wicklung läuft, wenn die Impulse aufhören, binnen Mikrosekunden über die Dioden des Umrichters in den Zwischenkreis frei, im ersten abgeschalteten Schritt wird also seine Energie ½ L i² zurückgespeist (die Leistung des Antriebs ist in diesem Schritt −½ L i² / dt; ohne simulierten Zwischenkreis geht sie in die Versorgung zurück). Enable startet die Regler neu, haltend, wo die Motoren stehen; eine Wicklung behält ihre Temperatur und ein Zwischenkreis seine Ladung, abzüglich der ½ L i² des Stroms, der die Last hält (unter der Nennspannung gleicht der Gleichrichter das im nächsten Schritt aus). Ein Antrieb, der abgeschaltet hat und wieder eingeschaltet wird, während sein Kreis noch über der Abschaltschwelle liegt, schaltet wieder ab, wenn ihn der Chopper nicht innerhalb des Schritts darunter bringt. Test: `disable_and_enable_conserve_the_electrical_energy` (Wicklungen plus Kondensatoren über Disable und Enable, auf 1e-9 relativ).

## Halte

`Command::Halt(category)` hält die Maschine an, wie es ein Servoantrieb tut, nach den Stoppkategorien der IEC 60204-1 (`sim-cli run --stop-at SECONDS --stop-category N`, `sim-cli stop`, `command.stop_category` der FMU, `ks.Sim.stop`, der OPC-UA-Knoten `command.stop_category`). Eine laufende Bewegung, Bahn oder ein laufender Zyklus wird in jeder verworfen.

- **Kategorie 0** (SINAMICS STO / OFF2): das Moment sofort weg, wie `Command::Disable`. Die Motoren laufen gegen das aus, was sie hält (Reibung, Schwerkraft, der Prozess), bis die Haltebremsen einfallen.
- **Kategorie 1** (OFF3, dann aus; wie SS1): Der Drehzahlsollwert jedes Antriebs fährt von der Drehzahl, die er misst, an seiner OFF3-Rampe herunter, ω_rated / `drive.off3_ramp_s` (dieselbe Rampe wie die Fehlerreaktion `"off3"`, wie auch immer `drive.fault_reaction` ist), Drehzahl- und Stromregler folgen ihr mit ihren Momenten- und Stromgrenzen (denen des Antriebs: das `torque_limit` eines Abschnitts auf dem Weg zum Festanschlag endet mit dem Zyklus), Zwischenkreis und Bremschopper wie in jeder Bewegung (der Lageregelkreis offen). Ist jede Rampe bei null und jeder Motor unter `drive.pulse_off_speed_rad_s`, sollen die Bremsen halten, während das Moment noch anliegt; nach `brake.engage_delay_s` geht das Moment weg. Läuft vorher `drive.ss1_time_s` ab, geht das Moment dann weg, und die Bremsen sollen im selben Augenblick halten, wie es der Zeitgeber von SS1 tut.
- **Kategorie 2**: Die Steuerung bremst den Plan ab, die Antriebe bleiben an. Von dort, wo der Plan mit seiner Geschwindigkeit v steht, verzögert jede Achse gleichmäßig in T = max_i |v_i| / a_max,i zur Ruhe (die Achsgrenzen `axis.*.max_acceleration_*`), das Werkzeug behält also seine Richtung und hält |v| T / 2 weiter; dann bleibt es dort mit anliegendem Moment stehen. Ein Halt, der außerhalb des Bereichs der Achsen enden würde, endet in T, halbiert, bis er innerhalb liegt (höchstens 8-mal). Die Verzögerung setzt sprunghaft ein und aus (keine Ruckgrenze).

```text
Kategorie 1: s = v² / (2 a) + Nachlauf   t = v / a + Nachlauf   a = ω_rated / off3_ramp_s · (Last je Motorwinkel)
Kategorie 2: s = v T / 2               T = max_i |v_i| / a_max,i
Kategorie 0: s = v t_d − F t_d² / (2 m) + m v₁² / (2 (F + F_b))      v₁ = v − F t_d / m
```

mit F, dem, was die Achse hält (Reibung), F_b, dem Moment der Bremse am Schlitten, und t_d, der Einfallverzögerung der Bremse. Der Drehzahlregler folgt einer Rampe etwas verzögert, die Spitzenverzögerung über 1 ms überschwingt die der Rampe an ihrem Anfang also (6,0 gegen 5 m/s² an der Einzelachse unten); in Kategorie 2 folgt der Lageregler den Sprüngen der Verzögerung im Plan auf dieselbe Weise (13,3 gegen 10 m/s²).

**Verzögerungen der Bremse** (`effects.brake_delay`, als Vorgabe aus): Die Bremsen fallen `brake.engage_delay_s` ein, nachdem sie halten sollen (die Antriebe aus oder das Ende eines Halts der Kategorie 1), und lösen sich `brake.release_delay_s`, nachdem sie loslassen sollen (die Antriebe wieder an), auf den nächsten Grundschritt; das Bremsenmodell unter [Haltebremsen](#haltebremsen) ist unverändert. Inzwischen fällt eine abgeschaltete hängende Achse: g_eff t_d² / 2, g_eff das Gewicht abzüglich dessen, was die Reibung hält, durch die bewegte Masse; ein wieder eingeschalteter Antrieb hält gegen die Bremse, bis sie loslässt. Ausgeschaltet oder mit beiden Verzögerungen 0 folgen die Bremsen den Antrieben wie zuvor innerhalb des Schritts. Die Untersuchungen eines Halts (`stop::study`, `stop::worst_case`, der Sicherheitsabstand, der Netzausfall von `networks`) zählen die Einfallverzögerung mit, was auch immer der Schalter sagt, und nennen das (`stop::with_brake_delay`).

Der Zustand des Halts (der Zeitgeber von SS1, der der Bremsen) gehört der Steuerung und geht mit ihrer Momentaufnahme. Tests an der starren, verlustfreien Einzelachse (`ideal_rigid`: 6,125 kg reduzierte Masse, 4 kg Schlitten), jeder mit herausgenommenem Teil durchgefallen gesehen:

| Test | Von Hand | Simuliert |
| --- | --- | --- |
| `the_stops_travel_the_hand_calculated_distance_in_the_hand_calculated_time` | Kategorie 1 bei 1 m/s, Rampe 0,2512 s von 314 rad/s = 5 m/s²: 0,1 m in 0,2 s; Kategorie 2 mit 10 m/s²: 0,05 m in 0,1 s | auf 3 %; der letzte 1 mm/s des Werkzeugs in Kategorie 2 auf 20 % der Zeit (der Nachlauf des Lagereglers) |
| `a_category_0_stop_coasts_the_hand_calculated_distance_with_the_brake_delay` | 10 N Reibung, 50 N Bremse, 0,03 s Verzögerung: 0,075435 m; ohne Verzögerung 0,051042 m | auf 1 % |
| `a_hanging_axis_sags_by_hand_while_its_brake_engages` | senkrecht, 39,227 N Gewicht abzüglich 10 N Reibung auf 6,125 kg: 2,1473 mm in 0,03 s (480 Schritte) | auf 2 % |
| `a_category_1_stop_brings_the_hand_calculated_energy_to_the_dc_link` | 3,0625 J abzüglich 0,0593 J Kupferverluste: 470 µF auf 191,95 V; 4,7 µF: der Widerstand 2,9412 J | auf 0,3 V und 2 % |

**Anhalteweg** (`sim-cli stop MACHINE [--category N] [--points N]`, `stop::study`): Der Zyklus (oder der `[path]`, oder `--path FILE`) läuft einmal, bis zu seinem Ende, wie lang er auch ist (über einer simulierten Stunde wird er abgelehnt; bis zum 24. Dezember 2026 wurde nur seine erste Minute betrachtet), und wo die Antriebe unterwegs abschalten, bleibt der Rest ungesehen, das Ergebnis sagt es und nichts besteht; die Augenblicke, in denen jede Werkzeugachse am schnellsten ist, in denen kinetische plus potentielle Energie der Maschine (`Machine::energy`) am größten ist, und N gleichmäßig über den Durchlauf verteilte Augenblicke (als Vorgabe 20) werden als Momentaufnahmen eines zweiten, gleichen Laufs behalten, und aus jeder läuft der Halt, bis jede Achse 0,1 s lang unter 10 mm/s oder 0,01 rad/s bleibt (`safety.standstill_speed_m_s`, `_rad_s`: eine absolute Geschwindigkeit, denn als Anteil der eigenen der Achse gölte eine schnelle Achse als stehend, die noch verletzt; eine Achse, die umgekehrt ist und an ihrem Riemen und ihrer Bremse schwingt, steht, solange sie innerhalb von 1 mm oder 1 mrad um ihre letzte Umkehr bleibt, `safety.standstill_window_m`, `_rad`, wie der sichere Betriebshalt eines Antriebs einen Ort überwacht), höchstens für seinen Horizont: das Dreifache der längsten OFF3-Rampe der Antriebe aus den Drehzahlen der Motoren beim Auslösen (`drive.off3_ramp_s` zählt von der Bemessungsdrehzahl) plus der Einfallverzögerung der Bremsen und der Geschwindigkeit jeder Werkzeugachse durch ihre Beschleunigungsgrenze, mindestens 3 s, plus die 0,1 s. Ein Halt, der sich dann noch bewegt, ist nicht zu Ende (`Stop::ended`, `stood` der CSV): Sein Weg und seine Zeit sind, wozu er gekommen war, und sowohl `stopping-distance` als auch `stop-dc-link` bestehen nicht. Bis zum 13. Dezember 2026 wurde jeder Halt nach 3 s abgeschnitten (der Halt der Kategorie 1 des Wicklers an seiner OFF3-Rampe von 5 s las 3,0 s, jetzt 4,93 s; er verlässt auch den Bereich der Bahn, besteht also deswegen nicht); die Einzelachse an einer Rampe von 5 s aus 1 m/s 1,872 m (von Hand 1,870 m nach 3 s) und jetzt 1,992 m in 3,93 s (von Hand 1,990 m, 3,98 s; `a_stop_on_a_five_second_ramp_is_followed_until_it_stands`). Ein Auslaufen ohne Reibung oder Bremse beendet keinen Halt und besteht nicht (`a_stop_that_does_not_end_is_flagged_and_fails_the_stopping_distance`). Je Halt: wie weit das Werkzeug von dort kam, wo es beim Auslösen war, über die Achsen in Metern (an einer Maschine ohne eine solche über alle Achsen), und wie weit jede Achse kam, der größte Abstand (nicht der Weg, damit sich Schwingen nicht aufaddiert), die Anhaltezeit, die Spitzenverzögerung über 1 ms, ob eine Achse um mehr als `Machine::setpoint_slack` über ihren Bereich hinausging (ein Endanschlag), die Spitzenspannung des Zwischenkreises und die Energie der Bremswiderstände, und ob ein Antrieb abgeschaltet hat (er läuft dann aus wie ein abgeschalteter Antrieb). Der ungünstigste ist der Halt mit dem längsten Weg des Werkzeugs; `stopping-distance` beurteilt ihn gegen `ratings.max_stopping_distance_m`, wo die Konfiguration es hat (an einer Maschine ohne Achse in m, wo der Weg in rad steht, gegen `ratings.max_stopping_angle_rad`), und besteht nicht, sobald irgendein Halt in einen Endanschlag ging, weil der Anschlag den Weg dieses Halts abschneidet, und `stop-dc-link` (mit `effects.dc_link`) die höchste Zwischenkreisspannung der Halte gegen die Abschaltschwelle, nicht bestanden, wenn ein Halt einen Antrieb abgeschaltet hat. `brake-work` beurteilt je Motor die größte Arbeit, die seine Haltebremse in einem Halt aufnahm, die Summe aus ihrem Moment mal dem Rutschwinkel je Schritt (m v² / 2 des Bewegten beim Einfallen, abwärts dazu m g h; `a_brake_s_work_is_the_energy_it_stops`), gegen `ratings.brake_max_work_j`; ohne den Schlüssel wird die Arbeit genannt und nicht beurteilt. Die Einfallverzögerung der Bremsen zählt, was auch immer `effects.brake_delay` sagt.

## T-Portal

Quelle: [`machine-t-gantry/src/lib.rs`](../../crates/machine-t-gantry/src/lib.rs).

Zwei feste Motoren A (links) und B (rechts) an den Enden des X-Trägers treiben einen Riemen. Die Riemenenden sind oben an der Z-Achse geklemmt, und unten an der Z-Achse läuft er um eine Umlenkrolle:

```text
Klemmung → Schlittenrolle → Motor A → Schlittenrolle → untere Z-Rolle → Schlittenrolle → Motor B → Schlittenrolle → Klemmung
```

### Kinematik

Mit den Winkeln a und b der Riemenscheiben hinter dem Getriebe:

```text
x = r/2 · (a + b)          z = r/2 · (a − b)
φ_A = i/r · (x + z)        φ_B = i/r · (x − z)         Winkel der Motorwellen
```

Beide Motoren in dieselbe Richtung bewegen X, gegeneinander bewegen sie Z. Mit einem dehnbaren Riemen gilt das nur im Mittel: Motorwinkel, Scheibenwinkel und Lagen der Last sind getrennte Zustände.

### Die drei Riemenabschnitte

Die beiden Motorscheiben teilen den Riemen in drei Abschnitte gleicher Spannung. Mit s = `span_min_m`, S_x und S_z den Hüben:

| Abschnitt | Von → nach | Geometrische Länge | Eingelaufener Riemen |
| --- | --- | --- | --- |
| 1 | Klemmung → Motor A | 2s + x + z | + r_mat · a |
| 2 | Motor A → Motor B | 4s + S_x + 2 S_z − 2z | − r_mat · a + r_mat · b |
| 3 | Motor B → Klemmung | 2s + S_x − x + z | − r_mat · b |

Die Gesamtlänge hängt nicht von der Lage ab. Mit der Zahnsteifigkeit bekommen die Abschnitte 1 und 3 eine Zahnlänge und Abschnitt 2 zwei.

```text
F_x = T₃ − T₁                          Riemenkraft am Schlitten
F_z = 2 T₂ − T₁ − T₃                   Riemenkraft an der Z-Achse
τ_A = r_mat · (M₁ − M₂)                Riemenmoment an Scheibe A (M: Materialkraft)
τ_B = r_mat · (M₂ − M₃)                Riemenmoment an Scheibe B
```

Riemenmasse: Die Hälfte des freien Riemens ist auf jeder Motorscheibe zusammengefasst, J_pulley += ½ · ρ · L_total · r², was für die Trume exakt ist, die sich mit der Geschwindigkeit der Scheibe bewegen. Trum für Trum längs des Riemenwegs summiert (`belt_mass`), bewegen sich die Trume an der Klemmung mit ihr, (v_x, v_z), die oberen mit den Umfangsgeschwindigkeiten der Scheiben v_x ± v_z und die unteren mit −(v_x ± v_z) zurück, und die Trume an der Z-Achse hinunter, die an den unteren Schlittenrollen mit 2v_x ± v_z vorbeilaufen, mit (v_x, 2v_x + v_z) und (v_x, −(2v_x − v_z)): 2T / ρ = L_total (v_x² + v_z²) + 8 (s + s_z − z) v_x² + 4 (2x − s_x) v_x v_z (s das freie Trum an jedem Ende, s_x, s_z die Hübe). Über das Zusammengefasste hinaus ist das T = ½ m_xx v_x² + m_xz v_x v_z mit m_xx = 8ρ (s + s_z − z) und m_xz = 2ρ (2x − s_x): der X-Koeffizient insgesamt ρ (L_total + 8 (s + s_z − z)) und das gemischte Glied 2ρ (2x − s_x) v_x v_z. Die Lagrange-Gleichungen geben die Geschwindigkeitsglieder 8ρ v_x v_z auf X und −8ρ v_x² auf Z. Wo das Gestell mit q' schwankt, schwankt der ganze Riemen mit, was ρ (4s + 2s_z) q' v_x (die senkrechten Trume; die waagerechten heben sich auf) und ½ ρ L_total q'² hinzufügt. Beide Modelle, die Energie, die Eigenformen, der Impuls des Gestells (für einen [nachgiebigen Grund](#nachgiebiger-grund)) und die Vorsteuerung bei Geschwindigkeit (`feedforward_torque_moving`) haben das alles; die Maschinendatei summiert es ebenso aus den Geschwindigkeiten ihrer Trume über dem Boden ([Maschinendateien](maschinendateien.md)).

Riemengewicht: Die senkrechten Trume hängen von der Klemmung, s + z lang bis zu den oberen Schlittenrollen, und von den unteren Rollen bis zum unteren Ende von Z, s + s_z − z lang; die waagerechten behalten ihre Höhe. Das Potential des Riemens ist ρ g ((s + z)² − (s + s_z − z)²) + const = ρ g (2s + s_z)(2z − s_z) + const, der Riemen trägt also W_z = (m_z + ρ (4s + 2s_z)) g, das Gewicht der Z-Achse und das der mit ihr bewegten Trume (0,128 kg am Standardportal, `z_weight`): Ein Trum hinauf wächst die Spannung um ρ g je Meter, in Ruhe ist also 2T₂ − T₁ − T₃ = W_z (69,902 N, nicht m_z g = 68,647 N) in der Spannung der Abschnitte, wo sie die Scheiben verlassen. Die potentielle Energie ist W_z z, das erste Moment des Gestellimpulses hat ρ (4s + 2s_z) z der Trume, und V + g · c bleibt längs jeder Bewegung gleich (`the_belts_weight_is_at_its_first_moment`; bis zum 21. November bewegten sich die Trume im Impuls ohne ihr Gewicht: V + g · c driftete über den Standardzyklus um 0,4708 J = 0,16 kg · g · 0,3 m). Die Maschinendatei wiegt ihre Trume dort, wo ihr Gestellimpuls sie hat, aus den senkrechten Geschwindigkeiten ihrer Trume (`runs_height`), was auf ihrem Z dieselben 0,16 kg gibt.

### Zustände des elastischen Modells

23 Zustände: die Lagen x, z, a, b, φ_A, φ_B, q, u, w; ihre neun Raten; die beiden LuGre-Zustände der Führungen; der Zähler der schlaffen Zeit; die beiden Bremszustände. Mit `effects.belt_tooth_jump` sechs weitere je Motorscheibe.

- x ist der Schlitten gegen das Gestell. q ist die Auslenkung des Gestells in X.
- u ist der Schwerpunkt der Z-Achse in X gegen den Schlitten.
- w ist die Durchbiegung des Trägers unter dem Schlitten ([senkrechte Eigenschwingung des Trägers](#durchbiegung-des-trägers)).

q, u und w bleiben 0, wenn ihre Effekte aus sind.

### Bewegungsgleichungen

Massen: m_z = Z-Achse + Nutzlast (wenn aufgenommen); m_car der Schlitten; m_c = m_car + bewegte Masse der Energiekette m(x); m_idler,x und m_idler,z die [Umlenkrollen](#umlenkrollen).

Schlitten, Z-Achse, Gestell, neigende Z-Achse und Trägerschwingung, die Lagrange-Gleichungen gemeinsam über (x, z, q, u, w) gelöst, jede Koordinate nur mit ihrem Effekt:

```text
T = ½ m_c v² + ½ m_z (v + u')² + ½ m_idler,x x'² + ½ (m_z + m_idler,z) z'² + ½ m_f q'²      v = x' + q'
  + ½ m_xx x'² + m_xz x' z' + ρ (4s + 2s_z) q' x' + ½ ρ L_total q'²                        die Trume des Riemens (oben)
  + ½ (m_car + m_z + m_b + M_b(x)) w'² − (m_z + m_v) z' w'                                   die Trägerschwingung
M · (x'', z'', q'', u'', w'') = (F_x, F_z, F_q, F_u, F_w)                                    M die Massenmatrix von T
F_x = T₃ − T₁ − F_f,x − F_idler,x − F_chain drag + F_stop,x + F_p,x + m′ v (½ v − x') + 8ρ x' z'
      + ½ M_b′ w'² − ½ k_b′ w²
F_z = 2T₂ − T₁ − T₃ − F_f,z − ½ u² (dk/dz + dc_g/dz) − ½ u² Σ T_i c_i′ − F_idler,z
      + F_p,z (1 + a′ u²) + F_p,x tip′ u + F_stop,z − W_z − 8ρ x'²
F_q = −k_f q − c_f q' + F_p,x − m′ x' v
F_u = tip · F_p,x + 2 a F_p,z u − Σ T_i c_i u − (k(z) + c_g(z)) u − c_u u'
F_w = (m_car + m_z + m_g) g − F_p,z − k_b(x) w − c_b w' − M_b′ x' w'
```

Die Prozesskraft wirkt an der Werkzeugspitze, bei x + q + tip · u, also auf jede davon; die Feder der Neigung wirkt zwischen Schlitten und Z-Achse, nur auf u. Die Umlenkrollen drehen mit der Geschwindigkeit des Riemens am Schlitten vorbei, in der sich das Schwanken des Gestells aufhebt, sie hängen also nur an x'. Ohne `effects.tool_flex` (und `effects.z_axis_bending`) sitzt m_z auf v, und u bleibt 0; ohne `effects.frame_compliance` bleibt q 0. c_g ist die [Pendelsteifigkeit](#neigende-z-achse) der Neigung, c_i und a die geometrische Steifigkeit der Riementrume und das Anheben der Spitze, k_b, M_b und c_b die [Trägerschwingung](#durchbiegung-des-trägers), m_b, m_v und m_g die auf ihr mitgehenden Massen des Riemens.

Riemenscheiben und Motorwellen, für k = A, B:

```text
J_pulley · d²θ_k/dt² = τ_gear,out + τ_belt,k + r · F_mesh(r · θ_k)
J_rotor  · d²φ_k/dt² = ripple(τ_motor,k, φ_k) − τ_gear,rotor − τ_shaft(dφ_k/dt) − τ_brake,k
```

### Gestellschwingung

`effects.frame_compliance`: Der Träger und seine Befestigung sind eine Masse `frame.mass_kg` an einer Feder `frame.stiffness_n_m` mit Dämpfung, nur in X. Riemen, Führung, Umlenkrollen, Energiekette und Endanschlag drücken mit der Kraft, die sie auf den Schlitten geben, auf den Träger zurück. Das ist das eigene Schwanken des Portals, in beiden Richtungen mit dem Riemen gekoppelt. Worauf das ganze Portal steht, ist der [nachgiebige Grund](#nachgiebiger-grund) (`effects.base_compliance`), in Reihe damit.

### Neigende Z-Achse

`effects.tool_flex`: Die Führung der Z-Achse gibt seitlich und im Kippen nach. Eine Kraft im Abstand h vom Schlitten kippt mit dem Hebel h, die Nachgiebigkeit im Schwerpunkt ist also die Summe aus beiden:

```text
h      = z_com_drop_m − z                 Schwerpunkt unter dem Schlitten
h_tool = z_tool_drop_m − z                Werkzeugspitze unter dem Schlitten
k(z)   = 1 / ( 1/k_lat + h²/k_tilt )
tip    = k · ( 1/k_lat + h · h_tool / k_tilt )           Weg der Werkzeugspitze je u
f_z,flex = −½ · u² · dk/dz,     dk/dz = 2 · k² · h / k_tilt
```

Die Achse ist umso weicher, je weiter sie unter dem Schlitten hängt. Die Feder wird steifer, wenn die Z-Achse steigt, was auf Z zurückdrückt (die letzte Zeile; sie hält die Energiebilanz exakt).

Die Z-Achse hängt auch wie ein Pendel: Von der Kraft F = k u der Feder hinausgehalten, steigt ihr Schwerpunkt um F² r(h), r(d) = ½ ∫₀^d θ(s)² ds die Verkürzung des geneigten Stabs (θ(s)/F = h/k_tilt + (h s' − s'²/2)/E I mit s' = min(s, h), mit der 3-Punkt-Regel nach Gauß integriert, dafür exakt). Ihr Gewicht fügt der Neigung neben k die Steifigkeit

```text
c_g(z) = 2 k² m_z g r(h)          (k² m_z g h³ / k_tilt² für eine Führung, die nur kippt)
```

hinzu und −½ u² dc_g/dz auf Z (`lean_weight_stiffness`). Ohne Schwerkraft ist sie 0. **Die X-Lage, die der Simulator angibt, ist die Werkzeugspitze über dem Boden: x + q + tip · u**, und ihre Geschwindigkeit ebenso. Das Werkstück steht auf dem Boden, nicht auf dem Gestell, das Schwanken des Gestells ist also Teil von Bahnfehler, Schleppfehler und Einschwingurteil. q und tip · u sind auch eigene Signale. Die Prozesskraft wirkt an der Werkzeugspitze: Der Anteil `tip` davon biegt die Z-Achse, der Rest schiebt den Schlitten.

Der Knoten `machine.lean` einer Maschinendatei ist dasselbe für jeden Körper, der sich längs einer waagerechten Achse neigt, seine Neigung w neben den Achsen, mit der Masse des Körpers, die sie an seine Achse koppelt, [[M, m e_a], [m e_a^T, m]] · [a; ẅ] = [F; tip · F_p,a − k w − c ẇ] ([Maschinendateien](maschinendateien.md#die-umschlingung-des-riemens-und-eine-sich-neigende-achse)); die Datei des T-Portals gibt die Zahlen dieser Crate auf 1e-9.

`effects.z_axis_bending`: Die Z-Achse biegt sich auch, ein Kragarm vom Schlitten mit der Biegesteifigkeit E I (`tool_flex.z_axis_bending_stiffness_nm2`), in Reihe mit der Nachgiebigkeit der Führung (allein bei ausgeschaltetem `tool_flex`, dessen Steifigkeiten dann unendlich sind):

```text
k(z)   = 1 / ( 1/k_lat + h²/k_tilt + h³/(3 E I) )
tip    = k · ( 1/k_lat + h · h_tool / k_tilt + h² (3 h_tool − h) / (6 E I) )
dk/dz  = k² · ( 2 h / k_tilt + h² / (E I) )
```

Die Z-Achse allein bei z = 0: k = 3 · 1,4e4 / 0,3³ = 1,556e6 N/m, das Werkzeug bewegt sich (3 h_t − h)/(2 h) = 3-mal so weit wie der Schwerpunkt; mit der Führung 1,2206e5 N/m gegen 1,3333e5 ohne die Biegung.

Annahmen: Die Z-Achse ist ein starrer Körper auf einer nachgiebigen Führung (mit `z_axis_bending` ein biegender Kragarm, im Schwerpunkt zusammengefasst, derselbe Zustand u). Nur ihre Neigung in X ist ein Freiheitsgrad, nicht die in Y und keine Drehung als eigener Zustand. Die Nutzlast sitzt in dem für h verwendeten Schwerpunkt.

### Durchbiegung des Trägers

`effects.beam_sag` (elastisches Modell): Der X-Träger ist ein einfeldriger Balken `beam.span_m` zwischen den Stützen, E I `beam.bending_stiffness_nm2`, der Schlitten bei x = 0 `beam.carriage_at_zero_m` von der linken Stütze. Schlitten, Z-Achse, Nutzlast und die daran hängenden Trume des Riemens biegen ihn unter dem Schlitten durch, und um so viel liegt das Werkzeug tiefer:

```text
a = carriage_at_zero + x,  b = L − a
sag(x) = (m_car + m_z + m_g) g · a² b² / (3 E I L)    (L³ / (48 E I) je Newton in der Mitte; m_g der Anteil des Riemens, unten)
z_tool = z − sag(x),   ż_tool = ż − sag'(x) ẋ
```

In Ruhe steht die Z-Achse um sag(x) höher an ihrem Riemen, so dass das Werkzeug in seiner Lage ist. Mit den Standardwerten: 110,15 N, L = 1,3 m, E I = 9,3842e4 N m²: 53,72 µm in der Mitte, 8,96 µm an den Enden des Hubs. Das ist quasistatisch.

Mit `effects.beam_vertical_mode` (elastisches Modell; es nimmt die Schlüssel aus `[beam]` oben auch bei ausgeschaltetem `beam_sag`) ist die erste senkrechte Eigenform des Trägers mit dem Schlitten darauf eine Koordinate w, die Durchbiegung des Trägers unter dem Schlitten (nach unten), und das z der Z-Achse gilt gegen den Schlitten. Ihre Schlüssel: `beam.mass_kg_m` μ (5,33, die des Profils) und `beam.damping_ratio` ζ (0,01). Der Schlitten wird um 0,1 % der Spannweite von den Stützen ferngehalten, wo die Steifigkeit unendlich wäre.

```text
Form φ: die statische Biegelinie des Balkens unter einer Einzellast am Schlitten, dort φ = 1
k(x) = 1 / span_compliance = 3 E I L / (a² b²),   M(x) = μ ∫ φ² ds   (17 μ L / 35 in der Mitte)
T = ½ (m_car + m_z + m_b + M(x)) w'² − (m_z + m_v) z' w' + …,   V = ½ k(x) w² − (m_car + m_z + m_g) g w,   c = 2 ζ √(k (m_car + m_z + m_b + M))
m_v = μ (4 s + 2 s_z) die senkrechten Trume des Riemens,  m_b = m_v + μ (4 s + 2 s_x) / 3,  m_g = m_v + μ (4 s + 2 s_x) / 2
z_tool = z − w (+ das Anheben durch die Neigung)
```

Die Beschleunigung der Z-Achse treibt den Träger also über −m_z, und das Gewicht des Schlittens, der am Träger entlangfährt, über k(x) (eine Kraft −½ k' w² auf x, und ½ M' w'² aus der modalen Masse). In Ruhe ist w die quasistatische Durchbiegung. Von Hand in der Mitte (k = 2,050e6 N/m, M = 3,37 kg, m_car + m_z = 11 kg, die 0,197 kg des Riemens weiter unten): 59,72 Hz mit der Z-Achse auf einem steifen Riemen gehalten (60,13 Hz ohne den auf w mitgehenden Riemen); am Standardriemen geht die eigene Schwingung der Z-Achse dort (79 Hz) über −m_z und die senkrechten Trume auf w mit, und die beiden koppeln mit denselben zwei Massen auf etwa 51 und 130 Hz (M = [[14,563, −7,128], [−7,128, 7]] kg, K = diag(2,050·10⁶, 1,73·10⁶) N/m) (die frühere Schätzung von etwa 100 Hz ließ Schlitten und Z-Achse weg). Die Lagrange-Funktion lässt weg, was die Änderung der Form mit x zur kinetischen Energie beiträgt: eine Kopplung ½ M′ w ẋ ẇ und ½ ∫ μ φₓ² w² ẋ², bei der Durchbiegung von 54 µm von der relativen Größe w / L ≈ 5·10⁻⁵ und 10⁻⁹ der behaltenen Glieder. Der Riemen geht auf w mit (seit dem 21. November 2026, `belt_on_beam`): Seine senkrechten Trume (μ (4 s + 2 s_z) = 0,128 kg) gehen ganz mit dem Schlitten hinunter, in Z mit z' − w' wie die Z-Achse (−0,128 kg mehr zwischen z und w), und seine waagerechten Trume, von den Scheiben an den Stützen zu den Rollen des Schlittens, neigen sich mit ihm, ein Punkt beim Anteil ξ des Wegs geht um ξ w hinunter: ein Drittel von μ (4 s + 2 s_x) = 0,069 kg in der kinetischen Energie, die Hälfte (0,104 kg) im Gewicht auf w, im ersten Moment und im senkrechten Impuls; um y die senkrechten Trume beim x des Schlittens (die Paare ihrer Rollen beiderseits davon), die geneigten Trume μ ẇ Σ len (x_post / 6 + x_idler / 3), ihr schlittenseitiges Ende an der Rolle des Schlittens x_c ∓ d (d = 0,03 m und der Radius der Rolle, wie gezeichnet; bis zum 22. November bei x_c), und ihre Impulse längs X um w tiefer. Das Gewicht auf dem Träger, Schlitten, Z-Achse und diese 0,232 kg, biegt ihn auch quasistatisch durch (`effects.beam_sag`: 53,72 µm in der Mitte). Die Schwingung fällt um 0,68 % (60,13 auf 59,72 Hz); die Längen der Trume ändern sich mit w nur in zweiter Ordnung, weggelassen (`the_belt_riding_on_the_beam_is_in_its_momentum`, `the_beams_vertical_mode_is_where_the_hand_value_has_it`). Die eigene Masse des Trägers bewegt sich mit der Eigenform im Gestellimpuls (senkrechter Impuls −(p₀ ẇ + p₀′ ẋ w), p₀ = μ ∫ φ, 5 μ L / 8 = 4,33 kg in der Mitte, neben den 11 kg, die er trägt); ihr Gewicht an diesen Punkten, −g p₀ w, steht in der potentiellen Energie, und die Feder des Trägers hält die Spannung aus der eigenen Durchbiegung des Trägers, deren gemischtes Glied mit der Eigenform +g p₀ w ist (virtuelle Arbeit, EI u'''' = μ g): Die beiden heben sich auf, V oben und die Dynamik gelten also, und das Potential ändert sich bei jedem x mit −g · dc/dt. ζ ist der Dämpfungsgrad der Eigenform mit Schlitten und Z-Achse auf dem Träger. Die Dämpfung ist die Verlustzeile `power.beam`; das Signal `beam.deflection` ist w.

Die senkrechten Trume des Riemens halten die neigende Z-Achse mit ihrer geometrischen Steifigkeit zurück. Ein Trum geht von einer Schlittenrolle, am Schlitten, wo die Führung kippt, zu einem Punkt der Z-Achse d unter dem Schlitten: der Klemmung (d = −(s + z)) oder der unteren Z-Rolle (d = s + sz − z). Unter der Kraft F = k u der Feder steht dieser Punkt um δ = F g(d) seitlich (g die Nachgiebigkeit der Führung, Kippen und Biegung in diesem Abstand) und ist längs der Z-Achse um F² ρ(d) gestiegen (ρ = ½ ∫ θ² des geneigten Stabs), das Trum ist also um δ²/(2|d|) − sign(d) F² ρ(d) länger, und K_uu gewinnt Σ T_i c_i über die Trume. Eine Führung, die nur kippt, dreht das Ende um die Rolle und lässt das Trum so lang, wie es war; es bleiben die seitliche Nachgiebigkeit der Führung und ihr Produkt mit dem Kippen, c = k² (1/(lateral² |d|) + 2 sign(d) h / (lateral · tilt)) je Trum ohne Biegung: etwa 5 N/m am Standardportal bei z = 0,05 m, 3·10⁻⁵ der Feder der Neigung. Mit `effects.belt_run_offset` (im Auslieferungszustand aus; seit dem 21. November 2026) erreichen die oberen Trume der Abschnitte 1 und 3 die Klemmung e = `tool_flex.belt_offset_m` (0,04 m, der Durchmesser der Scheiben) beiderseits der Linie der Z-Achse. Die Klemmung, über dem Schlitten, dreht mit dem Kippen θ = k u h / tilt der Führung, sie hebt also das Ende des rechten Trums um e θ und senkt das des linken: Abschnitt 3 ist um e k h u / tilt länger und Abschnitt 1 kürzer, in erster Ordnung in u (`lean_offset`; bei z = 0,1 m 0,19704 u). Damit in den Längen folgt der Rest: Die Spannungen geben (T₁ − T₃) e k h / tilt auf die Neigung (und deren Änderung mit z auf Z), die eigene Steifigkeit EA / l der Abschnitte hält die Neigung mit (k₁ + k₃)(e k h / tilt)² und koppelt sie über K_xu = −(k₁ + k₃) e k h / tilt an X, und Dämpfung und Energie gehen mit (`the_belt_runs_offset_puts_their_tension_difference_on_the_lean`). Klein ist das nicht: Die niedrigste Schwingung der Neigung am verlustfreien Portal fällt bei x = 0,9, z = 0,05 m von 18,75 auf 17,55 Hz, darum hat es seinen eigenen Schalter. Ohne ihn liegen die Trume auf der Linie. Der senkrechte Teil der Prozesskraft leistet Arbeit am Anheben a(z) u² der Spitze (der geneigte Stab verkürzt sich um θ² d / 2): Er steht in den Gleichungen der Neigung und der Z-Achse, in den Eigenformen und in der Prozesszeile der Bilanz, und `tool_state` hat das Anheben in der Höhe des Werkzeugs.

Die Eigenformen, die die Maschine angibt (`modes`; die niedrigste ist `resonance_hz`, die des Input Shapers), sind die verallgemeinerten Eigenwerte K v = ω² M v über die elastischen Koordinaten, die das Modell in dieser Lage hat (die Scheiben als gehalten genommen): der Schlitten x auf dem Gestell, das z der Z-Achse an ihrem Riemen, mit `effects.frame_compliance` das Schwanken q des Gestells, mit der neigenden Z-Achse ihre Neigung u:

```text
T wie in den Bewegungsgleichungen, mit den Trumen des Riemens; die Scheiben und der auf ihnen zusammengefasste Riemen stehen
K = Σ k_i g_i g_iᵀ + k_f e_q e_qᵀ + k_u e_u e_uᵀ,  k_i = EA / l_i (l_i der ungedehnte Riemen des Abschnitts in Ruhe)
g₁ = (1, 1), g₂ = (0, −2), g₃ = (−1, 1)          in (x, z): die Längen der Abschnitte ändern sich mit x + z, −2z, −x + z
K_xx = k₁ + k₃,  K_xz = k₁ − k₃,  K_zz = k₁ + 4k₂ + k₃
ζ = vᵀ C v / (2 ω vᵀ M v)
```

Angegeben werden nur Eigenformen, die das Werkzeug bewegen (längs X um x + q + tip · u, oder längs Z), so dass der Input Shaper auf die niedrigste zielt, die das tut, und der zweite Shaper auf die nächste. Mit dem Standardgestell und der neigenden Z-Achse sind das vier: das Gestell, das mit dem Schlitten darauf schwankt, der Schlitten, der gegen das Gestell schwankt, während sich die Z-Achse neigt, die Z-Achse an ihrem Riemen, die Neigung der Z-Achse gegen den Schlitten. Von Hand ohne die Neigung bei x = 0,5 m, z = 0,25 m, in (x, q): M = [[11,32, 11,16], [11,16, 41,42]] kg (11 kg, die Trume des Riemens 0,32 kg auf x, die 0,42 kg des ganzen schwankenden Riemens, die Kopplung seiner 1,6 m senkrechten Trume), K = diag(k_b, 7,4·10⁵) mit k_b = 2 · 5·10⁵ / l, l = 1,05 / (1 + 282,84 / 5·10⁵) m: 20,60 Hz und 55,64 Hz (die Schwingung der Z-Achse am Riemen darüber). Gegen die eigenen linearisierten Gleichungen des Modells in Ruhe (`the_modes_are_those_of_the_linearised_derivatives_with_the_pulleys_held`), verlustfrei mit ausgeschaltetem Spiel: 18,75 / 30,68 / 76,05 / 116,30 Hz bei x = 0,9 m, z = 0,05 m und 20,53 / 53,23 / 83,05 / 201,02 Hz bei (0,5; 0,25); ohne die Masse des Riemens 18,81 / 30,79 / 78,52 / 119,47 und 20,64 / 53,91 / 83,05 / 206,56 Hz, wie sie eine unabhängige Referenz hat (`crates/machine-t-gantry/reference/modes_reference.py`, auf 1e-5 Hz). C enthält die Dämpfung der beiden Abschnitte auf denselben g_i (`belt.damping_n_s_m` je Abschnitt, oder mit Materialdämpfung `belt.damping_time_s` · k_i mehr), `frame.damping_n_s_m` auf q und `tool_flex.damping_n_s_m` auf u; die gemischten Glieder einer nicht proportionalen Dämpfung sind weggelassen. Die Steifigkeit der Regelkreise steckt nicht darin: Unter dem Servo ist das Schwingen etwas schneller (etwa 36 Hz, wo 34,59 Hz angegeben werden, Gestell aus, x = 0,9 m, z = 0,15 m).

Die Einzelachse gibt eine Eigenform an, ihren Schlitten am Riemen bei gehaltener Scheibe: f = sqrt(k / m) / (2π), k = EA/l₁ + EA/l₂ (dT/dL des Riemenabschnitts, l sein ungedehnter Riemen dort in Ruhe: um 1 + T/EA kürzer als die geometrische Länge, 0,07 % bei 300 N auf 4,5125·10⁵ N), m der Schlitten mit Nutzlast und Energiekette, ζ = c / (2 m ω) (62,53 Hz bei x = 0,5 m). Die Maschinendatei nimmt dasselbe l (`rest_tensions` in sim-netlist), Datei und Crate stimmen also bis auf die Rundung überein. Im starren Modell keine.

### Umlenkrollen

`effects.idlers`: Die vier Rollen am Schlitten und die am unteren Ende der Z-Achse, alle gleich, drehen mit dem Riemen, der an ihnen vorbeiläuft. An den beiden oberen Schlittenrollen läuft der Riemen mit v_z vorbei, an den unteren mit 2v_x + v_z (links) und 2v_x − v_z (rechts), an der unteren Z-Rolle mit 2v_x. Mit m = J_idler / r_idler² je Rolle ist das

```text
½ · m · ( 2 v_z² + (2v_x + v_z)² + (2v_x − v_z)² + (2v_x)² ) = ½ · (12 m) · v_x² + ½ · (4 m) · v_z²
```

also 12 Rollenmassen auf X und 4 auf Z. In Z fügen sie Trägheit hinzu, aber kein Gewicht. Lagerreibung: Jede Rolle hält den vorbeilaufenden Riemen mit der Kraft `friction_nm` / `radius_m` zurück, um den Stillstand mit tanh geglättet:

```text
F_idler,x = 2 d · ( sg(2v_x + v_z) + sg(2v_x − v_z) + sg(2v_x) )
F_idler,z = d · ( 2 sg(v_z) + sg(2v_x + v_z) − sg(2v_x − v_z) )
```

### Energiekette

`effects.cable_chain`: Die Kette ist am Ende x = 0 befestigt, von jedem Meter, den der Schlitten fährt, kommt also die Hälfte zu dem Trum hinzu, das sich mit ihm bewegt.

```text
m_chain(x) = mass_kg_m · ( length_at_zero_m + x/2 ),      m′ = mass_kg_m / 2
drag       = drag_n · tanh( v_x / friction_x.stribeck_m_s )
```

Die Masse wächst mit dem Fahren des Schlittens, die Bewegungsgleichung ist also d/dt(m · w) − ½ · m′ · w² = Kraft. In der Gleichung des Schlittens erscheint das als chain_x = m′ · w · (w/2 − v_x), und das Gestell spürt −½ · m′ · w².

Eine Kette aus dem Katalog (`parts.cable_chain`) setzt mass_kg_m = die der Kette + die der Leitungen (`cable_chain.cables_kg_m`, sonst die Füllung, für die der Hersteller die lichte Bauhöhe angibt) und length_at_zero_m auf mindestens π R / 2, die Hälfte ihres Bogens, die sich mitbewegt.

### Prozesskraft

`effects.process_force`: Die Kraft (`force_x_n`, `force_z_n`) wirkt auf die Werkzeugspitze, solange der Zyklus an einem Ziel verweilt, und längs der Bewegungen eines Programms, die mit einem Vorschub fahren. Sie ist konstant. Längs dieser Bewegungen kommen die Kräfte in den Richtungen der Bahn hinzu ([`process.rs`](../../crates/sim-components/src/process.rs)): mit der geplanten Richtung t (dem Einheitsvektor der geplanten Geschwindigkeit über die Linearachsen) F = −F_t t + F_n n + F_a e_3, n die linke Seite der Bewegung in der Ebene der ersten beiden Achsen (t um +90° gedreht, ohne seine dritte Komponente) und e_3 die dritte Achse; im Stillstand gibt es keine Richtung und keine Kraft. Die Momentvorsteuerung enthält die Kraft auf einer Vorschubbewegung, verlustfrei wie das übrige starre Modell: 500 N gegen eine Einzelachse mit r = 0,02 m und i = 5 sind 2 N m Vorsteuerung und durch ein Getriebe von 95 % 500 · 0,02 / (5 · 0,95) = 2,105 N m Motormoment. Bewegungen mit Vorschub werden innerhalb der Achsgrenzwerte geplant, nicht nach dem Moment der Motoren; die Kraft verlangsamt den Plan also nicht, und ob die Motoren sie tragen, sagen die Prüfungen. Der zeitoptimale Plan fährt die Bewegungen ohne Vorschub, und die haben keine Prozesskraft; seine Grenzen über das ganze Programm (`profile.time_optimal_cycle_limits`) lassen die Kraft weg.

### Endanschläge

Einer je Achse, bei 0 und am Hub, wie [oben](#endanschläge).

### Haltebremsen

`effects.holding_brake`: Solange die Antriebe abgeschaltet sind, hält eine Bremse an jeder Motorwelle bis zu `motor.brake_torque_nm` und rutscht darüber mit diesem Moment. Jede Bremse hat einen Zustand, ihre Auslenkung s:

```text
ds/dt   = ω − (s − clamp(s, −s_max, +s_max)) / T_slip        s_max = 1 mrad, T_slip = 50 µs
τ_brake = clamp( (τ_max / s_max) · s + c · ds/dt, −τ_max, +τ_max )
```

Gehalten sitzt die Welle auf einer Feder, die bei 1 mrad das Bremsmoment erreicht, mit der für den Rotor an dieser Steifigkeit kritischen Dämpfung c. Das Moment übersteigt nie das Bremsmoment: Darüber rutscht die Bremse, und was s über 1 mrad hinaus ausgelenkt ist, ist binnen 50 µs vergessen. Eine Bremse, die bei Drehzahl einfällt, verzögert den Rotor also mit Bremsmoment durch Trägheit, bis er steht, bei jeder Drehzahl. (Vorher war die Bremse ein LuGre-Kontakt; seine Borstendämpfung gab beim Einfallen bei Drehzahl ein Vielfaches des Bremsmoments, und über 178 rad/s war sein Zustand für den Integrationsschritt zu steif.) Eine gelöste Bremse vergisst ihre Auslenkung binnen 1 ms. Mit `effects.brake_delay` fällt eine Bremse um ihre Verzögerung später ein und löst sich um sie später, als sie es soll (siehe [Halte](#halte)). Bremsen gibt es im elastischen und im starren Modell, und an beiden Motoren (es gibt keine eigene „Bremse an Z“; Z zu halten braucht beide).

### Starres Referenzmodell

`effects.belt_stretch = false`. Acht Zustände: x, z, ihre Raten, die beiden LuGre-Zustände, die beiden Auslenkungen der Bremsen. Mit der Riemenkraft F_k = i · (ripple(τ_k) − τ_shaft − τ_brake,k) / r je Motor (τ_brake,k die [Haltebremse](#haltebremsen) bei der Rotordrehzahl i (v_x ± v_z) / r), der reduzierten Rotormasse m_r = i² J_rotor / r² und den Verlustfaktoren λ_A, λ_B der Getriebe:

```text
( m_X + (λ_A + λ_B) m_r ) · a_x + ((λ_A − λ_B) m_r + m_xz) · a_z = λ_A F_A + λ_B F_B + mesh − F_f,x + 8ρ v_x v_z + extras_x
((λ_A − λ_B) m_r + m_xz) · a_x + ( m_Z + (λ_A + λ_B) m_r ) · a_z = λ_A F_A − λ_B F_B + mesh − F_f,z − W_z − 8ρ v_x² + extras_z
```

m_X enthält beide Scheiben (2 J_pulley / r²), die Umlenkrollen, die Energiekette und die Trume des Riemens m_xx; m_Z die Scheiben und die Umlenkrollen; extras_x enthält die Prozesskraft, den Endanschlag, die Reibung der Rollen und der Kette und das −½ m′ v_x² der Kette. Das Getriebe verliert Moment nur auf dem, was es überträgt, das ist das Motormoment abzüglich dessen, was den Rotor selbst beschleunigt; das hängt von der gesuchten Beschleunigung ab, und die Verlustfaktoren werden bis zu ihrem Fixpunkt iteriert (`mech::settled_loss`; drei Durchgänge ließen bis zu 1,5e-4 der Beschleunigung). Mit einem verlustfreien Getriebe und einem masselosen Riemen fällt das auf zwei unabhängige Achsen zusammen:

```text
( m_x + 2J/r² ) · a_x = F_x − F_f,x          ( m_z + 2J/r² ) · a_z = F_z − W_z − F_f,z
```

Das starre Modell hat keine Riemendehnung, kein Schlaffwerden, keine Dämpfung, keine Zahnsteifigkeit, kein Spiel, keine Getriebesteifigkeit, keine Gestellschwingung und keine neigende Z-Achse. Seine Bremsen halten die ganze Maschine auf ihrer Feder (die Dämpfung ist nur für den Rotor kritisch, gehalten schwingt sie also ein wenig, bevor sie steht). Als Riemenspannung gibt es die Vorspannung an und als Radiallast die doppelte Vorspannung.

### Momentenvorsteuerung und statisches Halten

Die Momentenvorsteuerung und die Prüfung der Motorgrenzen nehmen das verlustfreie starre Modell, mit den Trumen des Riemens und ihren Geschwindigkeitsgliedern bei der Geschwindigkeit des Werkzeugs (`feedforward_torque_moving`; J = J_pulley + i² J_rotor):

```text
f_x = ( m_x + 2J/r² + m_idler,x + m_chain(x) + m_xx ) · a_x + m_xz a_z + ½ m′ v_x² − 8ρ v_x v_z
f_z = ( m_z + 2J/r² + m_idler,z ) · a_z + m_xz a_x + W_z + 8ρ v_x²
τ_A = r/(2i) · (f_x + f_z)         τ_B = r/(2i) · (f_x − f_z)
```

Reibung ist nicht darin (die Reibungsvorsteuerung ist `steady_friction`: Führungen unter ihrer Last in Ruhe, Umlenkrollen, Kette, der Verlust des Getriebes auf Kraft und Gewicht, die Reibung der Welle). In Ruhe hält jeder Motor W_z r / (2i), mit entgegengesetzten Vorzeichen.

### Signale

Neben den Signalen, die jede Maschine bekommt: `belt.1/2/3.tension`, `axis.x/z.belt_stretch` (Werkzeuglage minus r/2 (a ± b)), `axis.x/z.friction`, `frame.deflection` (q), `axis.x.tool_deflection` (tip · u), `beam.deflection` (w), `belt.slack_time`, `belt.span_detuning` (mit `effects.belt_span_vibration`), `pulley.a/b.radial_load`, `axis.x/z.guide_load`, `gearbox.a/b.output_torque`. Und die der [Effektansichten](#effektansichten): Momentenanteile, Verlustleistungen, Energieanteile, die Aufteilung der Reibung je Führung und `belt.1/2/3.stretch`; die Simulation fügt `temperature.gearbox_a/b` und `temperature.guide_x/z` hinzu.

Das Abtriebsmoment des Getriebes ist das Moment, das die Scheibe dreht, vorwärts positiv. Elastisches Modell: τ_gear,out, was Feder und Dämpfer des Getriebes weitergeben, mal dem Verlustfaktor. Starres Modell: λ_k · (F_drive,k − m_r · (a_x ± a_z)) · r aus dem letzten Durchgang des Lösers, die Kraft des Motors abzüglich dessen, was sein eigener Rotor nimmt, mal dem Verlustfaktor.

**Szene.** `Machine::scene_point` bildet eine Werkzeuglage auf die Stelle ab, wo die Szene das Werkzeug zeichnet, damit eine Oberfläche dort eine Bahn zeichnen kann: (span + x, −0,05, z − stroke_z − span − 0,042), der Flansch unter der Z-Achse. Die Szene selbst zeichnet den Flansch an der Stelle des Schlittens auf dem Träger, in Ruhe fallen die beiden also zusammen; in Bewegung liegt die Werkzeugspitze um die Auslenkung des Gestells und die Neigung der Z-Achse neben dem gezeichneten Flansch.

Der Riemen umschlingt jede Motorscheibe um eine halbe Umdrehung, die beiden Abschnitte, die dort enden, ziehen ihre Welle also in dieselbe Richtung: Radiallast A = T₁ + T₂, B = T₂ + T₃. Die Führungslasten sind die des [Reibmodells](#führungsreibung-lugre): Gewicht, Seitenkraft und Kippmoment aus der kommandierten Beschleunigung, ohne Momente auf einzelne Wagen. Die X-Führung trägt m_x g + |tilt|, die Z-Führung |m_z a_x| + |tilt|, tilt = 2 m_z a_x (z_com_drop − z) / guide_spacing. a_x ist, was die Motormomente dem verlustfreien starren Modell geben würden (`commanded_ax`), über dessen Massenmatrix mit den Trumen des Riemens und mit dem Gewicht der Z-Achse in der Z-Zeile: Über die Kopplung m_xz der Trume zählte das Moment, das die Z-Achse hält, sonst als X-Beschleunigung.

## Einzelachse

Quelle: [`machine-single-axis/src/lib.rs`](../../crates/machine-single-axis/src/lib.rs).

Ein Motor am linken Ende treibt einen Schlitten über eine Riemenschleife um eine Umlenkrolle am rechten Ende. x = r · a. Die Achse kann geneigt sein (`geometry.incline_deg`).

| Abschnitt | Von → nach | Geometrische Länge | Eingelaufener Riemen |
| --- | --- | --- | --- |
| 1 | Scheibe → Schlitten, gerade | s + x | + r_mat · a |
| 2 | Scheibe → Umlenkrolle → Schlitten | 3s + 2S − x | − r_mat · a |

Elastisches Modell, 9 Zustände (x, a, φ, ihre Raten, der LuGre-Zustand, der Zähler der schlaffen Zeit, die Auslenkung der Haltebremse):

```text
m · d²x/dt²        = T₂ − T₁ − F_f + F_stop + F_extra − m · g · sin(incline)
J_pulley · d²a/dt² = τ_gear,out + r_mat · (M₁ − M₂) + r · F_mesh(r · a)
J_rotor · d²φ/dt²  = ripple(τ_motor, φ) − τ_gear,rotor − τ_shaft(dφ/dt) − τ_brake
F_extra            = F_process (im Verweilen) − drag − ½ · m′ · v²
```

m ist der Schlitten plus die Nutzlast, wenn aufgenommen, plus das bewegte Trum der [Energiekette](#energiekette) m_chain(x) mit `effects.cable_chain`; drag und m′ sind die der Kette, mit der Stribeck-Geschwindigkeit von `friction_x`. Das Trum der Kette hat an einer geneigten Achse Gewicht wie der Schlitten (es von 0 auf x zu heben braucht mass_kg_m · (length_at_zero_m · x + x²/4) · g · sin(incline)) und belastet die Führung nicht. F_process ist `process.force_x_n` mit `effects.process_force`. τ_brake ist die [Haltebremse](#haltebremsen) des T-Portals, dasselbe Bauteil (`HoldingBrake` in `mech.rs`, wie `CableChain`), an der einen Motorwelle; im starren Modell (Zustände x, v, der LuGre-Zustand und die Auslenkung der Bremse) nimmt sie i · τ_brake / r von der Antriebskraft weg. Der ganze Riemen läuft mit der Geschwindigkeit des Schlittens, seine ganze Masse sitzt also auf der Scheibe: J_pulley += ρ · (L₁ + L₂ − 2 l_tooth) · r², der Riemen ohne die Zähne im Eingriff. Die Umlenkrolle am fernen Ende ist frei und hat keine Trägheit.

Starres Modell, 4 Zustände (x, v, LuGre-Zustand, Auslenkung der Bremse), mit m_r = i² J_rotor / r²:

```text
a = ( λ · F_drive + F_mesh − F_f − m g sin(incline) + F_stop + F_extra ) / ( m + J_pulley/r² + λ · m_r )
```

λ ist der Verlustfaktor des Getriebes auf der übertragenen Kraft, an seinem Fixpunkt genommen (`mech::settled_loss`).

Signale: `belt.1/2.tension`, `axis.x.belt_stretch` (x − r · a), `axis.x.friction`, `belt.slack_time`, `pulley.m.radial_load` (T₁ + T₂), `axis.x.guide_load` (m · g · cos(incline), ohne die Kette), `gearbox.m.output_torque` (elastisch: τ_gear,out; starr: λ · (F_drive − m_r · a) · r). Und die der [Effektansichten](#effektansichten), mit `belt.1/2.stretch`; die Simulation fügt `temperature.gearbox_m` und `temperature.guide_x` hinzu.

`Machine::scene_point` bildet x auf die Stelle ab, wo die Szene den Schlitten zeichnet: (span + x, −0,03, 0,06).

Nicht an der Einzelachse: Gestellschwingung, neigendes Werkzeug, Trägheit und Reibung von Umlenkrollen. Ihre eine Eigenform, der Schlitten am Riemen, ist unter den [Eigenformen des T-Portals](#durchbiegung-des-trägers) beschrieben; im starren Modell keine. Im starren wie im elastischen Modell überlassen abgeschaltete Antriebe sie der Haltebremse.

## Delta-Picker D3

Quelle: [`sim-netlist/src/spatial.rs`](../../crates/sim-netlist/src/spatial.rs) (die Crate liest ihre Tabellen dort hinein; der Koppelknoten einer Maschinendatei mit drei Armen baut dieselbe Maschine), mit dem Gelenk aus [`joint.rs`](../../crates/sim-components/src/joint.rs). Gleichungen nach der Recherchenotiz vom 13. November 2026: Williams, „The Delta Parallel Robot: Kinematics Solutions“ (Ohio University, 2016), für die Kinematik; Codourey (IJRR 17(12), 1998), wie von Olsson verwendet („Modeling and control of a Delta-3 robot“, Lund 2009), für die Dynamik.

Drei Arme bei den Azimuten φ_i = 0°, 120°, 240° drehen um waagerechte Achsen am Basisradius R; jeder trägt ein Parallelogramm aus zwei Unterarmen bis zu einer Plattform vom Radius r, die waagerecht bleibt. Das Werkzeug ist die Mitte p = (x, y, z) der Plattform, in einem Koordinatensystem mit dem Ursprung in der Mitte der Schulterebene und z nach oben (die Plattform arbeitet unter 0). θ_i ist der Armwinkel, 0 waagerecht und nach unten positiv. Weil sich die Plattform nie dreht, geht ihr Versatz in die Basis ein: e = R − r.

### Kinematik

```text
Ellbogen    c_i(θ) = R_z(φ_i) · (e + L_a cos θ, 0, −L_a sin θ)
Bedingung   |p − c_i|² = L_b²                                  (die Mittellinie des Parallelogramms)
invers      (x′, y′, z) = R_z(−φ_i) p,   A = −2 L_a (x′ − e),   B = 2 L_a z,   C = (x′ − e)² + y′² + z² + L_a² − L_b²
            A cos θ + B sin θ + C = 0  →  θ = 2 atan( (−B − sqrt(A² + B² − C²)) / (C − A) )     (Ellbogen außen)
direkt      der Punkt im Abstand L_b von allen drei Ellbogen (Trilateration), der untere der beiden
Jacobi      J_x ṗ = J_q θ̇,   J_x Zeilen u_i = p − c_i,   J_q = diag(u_i · ∂c_i/∂θ_i),   ṗ = J θ̇,   J = J_x⁻¹ J_q
            J_x p̈ = J_q θ̈ + w,   w_i = θ̇_i² (u_i · ∂²c_i/∂θ²) − |ṗ − ∂c_i/∂θ θ̇_i|²
```

Keine Lösung der inversen Kinematik (A² + B² < C²): außer Reichweite. Die direkte Kinematik versagt, wo die Ellbogen nicht zusammenzubringen sind (z² < 0), und an einer direkten Singularität (J_x singulär). Die Konditionszahl von J (2-Norm: die Quadratwurzel aus dem größten durch den kleinsten Eigenwert von JᵀJ, nach der geschlossenen Formel für eine symmetrische 3 × 3-Matrix) ist das Signal `kinematics.condition`, und die Prüfung `singularity` beurteilt ihren höchsten Wert im Zyklus gegen `ratings.max_condition_number`. `Machine::condition` gibt sie in jeder Lage an (unendlich außer Reichweite), für die Arbeitsraumkarte der App; eine Maschine ohne eine solche Zahl (ein Portal, das D2) gibt keine an.

**Arbeitsbereich** (`Machine::unreachable`): ein Zylinder vom Radius `workspace.radius_m` unter `workspace.top_z_m`, sein Boden eine Kugel durch den Rand `height_edge_m` und die Mitte `height_centre_m` unter der Oberkante (Zeichnung von Autonox: R 1060,74 mm = (600² + 186²) / (2 · 186)). Die Achsbereiche sind der Quader darum. Ein Ziel außerhalb des Zylinders oder der Kugel, außer Reichweite, mit einem Arm jenseits von `joint.min_angle_deg` / `max_angle_deg` oder mit einer Konditionszahl über `workspace.max_condition_number` wird mit seinem Grund abgelehnt (`error-delta-outside-envelope`, `-out-of-reach`, `-joint-stop`, `-singularity`). Die Steuerung prüft Bewegungen, Sollwerte, Zyklusziele und jede Lage einer geplanten Bahn dagegen; eine gerade Bewegung zwischen zwei Lagen im Bereich bleibt darin (der Bereich ist konvex). Die Hin- und Rückrechnung der Standardprüfungen läuft über die Lagen ihres Rasters, die im Bereich liegen.

### Dynamik

Zusammengefasst (`effects.forearm_inertia` aus) wird die Masse m_fb jedes Unterarmpaars geteilt: Ein Anteil s (`mass.forearm_elbow_share`, als Vorgabe 2/3, was der Trägheit des Stabs um sein Ende entspricht, m L²/3) dreht am Ellbogen mit dem Arm, der Rest bewegt sich mit der Plattform. Die eigene Drehträgheit der Unterarme ist weggelassen. Der Anteil gilt der Trägheit; das Gewicht eines Stabs wirkt in seiner Mitte, zur Hälfte an jedem Ende (exakt mit den Stäben, `effects.forearm_inertia`). Die kinetische Energie ist die der Aufteilung, ½ m_fb (s v_E² + (1 − s) v_P²) mit v_E, v_P, den Geschwindigkeiten der Stabenden, gegen die exakte des Stabs (m_fb / 6)(v_E² + v_E · v_P + v_P²): Keine Aufteilung auf zwei Punkte hat das gemischte Glied. Mit s = 2/3 ist der Unterschied (m_fb / 6) v_E · (v_P − v_E), null, wo der Ellbogen steht oder der Stab nur parallel verschoben wird; mit s = 1/2 ist er −(m_fb / 12)|v_P − v_E|², die Drehung des Stabs fehlt immer. Die Aufteilung gehört zum Modell, Energie, Massenmatrix und Energiebilanz behalten sie also; die exakte haben die Stäbe. Der Gestellimpuls (für einen [Grund](#nachgiebiger-grund)) nimmt die Unterarme in beiden Modellen als die Stäbe, die sie sind: ein Sechstel an jedem Ende und zwei Drittel in der Mitte, was den Impuls eines Stabs m_fb (v_E + v_P) / 2, sein erstes Moment in seiner Mitte, wo sein Gewicht ist, und seinen Drehimpuls in der Ebene des Arms gibt (`frame_momentum`; bis zum 21. November hatte das zusammengefasste Modell den Impuls an der Aufteilung, so dass das Potential V des Gewichts und das erste Moment c längs eines Zyklus auseinanderliefen: V + g · c um 0,060 N s Impuls und 2,6 N senkrechte Reaktion am D2, 0,076 N s / 3,0 N am D3 und 0,077 N s / 3,2 N am D4, `testkit::weight_is_at_the_first_moment`). Das ebene Delta und der Parallel-SCARA, die nur das zusammengefasste Modell haben, tun dasselbe. Dann ist die Maschine drei Arme um ihre Gelenke und eine Punktmasse an der Plattform:

```text
m_nt = m_platform + m_payload + 3 (1 − s) m_fb
I_b  = I_arm + L_a² (m_elbow + s m_fb)             (I_arm um das Gelenk; ohne Rotor und Getriebe)
m_LG = m_arm l_cg + L_a (m_elbow + ½ m_fb)
M(θ) θ̈ = τ_out + Q_g − m_nt Jᵀ J_x⁻¹ w + τ_joint
M = I_b · 1 + m_nt JᵀJ,   Q_g,i = g m_LG cos θ_i − (m_nt + 3 (s − ½) m_fb) g J_zi
```

Das ist für die kinetische Energie des zusammengefassten Modells exakt: Die kinetische Energie ½ m_nt |J θ̇|² der Plattform ist, was M enthält, das Geschwindigkeitsglied ist m_nt p̈ der Plattform über Jᵀ mit p̈ = J θ̈ + J_x⁻¹ w, und Q_g = −∂V/∂θ mit V = (m_nt + 3 (s − ½) m_fb) g z − g m_LG Σ sin θ_i. Das Gewicht folgt nicht dem Anteil: (s − ½) m_fb vom Gewicht jedes Paars wandert vom Ellbogen zur Plattform (`weight_shift`), so dass es wie das des D2 zur Hälfte an jedem Ende wirkt. τ_joint ist die Reibung des Gelenks (Coulomb, mit tanh über `joint.friction_smoothing_rad_s` geglättet, und viskos; `effects.joint_friction`) und seine Anschläge (Federn und Dämpfer jenseits der Anschlagwinkel, `effects.hard_stops`).

**Elastisches Modell** (`effects.joint_elasticity`), 15 Zustände: θ, θ̇, Rotorwinkel φ, Rotordrehzahlen, Auslenkungen der Bremsen. Jedes Gelenk ist ein `RotaryJoint`: Feder, Dämpfer, Spiel und Wirkungsgrad des Getriebes (das [Getriebe](#getriebe)) geben τ_out an den Arm, und

```text
J_rotor φ̈_i = ripple(τ_motor,i, φ_i) − τ_gear,rotor,i − τ_shaft(φ̇_i) − τ_brake,i
```

mit J_rotor, dem Rotor des Motors und der Trägheit des Getriebes am Eintrieb. **Starres Modell**, 9 Zustände (θ, θ̇, Bremsen): φ = i θ, und mit dem Moment, das der Motor über ein verlustfreies Getriebe mit masselosem Rotor auf seinen Arm gibt, d_i = i (ripple(τ_motor) − τ_shaft − τ_brake),

```text
(M + diag(λ_i i² J_rotor)) θ̈ = λ ⊙ d + Q_g − m_nt Jᵀ J_x⁻¹ w + τ_joint
```

λ_i der Verlustfaktor des Getriebes auf dem, was hindurchgeht (d_i − i² J_rotor θ̈_i), wie an den anderen Maschinen an seinem Fixpunkt genommen (`mech::settled_loss`). Vorsteuerung: das starre, verlustfreie Modell, τ_motor = (I_b θ̈ + m_nt Jᵀ p̈ − Q_g) / i + J_rotor i θ̈ mit θ̈ = J⁻¹ (p̈ − J_x⁻¹ w) und θ̇ = J⁻¹ ṗ (`feedforward_torque_moving`, das die Steuerung nimmt; `feedforward_torque` ist dasselbe in Ruhe). Die Federn der Getriebe sind nicht darin.

**Statisches Halten und Stabilität.** In Ruhe hält jedes Getriebe −Q_g,i (im elastischen Modell mit der Verdrehung τ / k plus dem halben Spiel). Von konstanten Motormomenten gehalten, wie ihn die Standardprüfungen nach einem Puls halten, ist der D3 im oberen Teil seines Bereichs in seiner senkrechten Bewegungsform instabil: Die Steifigkeit von V − τ θ in der symmetrischen Form ist −1,68 N m/rad in der Mitte des Standardbereichs (868 mm unter den Schultern) und +2,64 N m/rad bei 1000 mm (`the_vertical_mode_under_constant_torques_is_unstable_high_up`). Die Lageregelkreise der Antriebe halten ihn; die verlustfreien Konfigurationen der Prüfungen legen Bereich, Startlage und Zyklus 175 mm tiefer, wo er stabil ist, damit die Energieprüfung über 10 s die Integration misst und nicht das. Ihre Anschläge behalten ihre Federn und verlieren ihre Dämpfung. Verdrehung und Spiel der Getriebe unter dem Gewicht legen die Lage der Motoren (den Sollwert der ruhenden Maschine) neben das Werkzeug: 0,66 mm am unteren Rand zwischen zwei Armen mit den mitgelieferten 2,25 Winkelminuten (`the_setpoint_slack_covers_the_sag_at_rest`, nach 0,5 s Ruhe). Daraus folgt `Machine::setpoint_slack`: Das Delta rechnet ihn beim Aufbau aus (`rest_sag`) als das Meiste, was die Verdrehung jedes Getriebes unter seinem Haltemoment plus sein halbes Spiel in beiden Richtungen, alle acht Kombinationen, die direkte Kinematik über ein Raster des Bereichs verschiebt (5 Radien, 24 Richtungen, 9 Höhen und der Boden, mit und ohne Nutzlast), plus ein Zehntel: 0,73 mm an der mitgelieferten Konfiguration, nach dem Kommentar desselben Tests (0,1 mm an den Riemenmaschinen und im starren Modell). Die Steuerung lässt eine Bahn oder Trajektorie so weit vom Werkzeug und jenseits des Bereichs oder der Hüllform beginnen, und nicht weiter: Eine Lage, die weiter als dieser Spielraum vom Start liegt, muss im Bereich liegen (`near_start`).

**Trägheit der Unterarme** (`effects.forearm_inertia`, in der mitgelieferten Konfiguration an). Jedes Unterarmpaar ist ein starrer schlanker Stab vom Ellbogen c_i zur Plattform p (die beiden Stäbe eines Paars bewegen sich gleich, weil sich die Plattform nie dreht; ihre Drehung um die eigene Achse unten). Seine kinetische Energie (m/6)(|ċ|² + ċ·ṗ + |ṗ|²) ist genau die von m/6 an jedem Ende und 2m/3 in seiner Mitte, und sein Gewicht ebenso (sein Schwerpunkt ist die Mitte). Das Modell oben gilt also mit s = 1/6 und m_nt = m_platform + m_payload + 3 m_fb / 6, dazu je Bein eine Punktmasse m_mid = 2 m_fb / 3 bei (c_i + p) / 2:

```text
J_m,i = (J + ∂c_i/∂θ_i e_iᵀ) / 2                 (die Jacobi-Matrix der Mitte; e_i der Einheitsvektor des Arms i)
M    += Σ_i m_mid J_m,iᵀ J_m,i
v    += Σ_i m_mid J_m,iᵀ (J_x⁻¹ w + ∂²c_i/∂θ² θ̇_i²) / 2
Q_g  −= Σ_i m_mid g (J_m,i)_z
```

(`Delta::load_n`, das den Anteil jeder Punktmasse aus ihrer Jacobi-Matrix aufbaut). Mit waagerechten Armen in der Mitte verschieben sich die Stäbe nur, und beide Modelle geben für eine senkrechte Beschleunigung dasselbe Moment; seitlich mit 1 m/s ist die kinetische Energie der Stäbe 0,313 J gegen 0,376 J zusammengefasst. Im mitgelieferten Adept-Zyklus (`sim-cli analyze delta-d3`) gibt das zusammengefasste Modell 2,5 % mehr effektives Moment auf Motor 1 (2,548 gegen 2,485 N m; Spitze 7,056 gegen 6,942 N m) und 1,9 % mehr auf die Motoren 2 und 3 (1,520 gegen 1,491 N m).

**Die Eigendrehung der Stäbe** (mit `effects.forearm_inertia`: der Rest der Trägheit desselben starren Körpers, darum kein eigener Schalter). Das Parallelogramm hält die Ebene eines Paars durch die Achse a_i des Ellbogens (fest, längs der Tangente der Basis) und den Unterarm u_i = p − c_i, jeder Stab dreht sich also um seine eigene Achse wie diese Ebene. Mit σ = a_i · u_i, n = a_i · (u̇_i × u_i) und L = L_b ist die Eigendrehung

```text
s_i = −σ n / (L (L² − σ²)) = g_i · q̇,   g_i = −σ / (L (L² − σ²)) J_u,iᵀ (u_i × a_i)     (J_u,i = J − ∂c_i/∂q)
M += Σ_i I_s g_i g_iᵀ,   v += Σ_i I_s (ṡ_i,0 g_i + s_i J_u,iᵀ (u̇_i × u_i) / L³)
```

nach Kanes Gleichungen mit der Winkelgeschwindigkeit e × ė + s e des Stabs (e = u / L) und seinem Drehimpuls I s e um seine Achse; ṡ_i,0 ist die Rate der Eigendrehung ohne Beschleunigung der Koordinaten. I_s ist das Doppelte von `mass.forearm_rod_spin_inertia_kgm2` (der Schlüssel gilt einem Stab), die kinetische Energie I_s s² / 2 (`Delta::add_spin`, `rod_spin`). Wo ein Unterarm rechtwinklig zur Achse seines Ellbogens liegt (σ = 0: in der Mitte, oder ein Bein, dessen Ebene die Plattform enthält), drehen sich seine Stäbe nicht um sich. Bei (0; 0,1; −0,8) mit 1 m/s rechtwinklig zum Unterarm des Beins 1 drehen sich die Stäbe des Beins 1 mit 0,1114 rad/s. Im Adept-Zyklus (auf y = 0, die Stäbe des Beins 1 drehen sich also nie) ändern die 1,3e-5 kg m² je Stab das Spitzenmoment des Motors 1 um 3e-4 N m (7,0553 gegen 7,0549 N m) und die effektiven Momente um weniger als 1e-6 N m: vernachlässigbar, wie von einem schlanken Stab zu erwarten.

**Biegende Arme** (`effects.link_elasticity`, in der mitgelieferten Konfiguration aus), 12 weitere Zustände nach den Bremsen: die Biegung δ_i und ihre Rate, dann der Versatz y_i und seine Rate. Jeder Oberarm biegt sich in der Ebene, in der er dreht; der Winkel des Ellbogens ist θ_i + δ_i, und eine Feder k_b = 3 E I / L_a (die Spitzendurchbiegung F L³ / (3 E I) eines Kragarms als Drehung um die Schulter) mit einem Dämpfer c_b (`[upper_arm]`) verbindet ihn mit der Wurzel des Arms. Das Rohr des Arms bleibt bei der Wurzel, der Ellbogen und alles dahinter bewegt sich mit dem Winkel des Ellbogens:

```text
I_arm θ̈_i = τ_out,i + g m_arm l_cg cos θ_i + k_b δ_i + c_b δ̇_i + τ_joint,i
M_d(θ + δ, y) (θ̈ + δ̈, ÿ) = Q_d − v_d − (k_b δ + c_b δ̇, k_l y + c_l ẏ)   (der Ellbogen und alles dahinter, bei Winkeln und Versätzen der Ellbogen)
```

und aus dieser Ebene heraus bewegt sich der Ellbogen um y_i längs seiner Achse a_i, auf der seitlichen Steifigkeit k_l = 3 E I / L_a³ des Rohrs mit einem Dämpfer c_l (`upper_arm.lateral_stiffness_n_m`, `lateral_damping_n_s_m`). Der Ellbogen ist dann c_i + y_i a_i: Die Kinematik nimmt das mit (direkte und inverse Kinematik mit den versetzten Ellbogen, `Legs::forward_moved`, `inverse_moved`), und die Jacobi-Matrix der Plattform nach den Versätzen ist J_x⁻¹ diag(u_i · a_i) (`Legs::jacobians`), ein Versatz schiebt die Plattform also nur, wo der Unterarm nicht rechtwinklig zur Achse steht. M_d ist 6 × 6: jede Punktmasse (Plattform, Mitten der Stäbe, die Ellbogenmasse auf den Versätzen) mit ihrer Jacobi-Matrix in (θ + δ, y), dazu die Eigendrehung der Stäbe. Die Kinematik (Werkzeug, Konditionszahl, Szene, Kollisionskörper) nimmt Winkel und Versätze der Ellbogen; das Signal des Armwinkels, die Anschläge und das Getriebe die des Gelenks. In Ruhe ist δ = Q_d / k_b und y = Q_y / k_l (drei Runden ab y = 0; Q_y ändert sich mit y kaum). Der Verlust beider Dämpfer ist `power.arm_bending`, die Energie beider Federn elastische Energie. Die Vorsteuerung bleibt die des starren Modells. Im Adept-Zyklus wächst der Schleppfehler von 1,13 auf 2,28 mm, der Fehler im Verweilen von 0,18 auf 0,23 mm, das effektive Moment des Motors 1 von 2,508 auf 2,534 N m. Die Versätze aus der Ebene heraus tragen wenig bei: Mit einer von 4e5 auf 1e8 N/m erhöhten seitlichen Steifigkeit bleiben die Zahlen auf 0,5 % (Fehler im Verweilen 0,228 gegen 0,229 mm; der Zyklus läuft auf y = 0, wo der Unterarm des Beins 1 rechtwinklig zu seiner Achse steht).

**Der eigene Anteil des Rohrs und die Verdrillung am Ellbogen** (`effects.arm_tube_inertia`, mit `link_elasticity`; im Auslieferungszustand aus). Das Rohr biegt sich in der statischen Form eines Kragarms unter einer Spitzenlast, ψ(ξ) = (3ξ² − ξ³)/2, ψ(L) = 1 am Ellbogen, der einen Eigenform, die zu den 3 E I der Federn passt (Rayleigh; `beam::STATIC_SHAPE_MASS`): 33/140 seiner Masse (∫ψ²) bewegen sich mit der Biegung des Ellbogens, also gehen 33/140 m L_a² seiner Trägheit um die Schulter und 3/8 m L_a seines ersten Moments (womit sein Gewicht die Form antreibt, ∫ψ) von der Wurzel an den Ellbogen. Vom Arm gehört so viel zum Rohr, wie seine Trägheit einem gleichmäßigen Rohr zulässt, m = min(m_arm, 3 I_arm / L_a²), der Rest ist eine Nabe auf der Achse der Schulter. Seine kinetische Energie, seine Querschnitte bei s θ' + ψ(s) L_a δ', ist m L_a² (θ'²/3 + 2 · 11/40 θ'δ' + 33/140 δ'²) / 2: In θ und dem Winkel e = θ + δ des Ellbogens behält die Wurzel I_arm − 33/140 m L_a² − 2B und ist durch B θ' e', B = (11/40 − 33/140) m L_a², mit dem Ellbogen verbunden, was die Gleichungen der Gelenke und der Ellbogen gemeinsam lösen; der als Ganzes gedrehte Arm behält beide Summen. (Nur den Anteil der Eigenform an der Trägheit ohne B zu verschieben, wie zuvor, legt die Eigenschwingungen der Getriebe etwa 40 % zu niedrig.) Aus der Ebene heraus bewegen sich 33/140 seiner Masse mit dem Versatz y des Ellbogens, und der Ellbogenblock dreht mit der Spitzenneigung 3/2 y / L_a des Rohrs um die Normale des Arms: Seine Trägheit der Verdrillung (`mass.elbow_twist_inertia_kgm2`, plus der Anteil der Unterarme an den Stabenden, s m_fb (spacing/2)²) zählt auf y als J (1,5 / L_a)². Standardarm (ganz ein gleichmäßiges Rohr, 0,9 kg): 0,03394 kg m² und 0,135 kg m an den Ellbogen, B = 0,005657 kg m² (die Wurzel behält 0,002743 und 0,045), die seitliche Masse 0,383 + 0,212 + 0,0064 = 0,602 kg, was die seitliche Eigenschwingung der Ellbogen von sqrt(4e5 / 0,383) / 2π = 162,6 Hz auf 129,7 Hz senkt. Die Verdrillung dreht die Stabenden am Ellbogen gegensinnig längs des Arms; ihr Mittel, dem die Plattform folgt, bleibt (in erster Ordnung bewegt sich die Plattform nicht). Im Adept-Zyklus mit den biegenden Armen hebt der Anteil des Rohrs den Schleppfehler von 2,28 auf 2,32 mm und den Fehler im Verweilen von 0,229 auf 0,235 mm (beides auf diese Stellen wie mit der früheren Form).

*Die Form gegen den exakten Balken.* Bis zum 22. November nahm das Rohr die Form der ersten exakten Eigenform (∫φ² = 1/4, ∫φ = 0,3915, ∫ξφ = 0,2844, Spitzenneigung 1,3765) mit der statischen Steifigkeit 3 E I / L, ein Paar, das nicht zusammenpasst. Gegen den exakten Kragarm nach Euler-Bernoulli mit dem Ellbogen (und aus der Ebene heraus dessen Trägheit der Verdrillung) an der Spitze, an der Wurzel eingespannt (`beam::cantilever_first_frequency`, die charakteristische Gleichung; 1,247917 für eine Spitzenmasse gleich der des Balkens, wie bei Blevins), las es die Eigenfrequenzen des Arms an D3 und D4 um 0,88 % (in der Ebene) und 0,82 % (daraus heraus) zu niedrig, am H4 um 0,98 und 0,95 %, und die Durchbiegung des Arms unter seinem eigenen Gewicht und dem des Ellbogens um 2,1 % (D3, D4) und 2,3 % (H4) zu hoch: Das Gewicht trieb die Form mit 0,3915 m, wo der statische Balken 3/8 hat. Die statische Form liest die Eigenfrequenzen um +0,19 / +0,15 % (D3, D4) und +0,25 / +0,235 % (H4, seine Stäbe seit dem 14. Dezember 2026 im Abstand von 60 mm) von oben, wie es Rayleigh tut, und die Durchbiegung exakt (Tests `the_tubes_mode_and_sag_are_the_exact_cantilevers`, D3 und H4; `the_exact_cantilever_with_a_tip_mass_has_the_textbook_frequency`). Die Armbiegung des Gelenkbaukastens behält die exakte Eigenform mit ihrer eigenen modalen Steifigkeit (βL)⁴/4 E I / L³, was ebenfalls zusammenpasst.

**Resonanz** (`Machine::modes`, `resonance_hz`, `mode_shape`; worauf `effects.shaper_follows_pose` den Input Shaper stellt). Die Eigenformen mit den von ihren Lageregelkreisen gehaltenen Motoren: je Arm die Feder k_g des Getriebes (mit `joint_elasticity`) vom gehaltenen Rotor zur Wurzel des Arms, die Biegefeder k_b (mit `link_elasticity`) von der Wurzel zum Ellbogen, die seitliche Feder k_l auf dem Versatz des Ellbogens, die Wurzel I_arm und alles dahinter die Massenmatrix M_d bei Winkeln (und Versätzen) der Ellbogen. Die Koordinaten (Wurzeln, Winkel der Ellbogen, Versätze) mit der Nachgiebigkeit je Arm K⁻¹ = [[1/k_g, 1/k_g], [1/k_g, 1/k_g + 1/k_b]] und 1/k_l (eine starre Feder 0): mit M = L Lᵀ (Cholesky) die Eigenwerte μ = 1/ω² des symmetrischen Lᵀ K⁻¹ L durch Jacobi-Rotationen, das μ = 0 einer starren Verbindung weggelassen (`arm_modes`). Der Dämpfungsgrad jeder Eigenform ist vᵀCv / (2 ω vᵀMv) mit C, den Dämpfern der Getriebe, der Biegung und des seitlichen Versatzes (die gemischten Glieder einer nicht proportionalen Dämpfung weggelassen). 3 Eigenformen nur mit den Getrieben, 6 nur mit der Biegung, 9 mit beiden; `resonance_hz` ist die niedrigste. Die Steifigkeit der Schwerkraft (einige N m/rad) und das Spiel sind weggelassen. Mit starren Getrieben und Armen gibt es keine. Das k_g des Getriebes ist K1, seine Steifigkeit für die Bewegungen, die die Eigenform anregen (Verdrehungen über etwa 1e-3 rad); mit `gearbox_lost_motion` und einem `hysteresis_rad` ungleich null ist seine Steifigkeit bei kleinen Amplituden K1 + σ = 2 K1 ([Getriebe](#getriebe)), eine kleine Schwingung liegt also etwa 41 % höher: Am mitgelieferten D3 (der die Hysterese hat) werden bei (0; 0; −0,75) m aus 51,24 / 51,24 / 84,74 Hz 72,46 / 72,46 / 119,84 Hz (`sim-cli modes delta-d3`). `Machine::modes` gibt K1 der großen Amplituden an (was ein Shaper für das eigene Schwingen der Bewegung nimmt), `Machine::modes_small_amplitude` dieselben Eigenformen mit K1 + σ (was ein Shaper für das Nachschwingen unter etwa 1e-4 rad am Gelenk nimmt; das Delta H4 mit vier Armen tut dasselbe für die vier Eigenformen seiner Arme, die seines Verstärkers unverändert, wird aber ohne Hysterese ausgeliefert, `the_small_amplitude_modes_stand_sqrt_two_above_the_large_ones_with_hysteresis` in seiner Crate; die anderen Maschinen geben `modes` zurück). In der Mitte mit waagerechten Armen ist die niedrigste die seitliche Eigenform der Plattform (zweimal): die Unterarme zusammengefasst, 38,76 Hz allein auf der Biegung (senkrecht: 68,39 Hz), 28,14 Hz allein auf Getrieben von 35 752,6 N m/rad (der Steifigkeit, die die Konfiguration bis zum 14. November 2026 hatte und die der Test für seine Handrechnung behält). Dort steht jeder Unterarm rechtwinklig zu seiner Achse, die Versätze der Ellbogen schwingen also für sich: zusammengefasst sqrt(k_l / (m_elbow + s m_fb)) / 2π = 126,48 Hz dreimal; mit den Stäben, deren Mitten sich auch mit der Plattform bewegen, 147,35 Hz für alle drei Ellbogen in derselben Umlaufrichtung und bis zu 0,3 % mehr für die beiden, die an die seitlichen Eigenformen koppeln.

### Signale

`arm.<k>.angle` (rad), `gearbox.<k>.output_torque` (N m; elastisch: das Moment der Feder am Arm, starr: λ (d − i² J_rotor θ̈)), `kinematics.condition`. Effektansichten: die [Aufteilung des Moments](#aufteilung-der-momente) je Motor mit Trägheit = ((M θ̈ + Geschwindigkeitsglied)_k + i² J_rotor θ̈_k) / i, Schwerkraft = −Q_g,k / i, Reibung = Welle + Bremse + Getriebeverlust am Rotor + Gelenkreibung / i; die Verlustleistungen `power.joint_<k>`, `power.shaft_<k>`, `power.gearbox_<k>`, `power.hard_stops`, `power.other` (Welligkeit), mit biegenden Armen `power.arm_bending`; die Energien. Mit biegenden Armen trägt das Gelenk das Rohr und die Feder: Schwerkraft = −(g m_arm l_cg cos θ + Q_d) / i, Trägheit der Rest des Federmoments. Die Gelenke werden als drehende Reibkontakte `joint.<k>` angeboten (Signale `joint.<k>.friction_speed` in rad/s am Arm, `_coulomb`, `_viscous`, `_stiction` in N m, `_load_scale` 1): Die Reibungsansicht zeichnet ihr Moment über der Winkelgeschwindigkeit bis zur Höchstdrehzahl des Motors durch die Getriebeübersetzung. Jedes Getriebe erwärmt sich mit `effects.part_heating` (`temperature.gearbox_<k>`) und folgt mit `effects.thermal_feedback` seiner Temperatur.

`Machine::scene_point` ist die Mitte der Plattform: Das Koordinatensystem der Maschine ist das der Szene. Die Szene: Grundplatte, je Arm ein Quader für Motor und Getriebe mit einem vom Rotorwinkel gedrehten Balken, der Arm (bis zu seinem Ellbogen, gebogen oder nicht) und die beiden Stäbe seines Unterarmpaars als Strecken, die Plattform als Quader, die Nutzlast darunter. Die Kollisionskörper sind Plattform und Nutzlast als Quader und jeder Unterarmstab und jeder Oberarm als Kapsel längs seiner gezeichneten Strecke, mit der halben gezeichneten Breite (6 mm bei einem Stab, 20 mm bei einem Arm). Ein Hindernis, in das ein Oberarm läuft, ist ein Zusammenstoß wie jeder andere.

Nicht modelliert: der Anteil des Rohrs an den Biegeformen über seine erste Kragarmform und seine statische Steifigkeit 3 E I / L hinaus (eine Form für beides), die Elastizität von Stäben und Kugelgelenken (für kein Produkt sind Zahlen veröffentlicht), Reibung in den Kugelgelenken (in der Gelenkreibung zusammengefasst), die Kegelwinkel der Kugelgelenke (dafür stehen die Anschläge und der Arbeitsbereich), Kollisionen zwischen den Gliedern, eine vierte Achse (siehe den [D4](#delta-picker-d4)).

## Delta-Picker D2

Quelle: [`sim-netlist/src/linkage.rs`](../../crates/sim-netlist/src/linkage.rs) (die Crate liest ihre Tabellen dort hinein; der Koppelknoten einer Maschinendatei mit zwei Armen baut dieselbe Maschine). Das ebene Delta: zwei Arme in der senkrechten x-z-Ebene, ihre Schulterachsen längs y bei x = ±R, jeder mit einem Unterarmpaar bis zu einer Platte, die ihre Orientierung behält (ein Fünfgelenk, dessen untere Glieder Parallelogramme sind, wie der D2 von Codian oder der zweiachsige FlexPicker von ABB). Das Werkzeug ist die Mitte p = (x, z) der Platte, z von den Schulterachsen nach oben. Die Gleichungen sind die des [D3](#delta-picker-d3) mit zwei Beinen bei φ = 0° und 180° und y = 0; Bein i zeigt längs s_i x (s_1 = +1, s_2 = −1):

```text
Ellbogen    c_i(θ) = (s_i (e + L_a cos θ), −L_a sin θ)
invers      x′ = s_i x,  A = −2 L_a (x′ − e),  B = 2 L_a z,  C = (x′ − e)² + z² + L_a² − L_b²,  θ = 2 atan((−B − sqrt(A² + B² − C²)) / (C − A))
direkt      der untere der beiden Punkte im Abstand L_b von beiden Ellbogen (zwei Kreise)
Jacobi      2 × 2: J_x Zeilen u_i = p − c_i, J_q = diag(u_i · ∂c_i/∂θ_i), J = J_x⁻¹ J_q; Konditionszahl aus den Eigenwerten von JᵀJ in geschlossener Form
Dynamik     m_nt = m_plate + m_payload + 2 (1 − s) m_fb,  M = I_b · 1 + m_nt JᵀJ + m_e (EᵀJ + JᵀE)   (I_b wie beim D3)
            v = (m_nt Jᵀ + m_e Eᵀ) J_x⁻¹ w + m_e Jᵀ Σ_i ∂²c_i/∂θ² θ̇_i²,   die Spalten von E ∂c_i/∂θ_i
            Stäbe (effects.forearm_inertia): s am Ellbogen und 1 − s an der Platte beide 1/3, m_e = m_fb/6; zusammengefasst: m_e = 0
            Gewicht: Q_g,i = g m_LG,w cos θ_i − m_w g J_zi,  m_LG,w = m_arm l_cg + L_a (m_elbow + m_fb / 2),  m_w = m_plate + m_payload + m_fb
```

Die Gelenke, das elastische und das starre Modell (10 und 6 Zustände), die Vorsteuerung, die Signale (`arm.1/2.angle`, `gearbox.1/2.output_torque`, `kinematics.condition`), die Effektansichten, die Erwärmung der Bauteile und die Ablehnungen (`error-delta-*`) sind die des D3. **Arbeitsbereich**: das Band |x| ≤ `workspace.half_width_m` unter `top_z_m`, sein Boden ein Bogen durch beide Ränder `height_edge_m` und die Mitte `height_centre_m` unter der Oberkante. **Statisches Halten und Stabilität**: Von konstanten Motormomenten gehalten ist die senkrechte Form der Platte im oberen Teil des Bereichs instabil, −3,778 N m/rad in der Mitte des Standardbereichs (638,5 mm unter den Schultern), +7,428 N m/rad bei 788,5 mm; die seitliche Form ist stabil (13,714 und 19,125 N m/rad; das Gewicht der Unterarme zur Hälfte an jedem Ende). Die verlustfreien Konfigurationen der Standardprüfungen legen Bereich, Start und Zyklus 150 mm tiefer. `Machine::setpoint_slack` ist `rest_sag` über 41 Spalten des Bereichs: 0,340 mm mit dem mitgelieferten SP+ 100 und seinen 2,25 Winkelminuten Spiel (in der Simulation in Ruhe in sechs Lagen höchstens 0,287 mm gefunden, `the_setpoint_slack_covers_the_sag_at_rest`). Das D2 gibt keine Eigenformen an.

Das Modell nimmt die Platte als waagerecht gehalten. Die 3D-Ansicht zeichnet jedes Unterarmpaar als zwei Stäbe im Abstand längs y, wie beim D3; in der Ebene braucht eine Platte auf zwei Beinen ein Parallelogramm in der x-z-Ebene (oder ein drittes Glied), das sie am Drehen um y hindert, was wirkliche D2 haben. Die Szene: ein Grundträger, je Arm ein Quader für Motor und Getriebe mit dem Rotorbalken, der Arm, die beiden Stäbe, die Platte und die Nutzlast; die Kollisionskörper sind die Platte und die Nutzlast. **Trägheit der Unterarme** (`effects.forearm_inertia`, in den mitgelieferten Konfigurationen seit dem 24. Dezember 2026 an): Jedes Unterarmpaar ist ein schlanker Stab mit der kinetischen Energie (m_fb/6)(|ċ|² + ċ·ṗ + |ṗ|²), wie beim D3; sein Gewicht sitzt so oder so in seiner Mitte. Zusammengefasst, 2/3 am Ellbogen und 1/3 an der Platte, brauchten 10 m/s² zur Seite in der Mitte 1,00138 N m von jedem Motor gegen 0,96257 N m mit Stäben (`a_sideways_acceleration_at_the_centre_takes_the_rods_inertia_worked_out_by_hand`).

Nicht modelliert: elastische Glieder, Reibung in den Kugelgelenken, Kollisionen zwischen den Gliedern.

## Linear-Delta

Quelle: [`machine-delta-linear/src/lib.rs`](../../crates/machine-delta-linear/src/lib.rs), mit den Bauteilen Riemen, Führung, Kupplung und Motor der Einzelachse. Die Parallelkinematik ist die des D3, die Arme durch Wagen auf senkrechten Säulen ersetzt (wie der Tripod EXPT von Festo und die Kossel-Drucker); die Dynamik steht auf der Stufe des D3 (Codourey 1998, Olsson 2009).

Drei Säulen stehen bei den Azimuten φ_i = 0°, 120°, 240° am Säulenradius R. Jede trägt einen Wagen an einer Zahnriemenachse; ein Parallelogramm aus zwei Stäben der Länge L verbindet ihn mit einer Platte vom Radius r, die waagerecht bleibt. Die Säulen stehen aufrecht oder neigen sich um α = `geometry.column_incline_deg`, positiv mit den oberen Enden zur Achse der Maschine (ein Tripod, dessen Säulen sich darüber treffen), negativ von ihr weg. Das Werkzeug ist die Mitte p = (x, y, z) der Platte, in einem Koordinatensystem mit dem Ursprung auf der Säulenachse bei z = 0 und z nach oben (die Platte arbeitet unter 0). h_i ist der Weg des Wagens i längs seiner Säule ab z = 0 (aufrecht: die Höhe seines Gelenks), x_i = h_i − h_min seine Stelle im Hub. Weil sich die Platte nie dreht, ist e = R − r, beide bei z = 0 gemessen.

### Kinematik

```text
Säule       d_i = (−sin α cos φ_i, −sin α sin φ_i, cos α)
Gelenk      c_i = (e cos φ_i, e sin φ_i, 0) + h_i d_i
Bedingung   |p − c_i|² = L²
invers      h_i = q_i · d_i + sqrt(L² − ρ_i²),   q_i = p − c_i(0),   ρ_i = |q_i − (q_i · d_i) d_i|   (Wagen über der Platte)
direkt      der Punkt im Abstand L von allen drei Gelenken (Trilateration), der untere der beiden
Jacobi      J_x ṗ = J_q ḣ,   J_x Zeilen u_i = p − c_i,   J_q = diag(u_i · d_i),   ṗ = J ḣ,   J = J_x⁻¹ J_q
            J_x p̈ = J_q ḧ + w,   w_i = −|ṗ − d_i ḣ_i|²
```

ρ_i ist der Abstand der Platte von der Gelenklinie der Säule i; aufrecht (α = 0, d_i = e_z) ist es der waagerechte Abstand sqrt((x − e cos φ_i)² + (y − e sin φ_i)²) und h_i = z + sqrt(L² − ρ_i²), die Formeln der senkrechten Maschine auf das Bit (ein Test vergleicht sie).

Aufrecht hebt das gleiche Heben aller drei Wagen die Platte ebenso: Die z-Zeile von J hat die Summe 1, die x- und y-Zeilen 0 (geneigt nicht: Die Gelenke bewegen sich dann auch zur Achse hin oder von ihr weg). Die Konditionszahl von J ist das Signal `kinematics.condition`, wie beim D3 von `singularity` beurteilt; der Standardbereich hat bis 3,98 (am unteren Rand, einer Säule gegenüber), die Mitte 3,15: Ein Meter Wagenweg bewegt die Platte weiter zur Seite als nach oben.

**Arbeitsbereich** (`Machine::unreachable`): ein Zylinder vom Radius `workspace.radius_m` von `workspace.bottom_z_m` bis `top_z_m`; die Achsbereiche sind der Quader darum. Ein Ziel außerhalb (`error-delta-outside-envelope`), außer Reichweite der Stäbe (`-out-of-reach`), wo ein Stab in einem größeren Winkel zu seiner Säule stünde als `workspace.max_rod_angle_deg` (`error-delta-linear-rod-angle`: ρ_i > L mal dem Sinus davon; aufrecht der Winkel zur Senkrechten), wo ein Wagen seinen Hub von `geometry.carriage_top_m` − `stroke_m` bis `carriage_top_m` verließe (`error-delta-linear-carriage-stop`), oder mit einer Konditionszahl über `workspace.max_condition_number` (`-singularity`) wird mit seinem Grund abgelehnt.

### Dynamik

**Trägheit der Stäbe** (`effects.rod_inertia`, in den mitgelieferten Konfigurationen seit dem 24. Dezember 2026 an): Jedes Stabpaar der Masse m_rod ist ein schlanker Stab zwischen seinem Wagen (Geschwindigkeit ḣ_i d_i) und der Platte (ṗ) mit der kinetischen Energie (m_rod/6)(ḣ_i² + ḣ_i d_i·ṗ + |ṗ|²): ein Drittel an jedem Ende und m_e = m_rod/6 zwischen ihnen. Sein Gewicht sitzt in seiner Mitte, zur Hälfte an jedem Ende. Mit D, dessen Spalten die Richtungen d_i der Säulen sind, ist

```text
m_c  = m_carriage + m_rod/3,   m_nt = m_plate + m_payload + m_rod,   m_e = m_rod/6
m_cw = m_carriage + m_rod/2,   m_w  = m_plate + m_payload + 3 m_rod/2          (was wiegt)
M(h) ḧ = F_belt + Q_g − (m_nt Jᵀ + m_e Dᵀ) J_x⁻¹ w − F_guide + F_stop
M = m_c · 1 + m_nt JᵀJ + m_e (DᵀJ + JᵀD),   Q_g,i = −g m_cw cos α − m_w g J_zi
```

Aus gilt das zusammengefasste Modell: Ein Anteil s (`mass.rod_carriage_share`, als Vorgabe 1/2) von m_rod bewegt sich mit seinem Wagen, der Rest mit der Platte, m_c = m_carriage + s m_rod, m_nt = m_plate + m_payload + 3 (1 − s) m_rod, m_e = 0. Waagerecht gehoben geben beide dasselbe; zur Seite, aus der Ruhe in der Mitte, brauchen 10 m/s² 38,322 N von Wagen 1 gegen 41,186 N zusammengefasst (`a_sideways_acceleration_takes_the_rods_inertia_worked_out_by_hand`).

V = g (m_w z + m_cw cos α Σ h_i): Das Gewicht des Wagens wirkt mit m_cw g cos α auf seinen Riemen, der Rest, m_cw g sin α, auf seine Führung. Jede Säule ist eine Riemenachse wie an der [Einzelachse](#einzelachse), aufrecht mit ihrem Motor oben: Abschnitt 1 läuft von der Motorscheibe gerade hinunter zum Wagen (Länge span + stroke − x), Abschnitt 2 von der Motorscheibe hinunter um eine Umlenkrolle und hinauf zum Wagen (3 span + stroke + x); der Riemen zieht den Wagen mit T₁ − T₂ hinauf und dreht die Scheibe mit r (m₂ − m₁), den Materialkräften der [Riemenabschnitte](#riemenabschnitte). Die Führung jedes Wagens ist ein [LuGre-Kontakt](#führungsreibung-lugre). Ihre Last quer zur Schiene ist, was der Zug der Stäbe und das Gewicht des Wagens rechtwinklig zur Säule haben:

```text
Platte          m_nt p̈ + m_e D ḧ = −m_w g e_z − J_xᵀ λ        (Kraft des Stabpaars i auf seinen Wagen: λ_i u_i − m_e p̈)
Führungslast    G_i = |f_i − (f_i · d_i) d_i|,   f_i = λ_i u_i − m_e p̈ − m_cw g e_z
```

mit p̈ = J ḧ + J_x⁻¹ w aus der Beschleunigung der Wagen im Zustand (`carriage.<i>.guide_load`, damit die Prüfurteile die höchste Last des Zyklus beurteilen). Der Wagen bewegt sich nur längs seiner Säule: Seine eigene Beschleunigung belastet den Riemen, nicht die Führung. Aufrecht in Ruhe ist G_i = |λ_i| ρ_i.

**Momente auf die Führung.** Wo die Gelenke des Stabpaars um o = a d_i + b e_r + c e_t neben der Mitte der Führung stehen (`geometry.rod_joint_along_m`, `rod_joint_outward_m`, `rod_joint_tangent_m`; e_t die Tangente der Säule, e_r = e_t × d_i), hat der Zug darum das Moment M = o × λ_i u_i, Mx = M · d_i, My = M · e_t, Mz = M · e_r (die Achsen von Festo; Signale `carriage.<k>.guide_moment_x/y/z`, nur mit einem Versatz angeboten). Reibung an einem Wagen ändert den Zug der Stäbe und damit die Last und wieder die Reibung: mit einem Faktor bis 0,08 im Auslieferungszustand (Gelenke in der Mitte). Stehen die Gelenke so weit daneben, dass der Faktor 1 erreicht (bei einem tangentialen Versatz von etwa 0,12 m mit den mitgelieferten Kennwerten), verklemmt sich der Wagen auf seiner Führung wie eine an der Ecke gezogene Schublade, und die Konfiguration wird mit dem Schlüssel des Versatzes abgelehnt (`LinearDelta::friction_gain`). Die Kombination des Katalogs F/F_max + Σ M_j/M_j,max ≤ 1 ergibt die äquivalente Last

```text
P_i = G_i + F_max Σ_j |M_j| / M_j,max          F_max = ratings.guide_max_load_n, M_j,max = ratings.guide_moment_x/y/z_nm
```

über die Momente, die einen Grenzwert haben. P_i ist die Führungslast und die Last der Reibung. Die mitgelieferten Versätze sind 0 (ein `[estimate]`: der Zug durch die Mitte).

**Reibung mit der Last.** Mit `effects.load_dependent_friction` folgt der Faktor x_i der LuGre-Kraft jeder Führung P_i, während die Platte beschleunigt. Diese Last enthält die Beschleunigung, die die Reibung selbst ändert, x wird also an seinem Fixpunkt x = G(x) genommen (`scales_at`, `mech::settled_loss`, ab den Faktoren in Ruhe): Die Faktoren geben die Reibung, die Reibung die Beschleunigung der Wagen (elastisch: das Gleichgewicht der Wagen mit den Riemenkräften, wie sie sind; starr: das starre Modell neu gelöst, mit den Getriebeverlusten), diese das p̈ der Platte und die Last der Führungen, die Last die Faktoren. Der Faktor skaliert die Kraft der Borsten, F = x (σ₀ s + σ₁ ṡ) + b v mit dem ṡ der Werte ohne Last, das viskose b v unskaliert; bei stetigem Gleiten sind das x g(v) + b v. Die Werte gelten für die Führung unter ihrer Vorspannung allein. Die Anschläge sind Federn und Dämpfer jenseits des Hubs.

**Elastisches Modell** (`effects.belt_stretch`), 25 Zustände: h, Scheibenwinkel, Rotorwinkel, ihre Geschwindigkeiten, die Reibzustände der Führungen, die Bremsen und die Zeit, die ein Riemenabschnitt ohne Spannung war (`belt.slack_time`, wie an der Einzelachse). Die Scheibe: J_pulley ä = τ_gear,out + r (m₂ − m₁); der Rotor wie an der Einzelachse, hinter der Kupplung (oder dem Getriebe). **Starres Modell**, 12 Zustände (h, ḣ, Reibung, Bremsen): x = r a, Rotor = i a, und

```text
(M + diag(J_pulley / r² + λ_i i² J_rotor / r²)) ḧ = λ ⊙ d + Q_g − (m_nt Jᵀ + m_e Dᵀ) J_x⁻¹ w − F_guide + F_stop,   d_i = i (ripple(τ_i) − τ_shaft − τ_brake) / r
```

λ_i der Verlustfaktor des Getriebes, wie an den anderen Maschinen an seinem Fixpunkt genommen (`mech::settled_loss`). Vorsteuerung: das starre, verlustfreie Modell, τ_k = (F_k + J_pulley / r² ḧ_k) r / i + J_rotor i ḧ_k / r mit F = M ḧ + (m_nt Jᵀ + m_e Dᵀ) J_x⁻¹ w − Q_g und ḧ = J⁻¹ (p̈ − J_x⁻¹ w) (`feedforward_torque_moving`). `rigid_tensions` teilt die Kraft F_k jedes Wagens so auf seine beiden Abschnitte auf, dass der Riemen seine Länge behält: T₁ = P + F L₂ / (L₁ + L₂), T₂ = P − F L₁ / (L₁ + L₂).

**Statisches Halten.** In Ruhe hält jeder Riemen −Q_g,i: in der Mitte das Gewicht des Wagens und ein Drittel dessen der Platte, 22,07 N mit den Standardmassen (`the_belts_hold_the_carriages_and_the_plates_weight_through_the_jacobian`). Von konstanten Motormomenten gehalten ist die hängende Platte seitlich stabil (sie steigt in zweiter Ordnung, wenn sich zwei Wagen auseinanderbewegen) und in der senkrechten Form indifferent, die verlustfreien Konfigurationen der Standardprüfungen behalten also den Standardbereich. Die Dehnung der Riemen und die Verdrehung der Kupplungen legen die Lage der Motoren in Ruhe 0,01 bis 0,02 mm neben das Werkzeug; `setpoint_slack` wird wie beim D3 über ein Raster des Bereichs ausgerechnet (`rest_sag`) und bleibt bei der Vorgabe 0,1 mm.

**Grenzwerte der Führung** (`Machine::rating_checks`): `guide-load` je Wagen, das höchste `carriage.<i>.guide_load` gegen `ratings.guide_max_load_n`, und `guide-life`, aus der Schädigungsrate `carriage.<i>.guide_damage_rate` = 3600 |ḣ_i| (G_i / C)³ / 50 km je Stunde (die Lebensdauer des Katalogs L10 = (C / G)³ 50 km, mit der Geschwindigkeit des Wagens verbraucht, C `ratings.guide_dynamic_load_rating_n`), die Lebensdauer 1 / ihr Mittel über den Durchlauf, gegen `ratings.required_life_h`. Die allgemeinen Führungsprüfungen folgen einer Werkzeugachse (`axis.<id>.guide_load`), was ein Wagen nicht ist. Das Lager der Scheibenwelle (`pulley-bearing-life`) und die Zähne des Riemens (`belt-tooth-load`) beurteilen die allgemeinen Prüfungen aus `pulley.<i>.radial_load` und dem Abtriebsmoment der Kupplung.

**Erwärmung der Bauteile** (effects.part_heating): Jede Führung erwärmt sich mit ihrem Reibverlust `power.guide_<i>`, jeder Riemen mit seinem Dämpfungsverlust `power.belt_<i>` und jedes Getriebe, wo eine Konfiguration eines anstelle der Kupplungen hat, mit `power.gearbox_<i>` (`thermal_parts`); die 3D-Ansicht färbt den Wagen, den Riemen (und das Getriebe) nach seiner Übertemperatur. Ein Riemen ist ein Knoten: Wärmewiderstand zur Luft R = 1 / (h · 2 w L) über beide Seiten (h `belt.convection_w_m2_k`, w `ratings.belt_width_mm`, L die Länge der Schleife ohne die Zähne im Eingriff), Kapazität C = ρ L c_p (`belt.specific_heat_j_kg_k`), Zeitkonstante R C. Mit effects.thermal_feedback folgt die viskose Reibung jeder Führung ihrer eigenen Temperatur, der Wirkungsgrad jedes Getriebes der seinen (je Säule ein `Lugre` und ein `Gearbox`); das Erwärmen der Riemen ändert nichts. Mit effects.belt_pulley_conduction (im Auslieferungszustand an) gibt der Riemen auch Wärme an seine beiden Scheiben ab, über die halbe Umschlingung π r, mit der er auf jeder liegt, aus seiner Mitte durch seine halbe Dicke: G = 2π r w k / (t/2) parallel zur Luft, R = 1 / (h · 2 w L + G) (`belt.thickness_m`, `belt.thermal_conductivity_w_m_k`); im Auslieferungszustand 0,2316 W/K neben den 1,0422 W/K der Luft (22 %), R = 0,785 statt 0,960 K/W und τ = 148 statt 181 s, der Riemen stellt sich bei gleichem Verlust also 18 % kühler ein (Test `a_belt_gives_heat_to_its_pulleys_through_the_wrap`). Der Wärmeweg ist quasistationär: Die eigene Leitungszeit des Riemens durch seine halbe Dicke, (t/2)² ρ c_p / k ≈ 20 s, ist lang gegen einen Umlauf der Schleife, die Oberfläche jedes Abschnitts behält also den mittleren Gradienten des Riemens. Die Scheiben erwärmen sich nicht: Sie sitzen in den Endgehäusen der Achse bei Lufttemperatur; der Widerstand des Kontakts selbst (PU auf Aluminium, einige kW/(m² K) gegen 133 W/(m² K) durch die halbe Dicke) ist weggelassen.

### Signale

Je Säule k: `carriage.<k>.height` (m), `belt.<2k−1>.tension` und `belt.<2k>.tension` (N; starr: die Vorspannung), `pulley.<k>.radial_load` (T₁ + T₂, beurteilt von `gearbox-radial-load`), `carriage.<k>.guide_load` (N), `gearbox.<k>.output_torque` (N m, beurteilt von `pulley-torque`); `kinematics.condition`; `belt.slack_time` (s, elastisches Modell). Effektansichten: die [Aufteilung des Moments](#aufteilung-der-momente) je Motor mit Trägheit = r / i ((M ḧ + Geschwindigkeitsglied)_k + (J_pulley + i² J_rotor) / r² ḧ_k), Schwerkraft = −r / i Q_g,k, Reibung = Welle + Bremse + Getriebeverlust am Rotor + r / i Führungsreibung; die Verlustleistungen `power.guide_<k>`, `power.shaft_<k>`, `power.gearbox_<k>`, `power.belt_<k>`, `power.hard_stops`, `power.other`; die Energien; die Reibkontakte `carriage.<k>` mit ihren Signalen `friction_*`; `belt.<i>.stretch`. Die sechs Riemenabschnitte stehen der Riemenansicht zur Verfügung.

`Machine::scene_point` ist die Mitte der Platte. Die Szene: eine Gestellplatte, je Säule eine Säule, ihre Riemenschleife mit Motor, Scheibe und Umlenkrolle (in der zu x–z parallelen Ebene durch die Säule gezeichnet), der Wagen und die beiden Stäbe seines Paars, die Platte und die Nutzlast darunter. Die Riemenschleife einer geneigten Säule wird in ihrer x-z-Ebene aufrecht gezeichnet, mit z als Weg längs der Säule, und dann auf die Säule geschert, (x, y, z) → (x, y, 0) + z d_i: Scheiben, Riemen, Wagen und Beschriftung folgen der Säule, die Achsen der Scheiben bleiben längs y; die Säule ist ein Streifen vom Fuß bis zum Kopf. Die Kollisionskörper (Platte, Nutzlast) folgen der Platte.

Nicht modelliert: die Elastizität von Gestell, Säulen, Stäben und Kugelgelenken; Reibung in den Kugelgelenken; Kollisionen zwischen den Gliedern; eine vierte Achse; das Erwärmen der Scheiben und die Wärme vom Riemen in die Scheibe hinein; Zahneingriff, Zahnsprung und Querschwingung der Riementrume.

## Delta-Picker D4

Quelle: [`machine-delta-d4/src/lib.rs`](../../crates/machine-delta-d4/src/lib.rs). Der [D3](#delta-picker-d3) mit einer vierten Achse, die das Werkzeug um die Senkrechte dreht, wie am IRB 360 von ABB mit seiner vierten Achse: Ein vierter Motor mit seinem Getriebe in der Mitte der Basis treibt über ein Kardangelenk eine Teleskopwelle, und die Welle treibt über ein zweites Kardangelenk die Welle des Werkzeugs in einem Lager der Plattform. Die Werkzeuglage ist (x, y, z, c), c die Drehung des Werkzeugs um +z ab +x (rad). Die Arme sind das `Delta` des D3, aus der Konfiguration des D4 gebaut, mit dem Massenanteil der Welle zu `mass.platform_kg` addiert: Kinematik, Jacobi-Matrix, Dynamik, Unterarmstäbe und ihre Eigendrehung, biegende Arme (in ihren Ebenen und daraus heraus), Eigenformen, Nachgeben in Ruhe, Ablehnungen und Kollisionskörper von Stäben und Armen sind die des D3, unverändert. Der D3 bekam dafür einen öffentlichen Anschluss, `PlatformDrag` (`Delta::set_platform_drag`): eine Kraft auf die Plattform längs der Linie von einem festen Punkt, gegen deren Verlängern, als Jᵀ F zum Geschwindigkeitsglied von `load_at` addiert (also zur Dynamik und zu der der biegenden Arme; die Vorsteuerung, das starre verlustfreie Modell, lässt sie weg, damit ihre Geschwindigkeitsglieder quadratisch in der Geschwindigkeit bleiben, wie der zeitoptimale Planer sie liest) und in der Aufteilung des Moments in den Reibungsanteil verschoben; der D3 selbst hat keine.

```text
Welle       d = p + (0, 0, h) − (0, 0, z_u)     oberes Gelenk auf der Achse der Basis bei z_u = shaft.upper_joint_z_m, unteres h = lower_joint_offset_m über der Plattform
            L = |d|,  β = angle(d, −z),  ψ = atan2(d_y, d_x)            Länge, Beugung beider Gelenke, Azimut der Beugungsebene
Kardan      tan χ = tan φ / cos β,  χ′/φ′ = cos β / (1 − sin²β cos²φ)   ein Gelenk, φ und χ ab der Beugungsebene (bei φ = 0 der Zapfen der Eingangsgabel darin)
Paar        tan φ_out = cos β tan χ = tan φ                            das zweite Gelenk, Gabeln der Zwischenwelle in Phase: hebt das erste auf
Werkzeug    J_c c̈ = τ_gear + τ_bearing,  J_c = J_tool + J_payload + J_s
Arme        die des D3, mit m_platform + r_s m_s an der Plattform, und Jᵀ F, F = −f(L̇) u, u = d / L, L̇ = u · ṗ (die Reibung des Teleskops)
```

**Warum sich das Paar aufhebt.** Ein einzelnes um β gebeugtes Kardangelenk dreht seinen Abtrieb ungleichmäßig, zwischen dem cos β- und dem 1/cos β-Fachen der Drehzahl am Eintrieb, zweimal je Umdrehung. Motorwelle und Werkzeugwelle des D4 stehen beide senkrecht (die Parallelogramme halten die Plattform waagerecht), die beiden Gelenke sind also in derselben Ebene um dasselbe β gebeugt: die Z-Anordnung. Stehen die Gabeln der Zwischenwelle in Phase, hebt das zweite Gelenk das erste auf, und das Werkzeug dreht genau wie der Abtrieb des Getriebes, c = θ_out, in jeder Lage und während sich die Plattform bewegt. Nur die Welle zwischen den Gelenken dreht ungleichmäßig: Das Signal `shaft.speed` ist die Drehzahl des Werkzeugs mal cos β / (1 − sin²β cos²(c − ψ)) (die eigene Bewegung der Plattform fügt ihm einen Teil hinzu, der weggelassen ist). Ihre Drehträgheit J_s zählt mit der Drehzahl des Werkzeugs: Ihr Mittel über eine Umdrehung wäre J_s (1 + cos²β) / (2 cos β), bei 30° 1 % mehr, und das von einem Teil, der 1 % von J_c ist. Gabeln außer Phase (um 90°) würden die Ungleichmäßigkeit am Werkzeug verdoppeln; das ist ein Montagefehler, nicht modelliert.

**Das Gelenk des Werkzeugs** ist ein `RotaryJoint` ([`joint.rs`](../../crates/sim-components/src/joint.rs)): `[motor.4]` und `[gearbox.4]` des Motors 4 über den gemeinsamen Tabellen (`catalog::motor_config`, wie sein Antrieb und seine Prüfurteile sie lesen: ein 1FK2104-4AF an einem NRB060-04-8), Bremse und Welligkeit wie an den Armen, die Reibung des Werkzeuglagers (`[tool]`, effects.joint_friction), keine Anschläge (die Drehung ist endlos; `axis.c.min_angle_deg`/`max_angle_deg` sind der Bereich der Steuerung). Starr (effects.joint_elasticity aus) dreht der Rotor mit dem Werkzeug mal der Übersetzung, mit dem Wirkungsgrad des Getriebes wie an den Armen; elastisch sind Rotor und Werkzeug zwei Körper hinter der Feder des Getriebes, und mit effects.shaft_torsion liegt die Torsionssteifigkeit der Welle in Reihe damit, 1 / (1/k_gear + 1/k_shaft), mit `torsional_damping_nm_s_rad` der Welle gedämpft (die Welle ist bei weitem weicher: 500 gegen 8251 N m/rad), in Reihe mit dem ganzen Getriebe als Wandler mit Hebel 1 (`transmission::Converter`): Mit effects.gearbox_lost_motion dehnt sie sich auch über das Band, und die Hysterese ist die der Reihenfeder. **Der Abtrieb des Getriebes als Körper** (effects.tool_gearbox_body, im Auslieferungszustand aus; braucht `joint_elasticity` und `shaft_torsion`): Planetenträger und Abtriebsflansch J_o (`tool.gearbox_output_inertia_kgm2`, 1e-4 kg m², ein `[estimate]`) sitzen zwischen der Feder des Getriebes und der der Welle. Die Trägheit des Katalogs am Eintrieb enthält ihn als J_o / i², so viel geht also vom Rotor ab (ein J_o / i², das nicht unter `gearbox.inertia_at_input_kgm2` liegt, wird abgelehnt), und die Trägheit der Kette ist mit dem Körper dieselbe wie ohne ihn:

```text
J_o θ̈_o = τ_gear(rotor, θ_o) − τ_s          τ_s = k_s (θ_o − c) + c_s (θ̇_o − ċ)     das Moment der Welle
J_c c̈   = τ_s + τ_bearing                    das Getriebe behält eigene Steifigkeit, Dämpfung, Band und Hysterese
Rotor gehalten: J_o J_c λ² − (J_c (k_g + k_s) + J_o k_s) λ + k_g k_s = 0
```

Zwei Eigenformen: die des Werkzeugs (für J_o → 0 die der Reihenfeder) und die des Getriebes gegen die Feder der Welle. Wie ausgeliefert mit eingeschaltetem Schalter (`sim-cli modes delta-d4`): 40,93 Hz mit 2,26 % Dämpfung und 1488,8 Hz mit dem Dämpfungsgrad 2,71, überdämpft. Die Feder der Welle und die kinetische Energie von J_o werden gespeichert, die Dämpfung der Welle wird mit dem Verlust des Getriebes gebucht.

Die Torsionseigenform des Werkzeugs bei gehaltenem Motor, √(k/J_c), steht unter `Machine::modes`: von Hand 41,07 Hz mit der Nutzlast (2,1 % Dämpfung) und 75,77 Hz ohne (3,8 %), wie ausgeliefert 40,93 Hz (2,0 %) und 74,89 Hz (3,7 %). `resonance_hz` und `mode_shape` bleiben die der Arme (wofür ein Input Shaper auf der Bahn da ist). Zustände: die des D3, dann c, ċ, (Winkel und Drehzahl des Rotors, elastisch), Bremse: 3 oder 5 mehr, und Winkel und Drehzahl des Körpers mit effects.tool_gearbox_body.

**Der eigene Antrieb jedes Arms.** Jeder Arm liest seine eigenen `[motor.<id>]`, `[gearbox.<id>]` und `[parts.<id>]` (ids 1 bis 3) über den gemeinsamen Tabellen (`catalog::motor_config`); ohne sie teilen sich die drei `[motor]` und `[gearbox]`. Die Eigenformen jedes Arms nehmen sein eigenes Getriebe.

**Kopplung an die Arme.** Nichts dreht die Parallelogramme, die Welle wirkt auf die Arme also nur mit ihrem Gewicht (effects.shaft_mass: `shaft.platform_share` von `shaft.mass_kg` an der Plattform, die Innenwelle und das untere Gelenk; das Außenrohr hängt am oberen Gelenk) und mit der Gleitreibung des Teleskops (effects.telescope_friction, `shaft.slide_friction_n` Coulomb, über `slide_friction_smoothing_m_s` geglättet, und ein viskoser Teil), einer Kraft längs der Welle gegen deren Verlängern, die die Arme über Jᵀ aufnehmen. Das Moment, das die Welle überträgt, und die Biegemomente der Gelenke auf die Plattform leisten an den Armen keine Arbeit: Die Plattform kann weder kippen noch drehen. Das eigene Schwenken der Welle um das obere Gelenk zählt nicht (wie der D3 im zusammengefassten Modell die Drehung der Unterarme weglässt).

**Signale** über die des D3 hinaus: `tool.angle`, `gearbox.4.output_torque` (beurteilt von den gemeinsamen Prüfungen `gearbox-*` des Motors 4 gegen `[ratings.4]`), `shaft.length`, `shaft.cardan_angle`, `shaft.speed`, und in den Effektansichten `motor.4.torque_*`, `power.joint_4` (Werkzeuglager), `power.shaft_4`, `power.gearbox_4`, `power.telescope`, `power.other_4`; die Energien enthalten die des Werkzeugs. Das Getriebe des Werkzeugs erwärmt sich als viertes, `gearbox_4`. **Ablehnungen** über die des D3 hinaus: `error-delta-shaft-stroke` (das Teleskop kürzer als `min_length_m` oder länger als `max_length_m`), `error-delta-cardan-angle` (ein Gelenk über `max_cardan_angle_deg` gebeugt); mit den Vorgaben erreicht die Welle jede Lage, die die Arme erreichen (0,625 m oben in der Mitte, 1,020 m am unteren Rand, höchstens 43,8° am oberen Rand). **Szene**: die des D3, dann der vierte Motor, Getriebe und Rotorbalken in der Mitte der Basis, das Teleskop als Außenrohr vom oberen und Innenwelle vom unteren Gelenk, die beiden Gelenke und ein mit dem Werkzeug gedrehter Balken unter der Plattform. **Kollisionskörper**: die des D3 und das Rohr und die Innenwelle als Kapseln längs davon, mit ihren halben gezeichneten Breiten (15 und 8 mm).

**Bahnen mit Drehung**: `line,x,y,z,c` (Geraden gehen auf beliebig vielen Achsen); Bögen und Splines gibt es nur auf zwei und drei Achsen, am D4 werden sie also abgelehnt. Nicht modelliert: Gabeln außer Phase, Reibung und Spiel der Kardangelenke, Biegung und Schwenken der Welle. Die Trägheit des Schwenkens ist, was das Zusammenfassen weglässt: Gegen eine Welle aus zwei Körpern zwischen den Gelenken liegen die Momente der Arme höchstens 0,458 N m daneben, 5,8 % des größten des Zustands ([unabhängige Referenz](validierung.md#unabhängige-referenz)).

## Arme im Werkzeugraum (SCARA, sechsachsiger Arm)

Quelle: [`machine-joint-kit/src/tool.rs`](../../crates/machine-joint-kit/src/tool.rs), eingebunden in `arm.rs`; die Seite der Gelenkmaschine in [`chain.rs`](../../crates/sim-components/src/chain.rs). Mit `kinematics.tool_space` sind die Achsen von `scara` und `urdf-arm` die Lage des Flanschs; die Dynamik der Gelenke (Newton-Euler auf der URDF-Kette), Antriebe, Verluste und Signale sind unverändert, in Gelenkkoordinaten. Einzelheiten, Ablehnungen und der von der sechsachsigen inversen Kinematik behaltene Zweig: [Mechanismen](mechanismen.md#werkzeugraum).

```text
SCARA       x = x1 + L1 cos(q1 + φ1) + L2 cos(q1 + q2 + φ2),  y ebenso mit sin,  z = z0 + s q3,  c = c0 + q1 + q2 + q4
            cos β = (r² − L1² − L2²) / (2 L1 L2),  β = ±acos (Ellbogen),  q1 = atan2(y, x) − atan2(L2 sin β, L1 + L2 cos β) − φ1,  q2 = β − φ2 + φ1
sechs Gel.  (x, y, z) = p_tip(q),  r = (rx, ry, rz) = log(R_tip(q) R_0ᵀ);  Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e,  e = (p* − p, ℓ (r* − r)), J = ∂(p, ℓ r)/∂q,  λ = 1 mm,  ℓ = |p_tip − p_joint2| in der Grundstellung
Geschw.     q̇ = J⁻¹ v,  q̈ = J⁻¹ (a − J̇ q̇),  J̇ q̇ = [f(q + h q̇) − 2 f(q) + f(q − h q̇)] / h²,  h |q̇| = 1e-4,  J = ∂f/∂q mit zentralen Differenzen
Vorsteuer.  τ = (M q̈ + h(q, q̇)) / i + J_rotor i q̈   je Motor (im Gelenkraum bleiben die Geschwindigkeitsglieder wie zuvor weg)
Kondition   κ = √(λ_max / λ_min) von Jᵀ J (Jacobi-Rotationen): SCARA von ∂(x, y)/∂(q1, q2), sechs Gelenke der geometrischen 6 × 6 (Drehzeilen die Winkelgeschwindigkeit, × ℓ, nicht die Rate des Rotationsvektors)
```

Ein redundanter Arm (weniger Achsen als Gelenke) nimmt q̇ und q̈ aus zentralen Differenzen seiner inversen Kinematik über 1e-3 der Einheiten des Werkzeugs, den Nullraum durch Newton-Schritte auf 1e-13 rad eingestellt (auf die Rundung von J, wo das nicht erreicht wird), damit die Vorsteuerung nicht vom vorigen Aufruf abhängt.

Die Grenzen von `rx`, `ry`, `rz` (`max_velocity_rad_s` und die übrigen) wirken auf die Raten des Rotationsvektors, nicht auf die Winkelgeschwindigkeit: Sie unterscheiden sich um (θ/2) / sin(θ/2) um die eigene Achse des Vektors und quer dazu um mehr, in der Grundstellung (θ = π/2) lässt eine Grenze von 1,5 rad/s auf `rz` also eine Drehung mit 1,91 rad/s zu. Die eigenen Prüfungen der Maschine `tool-angular-speed` und `tool-angular-acceleration` halten deshalb im zeitoptimalen Plan die Winkelgeschwindigkeit |ω| und -beschleunigung |dω/dt| des Flanschs (aus der geometrischen Jacobi-Matrix, `Pose::angular_motion`; Signale `tool.angular_speed`, `tool.angular_acceleration`) auf der kleinsten der gewählten Geschwindigkeits- und Beschleunigungsgrenzen von `rx`, `ry`, `rz`, wobei der Plan sie als c·a + b·v + d·v² des starren Modells anpasst (exakt auf einer Geraden, deren Slerp um eine Achse dreht: |ω| = |J_ω p′| v, |dω/dt| = |J_ω p′| |a|); die Prüfungen nennen die Signale `plan.tool.angular_speed` und `plan.tool.angular_acceleration`, und die Prüfurteile beurteilen sie an der starren Bewegung des Sollwerts (Lage, Geschwindigkeit und Beschleunigung des Plans durch `rigid_checks`, einmal je Millisekunde), nicht am simulierten Durchlauf (dort gab allein das Schwingen der Getriebe 22 rad/s² im Werkzeugzyklus des Arms, dessen Plan die Orientierung hält): Ein innerhalb davon geplanter Zyklus besteht, ein schneller geplanter besteht nicht (`the_flanges_angular_limits_are_judged_on_the_planned_motion`). Die Signale zeigen die simulierten Werte. Auch ein nach `axis_limits` getakteter Zyklus hält sie ein (`MotionLaw::spin`, `profile::spin_rates`): Eine im Rotationsvektor gerade Bewegung begrenzt ihre Geschwindigkeit durch |ω| ≤ g₁ ṡ und ihre Beschleunigung durch |dω/dt| ≤ g₁ |s̈| + g₂ ṡ² (g₁, g₂ das größte |J ṙ| und |d(J ṙ)/ds| längs davon, an 65 Stellen abgetastet; höchstens die halbe Beschleunigungsgrenze für g₂ ṡ²), dann wird die Beschleunigung angehoben, solange das eigene |dω/dt| = |J ṙ s̈ + d(J ṙ)/ds ṡ²| der Bewegung (die beiden als Vektoren, zu 1024 Zeiten des Profils) innerhalb der Grenze bleibt, ein Slerp von `path::plan_within` (auch am Arm auf einer Fahrachse, dessen Rotationsvektor seiner Fahrachse folgt) durch den Winkel über seine Länge. In der Grundstellung dreht eine reine Drehung um 0,5 rad auf rz mit 1,351 rad/s: Dort bindet die Grenze von rz, weil der Flansch mit |J e_z| = 2√2/π = 0,900 der Rate quer zu seinem Rotationsvektor dreht; 0,5 rad auf rx und rz zugleich drehten ohne die Grenzen des Flanschs mit 1,91 rad/s und halten mit ihnen 1,499 rad/s und 7,99 rad/s² ein (`the_flanges_spin_on_a_move_uses_its_limits`); Bewegungen nur des Orts werden getaktet wie zuvor (`a_reorientation_timed_by_the_axis_limits_keeps_the_flanges_angular_limits`).

**Biegung der Glieder** (`effects.link_bending`, nur an den Armen; im Auslieferungszustand aus). Jedes Glied mit einem Querschnitt in `[link_bending]` biegt sich als Kragarm von seinem Gelenk bis zum nächsten (nach dem letzten bis zum Flansch) in einer ersten Form nahe der nach Euler-Bernoulli (die einfachste Gestalt, um die Gleichungen daran zu lesen; die Formen, die das Modell nimmt, stehen unten), in der Ebene, in der sein Gelenk es dreht (quer = Achse × längs), je Glied ein Zustand d (die Durchbiegung seiner Spitze) und dessen Rate, nach den Zuständen der Gelenkmaschine (`chain::Mechanism::flex_modes`, `beam::cantilever_mode`):

```text
E I = E π (D⁴ − d⁴) / 64,   L die Länge des Glieds,   m seine URDF-Masse (gleichmäßig verteilt)
k_mod = 1.875104⁴ / 4 · E I / L³ = 3.0906 E I / L³,   c = 2 ζ sqrt(k_mod m_mod)
m_mod d̈ + c ḋ + k_mod d = Q_g − ṗ                   (einseitig; m_mod, Q_g und p unten)
```

Drehachse = längs × quer. Die Körper hinter dem Glied sitzen ganz auf seiner Spitze, mit ihrer Drehträgheit (`field`; unten; die, die die Stange eines Parallelogramms hält, bewegen sich mit der Spitze, ohne zu drehen, siehe „Biegende Glieder mit Stangen“), und m_mod ist die Diagonale von M_d bei Gelenkwinkeln null (m / 4 und alles dahinter, eine schwingende Nutzlast als wäre sie fest, wo sie hängt). Ein Glied allein schwingt also mit der Frequenz nach Euler-Bernoulli 1,875104² / 2π · sqrt(E I / (m L³)) (ein Stahlrohr 60 × 4 mm von 0,8 m und 4,5 kg: 88,96 Hz), und eine Spitzenlast F biegt es um F L³ / (3,09 E I), die des statischen Kragarms auf 3 %. Die Beschleunigungen der Körper kommen aus denen der Gelenke (zentrale Differenzen über ±1 µs längs q̇ und q̈ von `Chain::body_states`). Einseitig, wie der [nachgiebige Grund](#nachgiebiger-grund): Die Gelenke spüren die Biegung der Glieder nicht (beidseitig mit `effects.link_bending_reaction`, unten). Im Werkzeugraum bewegt sich der Flansch mit der Spitze jedes Glieds und dreht mit dessen Neigung, d · quer + 1,3765 d / L · Drehachse × (Flansch − Spitze), seine Drehung über exp und log zum Rotationsvektor addiert; im Gelenkraum sind die Gelenke die Werkzeuglage, die die Biegung nicht bewegt (ihre Signale `link.<n>.bend` zeigen sie). Ein Glied längs der Achse seines Gelenks (die Grundsäule) hat keine Biegung (Abkürzung in `arm.rs`). Biegung der Glieder und Parallelogrammstangen, die eigene Körper sind (`arm.bars_turns_with`), werden zusammen abgelehnt: Eine Stange schließt eine Schleife, die die Kragarmformen der Glieder nicht haben. Gegen den exakten Balken liegt das Verfahren mit einer Eigenform mit einer Spitzenmasse um 1,2 bis 2,6 % zu hoch und mit einer Drehträgheit an der Spitze um bis zu 15,7 % (das Rohr von 4,5 kg mit J = 0,3 m L² an der Spitze), weshalb es nicht mehr verwendet wird, einseitig seit dem 22. November und beidseitig seit dem 23. Dezember: Jede Biegung hat zwei Formen (unten).

**Einseitig: ein Ritz-Paar je Biegung** (seit dem 22. November). Einseitig (ohne `effects.link_bending_reaction`) hat jede Biegung zwei Formen, w = a ξ² + b ξ³ (ξ = x / L): ein Ritz-Paar über die statischen Biegelinien des Kragarms unter einer Spitzenkraft und unter einem Spitzenmoment. Seine Steifigkeit K = E I / L³ [[4, 6], [6, 12]] (∫ w″ v″) und M aus `modal` bei Gelenkwinkeln null in den rohen Formen (der eigene Körper m ∫ w v: [[1/5, 1/6], [1/6, 1/7]]; die Spitze bewegt sich um a + b und dreht um (2a + 3b) / L; der eigene Anteil des Körpers ∫ w = a/3 + b/4) geben det(K − ω² M) = 0, und die beiden Eigenvektoren werden die Formen (`Arm::ritz`), bei Gelenkwinkeln null in Masse und Steifigkeit entkoppelt, jede läuft einseitig also für sich: die niedrigere auf eine Spitzendurchbiegung von 1 skaliert (`link.<n>.bend`), die höhere auf ∫ w² = 33/140 (`link.<n>.bend_2`; quer zur Ebene `bend_across`, `bend_across_2`). Das Paar spannt die statischen Formen auf, eine Spitzenkraft, ein Spitzenmoment oder das eigene Gewicht des Glieds biegen seine Spitze also wie der exakte Balken (das Rohr 60 × 4 mm unter seinem Gewicht: 48,506 µm, die Summe der Spitzen beider Formen; die exakte Eigenform allein gab 49,16 µm), und die niedrigste Frequenz ist mit dem, was das Glied trägt, auf 0,48 % die des exakten Balkens: +0,475 % ohne Last (89,381 Hz gegen 88,958 Hz; die Ritz-Schranke für x², x³), höchstens +0,11 % mit irgendetwas an der Spitze, über Spitzenmassen von 0 bis 3 m und Drehträgheiten von 0 bis 0,3 m L² (`the_bend_modes_lowest_is_the_exact_beams_over_tip_masses_and_inertias`). Die zweite ist eine obere Schranke, nicht die zweite Eigenform des Balkens (880,6 Hz beim nackten Rohr, dessen zweite bei 557,5 Hz liegt). Die exakte erste Eigenform mit der statischen Form (das zuerst erwogene Paar) läge bei einer Drehträgheit von 0,1 m L² um 1,4 % zu hoch und bei 1 m L² um 3,9 %. `link.<n>.bend` ist jetzt die Koordinate der ersten Form, der Anteil ihrer Spitze an der Durchbiegung; die Durchbiegung der Spitze sind die beiden Koordinaten, mit ihren Spitzen gewichtet. Beidseitig wird das Paar nicht frei gelassen: Neben ihrem Gelenk lassen zwei Formen das Gelenk drehen, ohne zu bewegen, was das Glied trägt, und auf dieser kleinen Trägheit wirkt der Wirkungsgrad des Getriebes (sein geglätteter Übergang zwischen treibend und getrieben unter Last) als für den Integrator zu steifer Dämpfer: Am sechsachsigen Arm mit Schwerkraft, elastischen Getrieben und den Gliedern beidseitig in ihren Ebenen wuchs der größte Eigenwert der Zustandsraten von 5,0e4 auf 3,4e5 1/s (RK4 hält beim Schritt von 15,6 µs etwa 1,8e5; 2,1e4 mit ausgeschaltetem `gearbox_efficiency`), und der Arm driftete in Ruhe in einer Sekunde um 5,9e-6 rad. Beidseitig folgt die zweite Form deshalb der ersten (unten).

**Richtungen** (`link_bending.directions`, im Auslieferungszustand `["in_plane"]`, das Modell oben). `out_of_plane` fügt die Biegung quer zu dieser Ebene hinzu (quer' = längs × quer, mit der Drehung um längs × quer' = −quer), `torsion` die Verdrillung um die Länge des Glieds: je Glied je eine weitere erste Eigenform, die Zustände nach den anderen in der Reihenfolge der Liste. Die Verdrillung ist eine Welle ab dem Gelenk, deren Spitze um d (rad) um die Linie des Glieds dreht, Steifigkeit k = G I_p / L, I_p = 2 I = π (D⁴ − d⁴) / 32 (`link_bending.shear_modulus_pa`), ihre Form wächst gleichmäßig längs des Glieds. Signale `link.<n>.bend_across` (m) und `link.<n>.twist` (rad).

Jede Form, auch die einseitige Biegung in der Ebene des Gelenks, nimmt die Körper hinter ihrem Glied ganz: Jeder sitzt auf der Spitze, sein Schwerpunkt bewegt sich je Einheit von d um t_k = u + r × (c_k − Spitze), und er dreht um r (eine Biegung: u = quer, r = 1,3765 / L · Drehachse; eine Verdrillung: u = 0, r = längs), seine Drehträgheit zählt mit. Der eigene Körper des Glieds nimmt seinen Anteil: eine Biegung bewegt seinen Schwerpunkt um ∫ w = a/3 + b/4 und dreht ihn um 12/L ∫ (ξ − ½) w = (a + 0,9 b) / L, womit seine Drehträgheit den Drehimpuls um den Schwerpunkt hat, den die Bewegung der Biegung längs einer gleichmäßigen Stange hat (bis zum 23. Dezember weggelassen: ein nacktes Glied an einem weichen Getriebe spürte dann ein Drittel zu wenig von der Drehung des Gelenks), eine Verdrillung die Hälfte von r und von r × (c − Ursprung). Je Form

```text
p_i   = Σ_k m_k t_ik · v_k + r_ik · I_k ω_k            der Impuls der Form (B q̇: Spalte j von B ist p bei Einheitsgeschwindigkeit des Gelenks j)
Q_g,i = Σ_k m_k t_ik · g                               ihre Last durch die Schwerkraft
M_d   = Σ_k m_k t_i · t_j + r_i · I_k r_j  + own       own: eine Biegung m (∫ w² − (∫ w)² − ((a + 0.9 b)² / 12)), eine Verdrillung J_line / 12 (J_line um die Linie des Glieds)
```

so dass die modale Masse des eigenen Körpers die der Form ist (m ∫ w², J_line / 3; was die URDF-Trägheit eines Glieds über m L² / 12 der gleichmäßigen Stange hat, dreht mit) und M_d mit den Gelenken positiv definit bleibt. Einseitig ist die Last Q_g − ṗ (ṗ mit zentralen Differenzen längs q̇ und q̈) und die modale Masse die Diagonale von M_d bei Gelenkwinkeln null. Ein Rohr mit einer Drehträgheit J an der Spitze verdrillt sich mit sqrt(G I_p / (L (J + J_own / 3))) / 2π: Stahl 60 × 4 mm (G 8,1e10 Pa), 0,8 m, J = 0,5 kg m², J_own = 3,546e-3 kg m²: 53,2699 Hz, ohne den Anteil des Rohrs 53,3328 Hz, die exakte Wurzel von β tan β = J_own / J 53,26988 Hz; ein rundes Rohr biegt sich in beiden Ebenen gleich.

**Beidseitig** (`effects.link_bending_reaction`; im Auslieferungszustand aus, dann ist alles oben auf das Bit unverändert). Die Formen sind eigene Koordinaten neben den Gelenken, eine Massenmatrix für beide (`chain::FlexCoupling`, `Mechanism::flex_coupling`):

```text
T = ½ q̇ᵀ M q̇ + ḋᵀ B q̇ + ½ ḋᵀ M_d ḋ,   V = V(q) − dᵀ Q_g(q) + ½ dᵀ K d
M q̈ + Bᵀ d̈ = τ − h + G                 G_j = ∂(dᵀ Q_g) / ∂q_j = Σ_i d_i Σ_k m_k g · ∂t_ik/∂q_j   (die Gewichtsverlagerung der gebogenen Glieder)
B q̈ + M_d d̈ = Q_g − Ḃ q̇ − ½ Ṁ_d ḋ − K d − C ḋ
```

gemeinsam gelöst (im starren Modell mit der reduzierten Trägheit der Rotoren, im elastischen hinter den Federn der Getriebe). Ḃ q̇ und Ṁ_d mit zentralen Differenzen über ±1 µs längs q̇; ∂t/∂q_j aus den Geschwindigkeiten der Körper bei Einheitsgeschwindigkeit des Gelenks j. Mit diesen Gliedern ändert sich T + V allein um die Arbeit der Gelenke abzüglich der Dämpfung C ḋ² der Glieder, die die Maschine als `power.link_bending` angibt; T, V und ½ dᵀ K d stehen in `energy.*`. (Die Glieder zweiter Ordnung von Lagrange in den kleinen d, ḋ — die Fliehkraftversteifung und die Kreiselglieder in ḋ q̇ — sind weggelassen; auch das ½ Ṁ_d ḋ und G wegzulassen ließe eine Drift.) In Ruhe halten die Getriebe das Gewicht abzüglich G. Die Gelenke spüren die Biegung: Die Federkraft des biegenden Glieds erreicht das Gelenk über B, die Motoren sehen sie in ihrem Schleppfehler und regen sie über den Regelkreis an.

**Beidseitig: die zweite Form folgt** (`Arm::lean`, seit dem 23. Dezember; vorher die exakte erste Eigenform allein mit einer statischen Koordinate daneben). Jede Biegung hat die beiden Formen w₁ = (3ξ² − ξ³) / 2, die statische unter einer Spitzenkraft, und w₂ = (ξ³ − ξ²) / 2, der Rest ihres Raums mit der unter einem Spitzenmoment, die die Spitze lässt, wo sie ist, und sie um 1 / (2L) dreht; ∫ w₁″ w₂″ = 0, K = E I / L³ · diag(3, 1). Nur die Amplituden d der ersten Formen (und die Verdrillungen) sind Zustände. Die zweiten folgen, wie die langsamen Eigenformen der Glieder sie haben: mit M den Massen aller Formen beim q der Gelenke (`modal`) und x = D d gilt K₂ x₂ = ω² (M x)₂ mit ω² = (Dᵀ M D)⁻¹ Dᵀ K D, zweimal genommen ab D ohne zweite Form (ein verbessertes reduziertes System: O'Callahan, *A procedure for an improved reduced system (IRS) model*, IMAC 1989). `flex_coupling` ist dann DᵀMD, DᵀKD, DᵀB, DᵀQ_g bei diesem D, dessen Änderung mit q in Ḃ, Ṁ_d und in G_j = −∂V/∂q_j steckt (zentrale Differenzen des Potentials der Biegung), so dass die Energie schließt. Der Teil der Last der Gewichte, den der Raum von D nicht nimmt, hat keine Trägheit: r = K⁻¹Q − D (DᵀKD)⁻¹ DᵀQ, eine statische Verschiebung der Formen, die das Werkzeug bewegt (`Mechanism::static_shift`, ihre Rate weggelassen) und dem Potential −½ r · Q hinzufügt; die Glieder biegen sich also wie der exakte Balken unter einer Spitzenkraft, einem Spitzenmoment und ihrem eigenen Gewicht durch: das waagerecht liegende Rohr 60 × 4 mm um 48,506 µm (`a_level_link_sags_under_its_weight_as_a_cantilever_does_two_way`). `link.<n>.bend` ist d, die Durchbiegung der Spitze, `link.<n>.bend_static`, was das Gewicht daneben hinzufügt (quer zur Ebene des Gelenks `link.<n>.bend_across_static`). Die Grenzen: Die niedrigste Frequenz liegt über alles, was die Maschinen tragen, auf 0,5 % bei der der exakten Balken: ein eingespanntes Glied mit Spitzenmassen von 0 bis 3 m und Drehträgheiten von 0 bis 0,3 m L² höchstens +0,475 % (nackt; `the_bend_modes_lowest_is_the_exact_beams_over_tip_masses_and_inertias`), zwei Rohre an zwei elastischen Getrieben bei Ellbogen von −2,6 bis 2,6 rad mit 0, 5 und 15 kg und Drehträgheiten an der Spitze gegen die exakten Randbedingungen beider Balken (`two_bending_links_ring_as_the_exact_beams_at_every_elbow`). Die höheren gekoppelten Eigenformen sind weniger genau: Über 3000 zufällige Gliederpaare lag die zweite in 95 von 100 Fällen auf 0,9 %, weiter daneben, wo sie nahe an einer der weggelassenen liegt. Der Bereich des Integrators bleibt, weil die Formen ohne eigenen Zustand keine schnelle Eigenform bringen: Die schnellste Rate des sechsachsigen Arms in Ruhe ist 8,0e4 1/s gegen die 1,78e5 1/s, die ein Schritt von 15,6 µs hält (`two_way_bending_leaves_the_arm_within_the_integrators_reach`).

`modes` führt beidseitig die Eigenformen von Gelenken und Gliedern zusammen bei gehaltenen Motoren auf: K x = ω² M x über die Gelenke (elastisch auf der Steifigkeit ihrer Getriebe; starr gehalten; passive Gelenke gehalten) und die Formen, M das der Last (`chain::generalized_modes`: Cholesky, Jacobi-Rotationen), jede mit ihrem Dämpfungsgrad aus dem gedämpften Problem (C die Dämpfer der Getriebe und der Glieder): der Eigenwert λ von M λ² + C λ + K, der zu der Eigenform gehört (der der Begleitmatrix [[0, I], [−M⁻¹K, −M⁻¹C]], der −ζ₀ω + iω√(1 − ζ₀²) am nächsten liegt, ζ₀ = xᵀ C x / 2ω an der ungedämpften Form, `shapes::eigen_near`), C(ω) eines Maxwell-Arms bei |λ| neu genommen, bis es stimmt, ζ = −Re λ / |λ| (`chain::matrix_modes_at`; auch `matrix_modes` des Krans und des Seilroboters). Das `hz` einer Eigenform bleibt das ungedämpfte ω / 2π von K x = ω² M x, die Frequenz, die ein ihr folgender Shaper nimmt; |λ| unterscheidet sich davon, wo C nahe beieinander liegende Eigenformen koppelt (das Gliederpaar des SCARA mit beidseitig biegenden Gliedern: 680,11 und 737,46 Hz ungedämpft, |λ| 687,36 und 729,68 Hz). An der ungedämpften Form genommen war dieses Paar mit 0,0756 und 0,0844 gedämpft gegen 0,0741 und 0,0860 der linearisierten Maschine; aus dem gedämpften Problem 0,074087 und 0,085952, die der linearisierten Maschine auf 3e-7 (`the_modes_are_damped_as_the_linearised_machine_at_the_nut`, jede Eigenform; `coupled_modes_are_damped_as_the_damped_problems_roots`: zwei Gelenke mit nicht proportionalem C, gegen die Wurzeln von det(M λ² + C λ + K) nach dem Newton-Verfahren, 0,10338, wo die Schätzung an der Form 0,10636 gab). Eine überdämpfte Eigenform (ζ₀ ≥ 1) oder eine, deren Eigenwert näher am Start einer anderen liegt als an ihrem eigenen, behält die Schätzung. `resonance_hz` nimmt nur die Frequenzen. Ein Rohr von 0,45 kg mit 20 kg an der Spitze an einem Getriebe von k_g = 2e5 N m/rad, sein Motor gehalten: Gelenk und Glied sind für die Spitze zwei Federn in Reihe, L² / k_g + L³ / (3 E I), k_s = 163102 N/m, sqrt(k_s / 20 kg) / 2π = 14,37 Hz; mit der eigenen Masse des Rohrs ist die gekoppelte Eigenform 14,32636 Hz, die des exakten Balkens an dieser Fußfeder auf 0,1 % (einseitig schwingt das Gelenk allein mit 19,82 Hz und das eingespannte Rohr mit 20,73 Hz); aus der Geraden losgelassen schwingt die Spitze mit dieser Frequenz um ihre statische Durchbiegung, L τ / k_g und die des Kragarms M g L³ / (3 E I) + m g L³ / (8 E I), 1,21443 mm.

Ohne beidseitige Glieder führt ein Arm (mehr als ein Gelenk, elastisch) die Eigenformen seiner Gelenke ebenso bei gehaltenen Motoren auf, K x = ω² M x über die Gelenke allein auf den Steifigkeiten ihrer Getriebe mit den Dämpfern der Getriebe (`JointMachine::held_modes`), neben den eigenen Biegeformen seiner Glieder; `resonance_hz`, worauf `effects.shaper_follows_pose` den Input Shaper stellt, ist die niedrigste (mit beidseitigen Gliedern die niedrigste der gekoppelten). Vor dem 15. November 2026 gab ein Arm keine Resonanz an: Die Zweimassenformel, Motor und Last am Getriebe mit freiem Motor, gilt einem Gelenk und bleibt dabei. Prüfungen: Zwei Gelenke auf 100 und 50 N m/rad mit M = [[2, 0,5], [0,5, 1]] kg m² schwingen mit 0,967314 und 1,399712 Hz, ungekoppelt jedes mit √(k / J) / 2π (`held_joint_modes_are_the_hand_solved_eigenvalues`). An Getrieben von 2e5 N m/rad gibt der Turm des Palettierers bei voller Reichweite seines Arms 5,95 Hz an (8,30 Hz am Start der langen Bewegung; an den mitgelieferten von 2,5e5 N m/rad gibt `sim-cli modes palletiser` in der Startlage 9,17 Hz); nach der Bewegung schwingt er mit 5,30 Hz nach. Der Motor ist nicht starr gehalten: Seine Kaskade hält den Rotor mit Z = Kp (1 + 1 / (jω Tn)) (Kv + jω) − ω² J, i² Z am Gelenk in Reihe mit dem k des Getriebes, was die Eigenform auf 5,36 Hz senkt, 1,0 % neben dem Schwingen (`the_palletisers_turret_rings_at_its_held_mode_softened_by_the_velocity_loop`): Die angegebene Eigenform ist die obere Schranke, der sich ein steifer Regelkreis nähert. Die Coulomb-Reibung des Rotors T(ω) = T_c tanh(ω / ω_s) fügt Z ihre Beschreibungsfunktion N(V) = 2 / (π V) ∫₀^π T(V cos u) cos u du als Dämpfer jωN(V) hinzu: Er wächst, während das Schwingen abklingt, hält den Rotor immer steifer, und die Amplitude fällt um Im k_s / (2 ω M) je Sekunde (Mittelung nach Krylov und Bogoliubov): 5,635 Hz von Hand über die 3 s nach der Bewegung gegen ein Schwingen mit 5,638 Hz bei den mitgelieferten Verstärkungen, 5,330 gegen 5,344 Hz bei Kp 0,4 und Kv 50, geprüft auf 0,5 %. Mit der Reibung im Zahneingriff der Getriebe steigt das Schwingen beim Abklingen wieder (5,60 Hz über seine ersten 3 s), weil der Turm in jeder Periode länger am Gehäuse haftet.

Ein einzelnes Gelenk (`JointMachine::single_joint_modes`) führt die Verdrehung x = q − r des Getriebes zwischen dem freien Rotor (J i² am Gelenk) und dem Gelenk auf, neben jedem passiven Gelenk auf seiner eigenen Feder (die Verdrehung des Tischs eines Schrittgetriebes), über die Masse der Last gekoppelt, die starre Bewegung des Gelenks herausgenommen (das Schur-Komplement M_ss − M_sq M_qs / M_qq über s = (x, p)); ein passives Gelenk ohne eigene Feder (der Spalt am Stößel der Kurvenscheibe) ist gehalten. Ohne passive Gelenke ist das die Zweimassenform, ζ = c / (2 √(k μ)), μ = M J i² / (M + J i²) (vor dem 21. November 2026 wurde ihre Dämpfung als 0 angegeben, und die Verdrehung des Tischs fehlte). Mit `effects.table_twist` führt das Kurvenschrittgetriebe in seiner Rast 98,704 Hz auf, ζ 0,030 (√(2e5 / 0,52) / 2π, `the_table_twist_is_among_the_modes_with_its_damping`), und `resonance_hz` ist diese niedrigste. `sim-cli modes --shapes` zeigt daneben die nächstliegende Eigenform des mit freien Motoren linearisierten Modells; im Stillstand enthält dieses Modell die Steigung der geglätteten Coulomb-Reibung, μ F / v_s, als Dämpfer, was an der Kurvenscheibe 247 Hz bei ζ 0,40 für die angegebenen 364,24 Hz gibt (ζ 0,16 vom Dämpfer des Getriebes): mit ausgeschalteter Reibung des Gelenks 362,50 Hz bei ζ 0,033, dazu mit ausgeschalteter Reibung des Motors und ausgeschaltetem Wirkungsgrad des Getriebes 364,21 Hz. Mitten im Schritt koppelt die Verdrehung des Kurvenschrittgetriebes an den Antrieb: 102,76 Hz bei θ = 0, gegen die 98,70 Hz der Rast, wo der Tisch nach einem Schritt schwingt.


Der Zyklus des sechsachsigen Arms im Werkzeugraum (`arm-tool.toml`, die mitgelieferten Schätzungen in `[link_bending]`, `sim-cli analyze`), m und rad:

| Biegung | Bahnfehler Spitze | Bahnfehler effektiv | Schleppfehler Spitze | Spitze im Verweilen (Einschwingen) | Winkel im Verweilen, Spitze |
| --- | --- | --- | --- | --- | --- |
| aus (Auslieferungszustand) | 2,173e-3 | 1,250e-3 | 2,260e-3 | 1,734e-3 | 2,443e-3 |
| einseitig, in_plane | 2,333e-3 | 1,331e-3 | 2,424e-3 | 1,846e-3 | 2,612e-3 |
| beidseitig, in_plane | 2,330e-3 | 1,331e-3 | 2,432e-3 | 1,854e-3 | 2,625e-3 |
| beidseitig, alle drei Richtungen | 2,330e-3 | 1,333e-3 | 2,432e-3 | 1,854e-3 | 2,625e-3 |

Die eigenen Eigenformen der Glieder (45,2, 78,7, 210,3, 426,6, 993,8 und 3626 Hz bei 2 % Dämpfung, zwei je Glied, `sim-cli modes` mit einseitig eingeschalteter Biegung) liegen über den niedrigsten Eigenformen des Arms (8 bis 27 Hz) und den Lageregelkreisen, die Biegung fügt den Fehlern des Werkzeugs also 6 bis 8 % hinzu, und die Rückwirkung ändert sie gegen einseitig um weniger als 1 % (neu gerechnet am 27. Dezember 2026, mit der seither mitgelieferten Reibungsvorsteuerung), die anderen Richtungen noch weniger: Die Vorgabe im Auslieferungszustand bleibt, wie sie war (Biegung aus, eingeschaltet einseitig); beidseitig ist für Glieder, die weich genug sind, um in die Nähe der Frequenzen der Getriebe oder der Regelkreise zu kommen, und wo die Energie der Biegung oder ihre Last auf die Motoren zählt.

Die Einheiten der Gelenke sind ihre eigenen (`JointSpec::unit`), nicht mehr die der Achsen: Das Lagesignal eines Gelenks, die Einheit seiner Kraft und ob es ein Abtriebsmoment des Getriebes hat, folgen dem Gelenk. Der zeitoptimale Planer liest die Grenzen der Motoren über `feedforward_torque_moving`, längs einer Geraden des Werkzeugs wird er also langsamer, wo ein Motor seine Bemessungsdrehzahl erreicht. Bevor eine Bahn so schnell getaktet wird, wie die Motoren es zulassen, prüft `Controller::plan_path` die Bahn, wie sie innerhalb der Achsgrenzen geplant ist: Eine Lage darauf, in die die Maschine nicht fahren kann (eine Singularität, wo die Motoren unendlich schnell drehen müssten), wird sofort mit `error-path-range` abgelehnt, wo der zeitoptimale Plan dort bis zum Stillstand langsamer würde.

## Tripod

Quelle: [`machine-tripod/src/lib.rs`](../../crates/machine-tripod/src/lib.rs). Eine 3-RPS-Plattform: drei Elektrozylinder,
jeder mit einem Drehgelenk an der Basis (um die Tangente des Basiskreises, Radius rb), einem Bein als Kugelgewindetrieb
der Länge L_i = L_closed + q_i und einem Kugelgelenk an der Plattform (Radius rp), die Gelenke bei t_i = 0, 120, 240 Grad.
Jedes Bein ist ein Gelenk von `chain::JointMachine` (Spindel, Kupplung, Reibung, Anschläge, Motor; starr und elastisch wie
dort). Die Werkzeuglage ist x = (z, rx, ry); der Ort der Plattform folgt in geschlossener Form:

```text
Lage        R = Rx(rx) Ry(ry) Rz(g),  p = (p_x, p_y, z)
Bedingungen e_i . (p + R a_i) = 0   (e_i = (−sin t_i, cos t_i, 0), jedes Plattformgelenk in der Ebene seines Beins)
            ⇔ R12 = R21,  p_x = rp (R11 − R22) / 2,  p_y = −rp R21
geschlossen tan g = −sin rx sin ry / (cos rx + cos ry),  p_x = rp (cos ry cos g + sin rx sin ry sin g − cos rx cos g) / 2,
            p_y = rp cos ry sin g      (zweite Ordnung: p_x ≈ rp (rx² − ry²)/4,  p_y ≈ −rp rx ry / 2,  g ≈ −rx ry / 2)
invers      d_i = p + R a_i − B_i,  L_i = |d_i|,  u_i = d_i / L_i,  b_i = R a_i
Dyname      G xi = (q', 0),  G = [u_i, b_i × u_i ; e_i, b_i × e_i],  A = G⁻¹[:, 0..3],  xi = A q'
Raten       z' = v_z,  rx' = w_x + tan ry (sin rx w_y − cos rx w_z),  ry' = cos rx w_y + sin rx w_z;  K⁻¹ = S A
direkt      Sehne x += K(home)⁻¹ (q − q(x)), dann K(x1)⁻¹, solange jeder Schritt den Fehler halbiert; auf 1e-13 m
Beschleun.  G xi' = (q'' − a0, −c0),  a0_i = (|w_i|² − (u_i · w_i)²) / L_i + u_i · (w × (w × b_i)),  w_i = v + w × b_i,
            c0_i = e_i · (w × (w × b_i));  xi' = A q'' + β,  β = G⁻¹ (−a0, −c0)
Plattform   M_xi = [[m 1, −[s]×], [[s]×, I_p]],  s = R s_b,  I_p = R I_b Rᵀ   (um die Mitte der Plattform)
            c = (w × (w × s), w × I_p w),  g = (0, 0, m g, g s_y, −g s_x, 0)
Gelenke     M_q = Aᵀ M_xi A,  h = Aᵀ (M_xi β + c + g),  M_q q'' + h = f      (Aᵀ Cᵀ = 0, Aᵀ Jᵀ = 1)
Potential   V = g (m p_z + s_z)
Impuls      L = m v + w × s,  H_O = s × v + I_p w + p × L,  erstes Moment m p + s
```

m, s_b und I_b (im Plattformsystem, um die Mitte) summieren die Plattform (`mass.platform_kg`, `platform_inertia_kgm2`)
und, wenn aufgenommen, die Nutzlast (`mass.payload_kg` bei `payload_offset_m` mit ihrer eigenen
`payload_inertia_kgm2`, nach dem Satz von Steiner). Jedes Bein sind zwei weitere Körper, die mit seiner Richtung u
schwenken, nach d'Alembert zu M_xi und c + g addiert: der Teil der Kolbenstange (`leg.platform_share` von `leg.mass_kg`,
Schwerpunkt `leg.platform_part_centre_m` vom Plattformgelenk) bei X = P − c u und der Teil des Gehäuses (der Rest,
Schwerpunkt `leg.base_part_centre_m` vom Basisgelenk) bei X = B + c u, jeder mit seiner Trägheit I_t um seinen Schwerpunkt
quer zum Bein (`leg.*_part_inertia_kgm2`, 0 eine Punktmasse; u' = (1 − u uᵀ) d' / L, d' die Geschwindigkeit des
Plattformgelenks): m A_pᵀ A_p + I_t A_uᵀ A_u auf M_xi und m A_pᵀ (a0 + g e_z) + I_t A_uᵀ u'' auf c + g, mit
A_u = (1 − u uᵀ) [1, −[b]×] / L, A_p = c A_u (Gehäuseteil) oder [1, −[b]×] − c A_u (Stangenteil), a0 die Beschleunigung
des Teils bei ξ' = 0. Ein `leg.platform_share` außerhalb von 0 bis 1 wird abgelehnt. Die Drehung jedes Teils um die eigene
Achse des Beins ist zwischen den beiden Gelenken frei, und nichts regt sie an. Die
Zwangskräfte an den Basisgelenken (längs e_i) leisten längs der zulässigen Bewegungen der Plattform keine Arbeit, das
Projizieren der Newton-Euler-Gleichungen mit Aᵀ entfernt sie also; in Ruhe ist f = Aᵀ g. Waagerecht mit mittiger Last trägt
jedes Bein m g / (3 u_z); um c außermittig sind die senkrechten Anteile m g (1/3 + 2 c · â_i / (3 rp)).

**Signale**: die der Spindeln je Bein; `leg.<i>.from_middle` (q_i − Hub/2), `leg.<i>.swing` (atan2(u_i · r̂_i, u_iz), der
Winkel des Drehgelenks gegen die Normale der Basis), `leg.<i>.cone` (acos(u_i · R e_z)); `platform.condition` (von diag(1,
rp, rp) K⁻¹, die K teilt), `platform.x`, `platform.y`, `platform.turn` (p_x, p_y, g) und `platform.pose_error`, der
größte Abstand eines Punkts des Gelenkkreises vom Ort der reinen Neigung, sqrt(|d|² + c² + 2 c |(R0ᵀ d)_xy|), d = (p_x,
p_y, 0), c = 2 rp |sin(g/2)|. **Prüfurteile**: `tripod-leg-force`, `tripod-leg-stroke`, `tripod-revolute-angle`,
`tripod-cone-angle` je Bein und `tripod-parasitic` (mit `ratings.parasitic_tolerance_m`). **Ablehnungen**:
`error-tripod-revolute-angle`, `error-tripod-cone-angle`, `error-tripod-singularity` und das
`error-joint-beyond-stop` der Gelenkmaschine. **Grund**: `frame_momentum` wie oben mit dem Drall der Rotoren längs u_i (gegen u_i, wenn das Bein länger wird), für `base::mount`.

Das Kreiselmoment h u' der Rotoren braucht kein Glied: Ein Bein schwenkt in seiner Ebene, u' und das Moment liegen also
rechtwinklig zur Achse e_i des Schwenkzapfens, die dessen Lager aufnimmt (an die Plattform weitergegeben wäre es eine Kraft
längs e_i, eine Zwangskraft, mit A^T davon gleich 0: `the_rotors_turning_with_their_legs_do_not_push_the_platform`); es steht im Impuls des Gestells.
Nicht modelliert: die Flächen der Stangen gegen Plattform und Basis (keine Platten oder Gehäuse in der Konfiguration; die
Prüfurteile für Drehgelenk- und Kegelwinkel begrenzen die Schräglage der Beine), Reibung und Spiel in den Dreh- und
Kugelgelenken, die Elastizität der Gelenke und der Plattform (die Spindeln der Beine sind die einzigen Federn).

## Wafer-Handler

Quelle: [`machine-wafer-handler/src/lib.rs`](../../crates/machine-wafer-handler/src/lib.rs). Der R-θ-Z-Arm der Halbleiter- und Flachbildschirm-Handhabung: Eine Säule hebt (z, Motor 3, ein Kugelgewindetrieb hinter einer Kupplung) und dreht (θ, Motor 1) einen Arm aus zwei Gliedern gleicher Länge L in der waagerechten Ebene. Motor 2 fährt auf der Säule mit und dreht den Oberarm; ein Band im Oberarm von einer an der Säule festen Scheibe (Radius 2 r₁) zu einer am Unterarm (r₁) dreht den Unterarm gegen den Oberarm mit 2:1, ein Band im Unterarm von einer am Oberarm festen Scheibe (r₂ / 2) zu einer am Effektor (r₂) dreht den Effektor gegen den Unterarm mit 1:2. Ein Motor führt das Handgelenk längs der radialen Linie, und der Effektor zeigt weiter nach außen. Die Werkzeuglage ist (r, θ, z): r der Abstand der Wafermitte von der Achse der Säule längs des Effektors, θ die Richtung des Effektors, z der Hub.

```text
Koordinaten  q = [θ, φ, β, γ]: θ die Säule, φ der Oberarm ab der radialen Linie, β und γ die Dehnung der Bänder (0, wenn starr)
Winkel       a₁ = θ + φ,  a₂ = θ − φ + β,  a₃ = θ + γ                    Oberarm, Unterarm, Effektor
Wafer        C = L u(a₁) + L u(a₂) + e u(a₃) = (2 L cos φ + e) u(θ)       β = γ = 0; e die Länge des Effektors bis zur Wafermitte
Reichweite   r = 2 L cos φ + e,  dr/dφ = −2 L sin φ,  Kondition 1 / sin φ  (1 mit dem Handgelenk über der Säule, ∞ voll ausgestreckt)
invers       φ = acos((r − e) / 2 L),  Motoren i₁ θ, i₂ φ, i₃ z
Dynamik      M(q) q̈ + h(q, q̇) = Q,  M = J_c e₀e₀ᵀ + Σ m J_vᵀ J_v + I a_k a_kᵀ,  h = Σ m J_vᵀ (J̇_v q̇)
             J_v = Σ über die Abschnitte bis zum Schwerpunkt eines Körpers l n(a_j) a_jᵀ,  J̇_v q̇ = −Σ l (a_j · q̇)² u(a_j)
Bänder       s₁ = −r₁ β,  s₂ = r₂ (β / 2 − γ);  Spannungen der Trume T₀ ± k s + c ṡ (0, sobald ein Trum schlaff ist)
             Q_β = r₁ ΔT₁ − r₂ ΔT₂ / 2,  Q_γ = r₂ ΔT₂;  gespeichert ∫ T über beide Trume: k s², solange beide straff sind
```

Die Körper sind der Oberarm, der Unterarm, der Effektor und der Wafer, solange er gehalten wird (jeder mit seiner Masse, seiner Trägheit um seinen Schwerpunkt und seinem Schwerpunkt auf der Linie seines Glieds, `[mass]`), und die Trägheit J_c der Säule (`mass.column_inertia_kgm2`: der Kopf der Säule, Motor 2, die Schulterscheibe) auf θ. h enthält die Kopplung der beiden Motoren: Das Drehen mit θ̇ zieht den Arm nach außen, h_φ = −½ ∂M_θθ/∂φ θ̇² (M_θφ ist in jeder Lage gleich, in Ruhe also kein weiteres Glied), was Motor 2 hält; das Ausfahren während einer Drehung gibt dem Wafer die Coriolis-Beschleunigung 2 ṙ θ̇ quer zu seiner Linie, die Motor 1 aufnimmt. M_θθ wächst mit r² (das m r² des Wafers, das m (2 L cos φ + c₃)² des Effektors); M_φφ, längs r gesehen, M_φφ / (dr/dφ)², wächst zur vollen Streckung hin unbegrenzt. Die Schwerkraft wirkt längs −z auf die Lager der Gelenke: Die Motoren der Ebene halten in Ruhe nichts, der Z-Motor alles, was er hebt (Säule, Motoren 1 und 2, Glieder, Effektor und Wafer: m g Steigung / 2π).

Die Motoren 1 und 2 treiben θ und φ über `RotaryJoint`s (`[joint]`, und `[joint.2]` darüber für die Anschläge des Oberarms), elastisch mit `effects.joint_elasticity` (Rotor und Glied zwei Körper an der Feder des Getriebes) oder starr (der Rotor bei i q, seine Trägheit i² J_rotor auf der Diagonale von M), mit Reibung, Wirkungsgrad, Bremse und Welligkeit wie an jedem Gelenk. Mit `effects.band_elasticity` sind β und γ Zustände auf den Federn der Bänder (`[elbow_band]`, `[wrist_band]`: der Radius der fernen Scheibe, Steifigkeit und Dämpfung eines Trums, die Vorspannung); ausgeschaltet sind die Bänder starr, und der Arm hat nur θ und φ. Der Hub ist ein `RotaryJoint` auf dem gemeinsamen `BallScrew` (`[slide]`, `[screw]`, die Kupplung `[gearbox.3]` des Motors 3), elastisch oder starr nach demselben `effects.joint_elasticity`: elastisch ist die Reihe aus der Steifigkeit der Kupplung und der der Spindel, K = 1 / (1/K_coupling + 1/K_screw) in N/m, eine Feder zwischen dem Rotor (J_rotor, ein eigener Körper) und der Säule (m, was er hebt): m z̈ = F_gear + Anschläge und Reibung + Gewicht, J_rotor ω̇ = τ_motor − τ_gear. Die Steifigkeit der Spindel wird an ihrer weichsten Stelle im Hub genommen (`BallScrew::softest_position`, die Mutter am fernen Ende) oder mit `effects.screw_stiffness_with_position` an der Stelle der Mutter ([Steifigkeit der Spindel über den Hub](#steifigkeit-der-spindel-über-den-hub)); eine `screw.length_m` kürzer als der Hub wird abgelehnt. Zustände: θ, φ (β, γ) und ihre Raten; mit elastischen Getrieben Winkel und Drehzahlen der beiden Rotoren; die beiden Bremsen; dann z, ż und die Z-Bremse, und mit elastischen Getrieben Winkel und Drehzahl des Z-Rotors.

**Signale**: `arm.1.angle` (θ), `arm.2.angle` (φ), `gearbox.1.output_torque`, `gearbox.2.output_torque`, `kinematics.condition`, `effector.direction_error` (der Winkel a₃ des Effektors abzüglich des Polarwinkels der Wafermitte: seine Drehung aus der radialen Linie durch seinen Wafer, aus der Dehnung der Bänder; 0 mit starren Bändern), `effector.direction_error_at_station` (dasselbe, solange der Zyklus verweilt, sonst 0), `wafer.acceleration` (die Beschleunigung des Wafers in der Ebene aus den Beschleunigungen des Arms, als die Beschleunigung in der Ebene, die denselben Anteil des Halts in Ruhe verlangt: |a_xy| (g + F/m) / (g + a_z + F/m) auf Auflagen und Vakuum, |a_xy| am Kantengreifer), `band.elbow.pretension_share` und `band.wrist.pretension_share` (k s / T₀ eines Trums aus der Dehnung; mit starren Bändern ΔT / 2T₀ aus den Kräften G = M q̈ + h, die das starre Modell auf β und γ verlangt: ΔT₂ = G_γ / r₂, ΔT₁ = (G_β + G_γ / 2) / r₁), `joint.z.force` und die der Spindel; in den Effektansichten die Momentenanteile, Verluste (`power.band_elbow`, `power.band_wrist`: die Dämpfer der Trume) und Energien.

**Prüfurteile** über die gemeinsamen und die der Spindel hinaus: `wafer-slip` (das höchste `wafer.acceleration` gegen den Halt in Ruhe durch `ratings.wafer_slip_safety_factor`: μ g auf Reibauflagen, μ (g + A p / m) auf Vakuumauflagen, `wafer.edge_grip_acceleration_m_s2` am Kantengreifer; `[wafer]`), `effector-direction` (`effector.direction_error_at_station` gegen `ratings.direction_tolerance_rad`), `elbow-band-slack` und `wrist-band-slack` (die Schwankung der Spannung gegen den Anteil `ratings.band_max_pretension_share` der Vorspannung). Die Einschwingurteile gelten r und z (`settling`) und θ (`settling-angle`) der Wafermitte. Das Prüfurteil `gripper-hold` aus `gripper.rs` beurteilt einen Sauger über seinem Teil, den die Schwerkraft abzieht; ein Wafer liegt auf seinen Auflagen, auf die ihn die Schwerkraft drückt, der Halt gehört also der Maschine selbst (sie nimmt `gripper::gravity` und die Masse des Wafers aus `mass.payload_kg`). `rigid_checks` gibt dem zeitoptimalen Plan die Zeilen der Spindel und die Schwankungen der Bänder (linear in der Beschleunigung); `wafer-slip` ist keine Zeile davon: Die Beschleunigung des Wafers ist die Länge eines Vektors, und die Zeilen des Plans sind linear in der Beschleunigung und im Quadrat der Geschwindigkeit längs der Bahn. Der mitgelieferte Zyklus ist innerhalb von Achsgrenzen getaktet, die für den Halt bemessen sind, und `sim-cli optimise` beurteilt ihn mit jedem Prüfurteil.

**Eigenformen**: bei gehaltenen Motoren die verallgemeinerten Eigenwerte von K und M über die beweglichen Koordinaten (Cholesky, Jacobi-Rotationen): das K = [[K₁ + K₂/4, −K₂/2], [−K₂/2, K₂]] der Bänder auf β, γ (K = 2 k r²), die Steifigkeit der Getriebe auf θ und φ, wenn sie elastisch sind; und die Säule an ihrer Spindel, sqrt(K / m) / 2π bei gehaltenem Z-Rotor. Im Auslieferungszustand (`sim-cli modes wafer-handler`): 16,3, 41,0, 66,3, 144,2 Hz bei r = 0,114 m, 15,4, 31,2, 82,9, 133,3 Hz bei r = 0,743 m, und die 315,2 Hz der Säule bei jedem r (beim Hub der Startlage; sie folgt mit `effects.screw_stiffness_with_position`, im Auslieferungszustand an, der Mutter; 259,4 Hz mit der Steifigkeit des fernen Endes).

**Abkürzungen**: Der Rotor des Motors 2 zählt mit seiner Drehzahl gegen die Säule (seine eigene Drehung mit der Säule, J_rotor θ̈, 1,1e-3 N m bei den 36 rad/s² der Drehung, ist weggelassen); die Verdrehung in der Anpassung (`Machine::twist_at`, `identify::fit_joints`) nimmt die Feder der Getriebe unter dem Moment des Motors, die des Hubs, wo seine Mutter ist (`Machine::twist`: das ferne Ende der Spindel; der Strang des Planers, `Machine::trains`, nimmt die der Lage, je Motor die anderen Gelenke gehalten und die Bänder starr; die Dynamik und die Eigenformen folgen der Mutter mit `effects.screw_stiffness_with_position`, in der mitgelieferten Konfiguration an: Die Säule schwingt mit der Mutter 0,1 m vom Lager mit 305 Hz gegen 259 Hz am fernen Ende); der Wafer ist fest am Effektor (sein Rutschen wird beurteilt, nicht simuliert); die Schwerpunkte der Glieder liegen auf ihren Linien; die eigene Masse der Bänder steckt in der der Glieder.

## Kniehebelpresse

Quelle: [`toggle.rs`](../../crates/machine-crank-cam/src/toggle.rs); der Mechanismus unter
[Mechanismen](mechanismen.md#kurbel--und-kurvenmechanismen-machine-crank-cam). Ein motorgetriebenes Gelenk (`chain::JointMachine`,
wie jede Maschine der Crate): Der Kurbelwinkel q ab dem Totpunkt der Glieder ist das Gelenk und die Werkzeugachse, Motor,
Getriebe (Verdrehung und Spiel im elastischen Modell), Antrieb und Prüfungen sind also die gemeinsamen, und die
Reibungsvorsteuerung (`steady_friction`), Reibung und Prüfungen des zeitoptimalen Plans (`rigid_friction`,
`rigid_checks`) und die Zweimassenform (`resonance_hz`, `modes`) kommen aus der Gelenkmaschine. Keine Konditionszahl: Das Werkzeug ist das Gelenk.

**Kinematik.** Oberer Drehpunkt O im Ursprung, x quer, z nach oben. Zapfen P(q) = C + r (cos t, sin t), t = t0 + q; Knie
K = (a sin φ, −a cos φ) mit φ = atan2(P_z, P_x) − acos((a² + |P|² − c²) / (2 a |P|)) + π/2 (der Zweig unter O-P);
Stößel x = a cos φ + √(b² − a² sin² φ) unter O. Raten aus |K − P| = c: φ' = D·P_q / D·K_φ,
φ'' = −(E·E + D·(K_φφ φ'² − P_qq)) / D·K_φ, D = K − P, E = K_φ φ' − P_q; x' = x_φ φ', x'' = x_φφ φ'² + x_φ φ''. Der
Aufbau lehnt eine Geometrie ab, deren Viergelenk sich über den Bereich des Gelenks nicht schließt oder seinem eigenen
Totpunkt nahe kommt (|φ'| ≥ 50). Die inverse Kinematik aus dem Abstand d des Stößels über dem unteren Totpunkt:
cos φ = (a² + x² − b²) / (2 a x), φ = ±acos (vor, nach dem Totpunkt), dann die Kurbel auf dem Kreis vom Radius c um K, in
der Einbaulage, die sie bei gestreckten Gliedern nach t0 legt.

**Dynamik.** Zusammengefasste Massen: das kurbelseitige Ende der Stange m_pin bei P, das obere Glied ein gleichmäßiger
Stab (J = m_up a² / 3 um O, erstes Moment bei a / 2), das Knie m_knee (das andere Ende der Stange und der Anteil
`toggle.lower_link_knee_share` des unteren Glieds), der Stößel m_x (Stößel, Werkzeug, der Rest des unteren Glieds).
M(q) = J_crank + m_pin r² + (m_up / 3 + m_knee) a² φ'² + m_x x'²,
h = ((m_up / 3 + m_knee) a² φ' φ'' + m_x x' x'') q'² + g (m_pin r cos t + (m_knee + m_up / 2) a sin φ φ' − m_x x').
`frame_momentum` gibt dieselben Körper (Zapfen, Knie, Schwerpunkt des Stabs und seine Drehung um −y, Stößel, Kurbel,
Rotor) und die Presskraft auf den Stößel an, die Maschine steht also auf dem nachgiebigen Grund wie die anderen der Crate.

**Prozesskraft und Gestell.** d = a + b − x. Ohne `effects.frame_stretch` ist F = table(d); damit ist das Gestell
(Steifigkeit k) eine masselose Feder in Reihe und F die Wurzel von F = table(d + F / k): auf dem Abschnitt i der Tabelle
(ab d_i, F_i, Steigung s_i) F = (F_i + s_i (d − d_i)) / (1 − s_i / k), auf dem ersten Abschnitt, in den d + F / k fällt.
Die Kraft wirkt, solange der Stößel abwärts fährt oder steht, mal clamp(1 + v / v_s, 0, 1) mit v = x' q', der
Geschwindigkeit des Stößels abwärts, und v_s = `process.smoothing_m_s`: Ein Verweilen hält sie, und sie ist weg, sobald der Stößel mit v_s steigt (das Teil federt zurück). Ihr Moment
an der Kurbel −F x' (`process_torque`, außerhalb der Vorsteuerung); die Dehnung F / k des Gestells ist das Signal
`frame.deflection`, und die Höhe des Stößels über dem unteren Totpunkt `ram.height` = d + F / k; `ram.speed` und `ram.acceleration` sind ihre erste und zweite Ableitung, die der Dehnung eingeschlossen (mit Differenzen von F / k über Winkel und Drehzahl der Kurbel; wo die Kraft beim Steigen des Stößels ausgeblendet wird, folgt die Dehnung auch der Drehzahl der Kurbel, die Beschleunigung des Stößels nimmt also den Ruck der Kurbel, s_w q⃛, den die Maschine mit einer Prozesskraft und eingeschaltetem Gestell liest, `reads_jerk`). Die Energie, die das Gestell
auf dem Weg nach unten aufnimmt, geht verloren, wenn die Kraft auf dem Weg nach oben verschwindet (kein Rückfedern in den Antrieb).

**Lasten.** Stößel längs z: C_b w / b = m_x (ẍ − g) + F, w = x − a cos φ, C_b die Druckkraft im unteren Glied. Oberes
Glied um O: quer dazu am Knie T = (−m_up g a sin φ / 2 − J φ̈) / a. Knie: m_knee K̈ = C_a u_a + T n_a − C_b u_b + C_rod u_rod +
m_knee g, u_a = K / a, n_a = K_φ / a, u_b = (R − K) / b, u_rod = (K − P) / c, nach C_a und C_rod aufgelöst. Die Glieder
und die Stange sind Pendelstützen, ihre Bolzen tragen also dasselbe. Presskraft bei q: min(F_rated, τ_max / |x'|),
τ_max = Spitzenmoment · Übersetzung · Wirkungsgrad, höchstens das Maximalmoment des Getriebes.

**Form mit Spindel** (`toggle-press-screw`, `Knee::Screw`). Das Gelenk ist der Weg q der Mutter (m); das Schwenklager T = (e, −a)
steht still, und die Mutter ist l = e − q_d + q von ihm weg, aus |K − T| = l(q) folgt also mit D = K − T
φ' = l / D·K_φ und φ'' = −(φ'² K_φ·K_φ + D·K_φφ φ'² − 1) / D·K_φ (am Totpunkt
φ' = −1/a, x'' = −(1/a + 1/b)). Das Gehäuse mit Motor und Spindel schwenkt um α = atan2(D_z, D_x):
α' = (D × K') / l², α'' = (D × K'') / l² − 2 α' / l. M(q) = J_s α'² + (m_up / 3 + m_knee) a² φ'² + m_x x'²,
h = (J_s α' α'' + (m_up / 3 + m_knee) a² φ' φ'' + m_x x' x'') q'² + g (m_s l_s cos α α' + (m_knee + m_up / 2) a sin φ φ'
− m_x x'), J_s, m_s, l_s = `toggle.screw_swing_inertia_kgm2`, `_mass_kg`, `_centre_m`, m_knee mit der Mutter
(`toggle.nut_mass_kg`). Das Gleichgewicht am Knie bekommt −S n dazu, S = (J_s α̈ + m_s g l_s cos α) / l die Querkraft, die das
Gehäuse trägt, n quer zur Spindel; ihr Schub `screw.1.thrust` wird aus den Kräften aufgelöst und ist gleich der Gelenkkraft aus
der Arbeit, M q̈ + h + F x'. Die Spindel ist die der [Spindelachse](#achsen-des-gelenkbaukastens-spindel-zahnstange-linearmotor-rundtisch) hinter der Kupplung: i = 2π / Steigung rad/m, Trägheit auf der
Rotorseite, Längsfeder mit `effects.screw_stiffness_with_position`, der Vorspannungswiderstand in der Coulomb-Reibung des Gelenks, Prüfungen
`screw-*`. Kraftvermögen: τ_max i η_s, höchstens C0a / f_s und die Knicklast durch ihre Sicherheit, an der Stelle von τ_max der Kurbel. Der
Drall des Rotors wirkt längs der Spindel auf das Gestell, gegen die Fahrt der Mutter.

**Grenzen.** Glieder, Bolzen und Kurbel sind starr (nur Getriebe oder Spindel und Gestell geben nach); die Dehnung des
Gestells ist quasistatisch (keine Eigenform des Gestells); das Rückfedern des Teils ist ein Ausblenden über eine Geschwindigkeit, keine
Steifigkeit; die Querkraft S auf die Mutter (rund 20 N im Auslieferungszustand) ist in den Kräften, aber nicht in der Lebensdauer der Mutter, und Knicken und
kritische Drehzahl werden mit dem freien Ende beurteilt, das die Lagerung nennt, nicht mit der Mutter als Stütze (die sichere Seite).

## Arm auf einer Fahrachse

Quelle: [`machine-joint-kit/src/arm.rs`](../../crates/machine-joint-kit/src/arm.rs) (`Arm::guide_load`, die Zahnstange in `build`), die Werkzeugachse in [`tool.rs`](../../crates/machine-joint-kit/src/tool.rs); die Maschine `arm-on-track`, [`urdf/arm-on-track.urdf`](../../crates/machine-joint-kit/urdf/arm-on-track.urdf), [`config/arm-on-track.toml`](../../crates/machine-joint-kit/config/arm-on-track.toml). Der sechsachsige Arm auf einem Wagen, dessen Schubgelenk längs x in der URDF-Kette zuerst kommt: Die Fahrachse ist wie die Gelenke des Arms ein Gelenk des Newton-Euler-Modells, M(q) koppelt sie also in beiden Richtungen (das Schwingen des Arms in der Kraft der Fahrachse, die Beschleunigung der Fahrachse im Moment jedes Armgelenks), ohne dass etwas hinzukommt. Das Gelenk der Fahrachse läuft auf Ritzel und Zahnstange hinter seinem Getriebe (`[rack]`, das `transmission::RackPinion` der Zahnstangenachse als Wandler), seine Zahnkraft `rack.1.feed_force` und die Radiallast des Ritzels auf die Getriebewelle `rack.1.radial_load` = |F| √(1 + (tan 20° / cos β)²) (`RackPinion::radial_load`, wie die Zahnstangen der Maschinendateien).

**Führungswagen** (`[track]`: `block_spacing_m` l, `rail_spacing_m` w; vier Wagen bei (±l/2, ±w/2) im System des ersten Gelenks, dessen Ursprung zwischen ihnen liegt):

```text
F   = dP/dt + Σ_k m_k g ẑ                    die Kraft der Basis auf die Kette (P ihr Impuls; Nutzlast beim letzten Körper)
M_O = dH_O/dt + Σ_k c_k × m_k g ẑ            ihr Moment um den Ursprung der Basis (H_O der Drehimpuls darum)
M   = M_O − o × F,   (F, M) in das System des Wagens (o, R dessen Ursprung und Drehung)
F_y += s F_sep,  M_z += s λ F_x               s = `rack_side` (±1), λ = `rack_lever_m`, F_sep die Trennkraft des schrägverzahnten Ritzels
R_i = F_z/4 + s_y M_x/(2w) − s_x M_y/(2l)     auf die Schiene, Wagen bei (s_x l/2, s_y w/2)
T_i = F_y/4 + s_x M_z/(2l)                    quer dazu
P_i = |R_i| + |T_i|,   axis.j1.guide_load = 4 max_i P_i
```

dP/dt und dH/dt mit zentralen Differenzen über ±1 µs längs q̇ und q̈ (wie die Lasten der Biegung der Glieder); F_x gehört der Zahnstange. Die Rotoren der Motoren gehören zu dem, was der Wagen trägt: Jeder dreht mit seiner Übersetzung mal der Geschwindigkeit seines Gelenks um dessen Achse, sein Drehimpuls J i q̇ längs dieser Achse steht in H_O, dH_O/dt enthält also das Kreiselmoment (die Achse dreht mit ihrem Körper) und die Rückwirkung der eigenen Beschleunigung des Rotors. Die Zahnstange auf der Seite s am Hebel λ: Die Trennkraft F_x tan α / cos β des schrägverzahnten Ritzels schiebt den Wagen von der Zahnstange weg, das F_y der Wagen ist also das der Kette plus s davon, und der Schub der Zahnstange bei y = s λ dreht den Wagen mit −s λ F_x um z, was die Führungswagen tragen. Viermal der am stärksten belastete Führungswagen, weil die Prüfurteile der Führung eine Last gleichmäßig auf einen Satz von `catalog::GUIDE_CARRIAGES` = 4 verteilen und den Satz beurteilen (`guide-load` gegen `ratings.guide_max_load_n`, `guide-life` (C/P)³ 50 km über die mittlere Geschwindigkeit der Fahrachse). Abkürzungen: der Schub der Zahnstange längs x durch den Ursprung des Wagens bis auf ihren Hebel λ, die Führungswagen starr und statisch belastet; `rigid_guide_loads` wird nicht angegeben, der zeitoptimale Plan hält den Grenzwert der Führung also nicht ein.

**Werkzeugraum mit der Fahrachse** (`kinematics.tool_axes = ["j1", "x", …, "rz"]`, `tool::FIRST_JOINT`): Die Lage des ersten Gelenks ist eine eigene Werkzeugachse vor denen der Lage, ihre Zeile der Jacobi-Matrix (1, 0, …, 0) ungewichtet, also sieben Achsen für sieben Gelenke: nicht redundant, die Fahrachse gegeben und der Arm mit ihr, wo sie steht, nach den gedämpften kleinsten Quadraten oben gelöst. Eine Gerade bewegt Fahrachse und Flansch zusammen gerade.

## Wickler mit Tänzer

Quelle: [`machine-winder/src/lib.rs`](../../crates/machine-winder/src/lib.rs). Eine Bahn läuft von einer Abwickelrolle hinunter um eine
Tänzerwalze und hinauf zu einer Aufwickelrolle; beide Rollen werden von einem Servomotor über ein Getriebe der Übersetzung i
im Zentrum getrieben; der Tänzer ist eine Walze auf einem senkrechten Schlitten, den ein Pneumatikzylinder hinunterdrückt.
Die Werkzeugachse ist die Linienlage L (m), die seit der leeren Rolle auf den Aufwickler gewickelte Bahn, das ist die Bahn,
die der Abwickler seit der vollen Rolle abgegeben hat, wenn der Tänzer in der Mitte steht: Bei 0 ist der Abwickler voll und
der Aufwickler auf seinem Kern, bei der Kapazität der Rolle π (r_f² − r_c²) / h umgekehrt. Die Achse läuft über ein Stück
der Rolle (`roll.run_from_m`, `run_m`; im Auslieferungszustand die ersten 6 m). In einem Zustand ist die Linienlage das
Mittel aus denen der beiden Rollen, ½ (s_u − trim + s_r) (die Korrektur des Tänzers unten); im starren Modell der Weg der Bahn an der Tänzerwalze.

**Rollen.** Eine Rolle aus Bahn der Dicke h gewinnt h je Umdrehung, eine archimedische Spirale: r = r_c + h φ / 2π (Aufwickler,
vom Kern gewickelt), r = r_f − h φ / 2π (Abwickler, von der vollen Rolle abgegeben), und r² = r_c² + h s / π mit der Bahn s
darauf, s(φ) = φ (r_0 + r) / 2. Ihre Trägheit ist die der Bahn als dickwandiger Zylinder plus Kern und Welle,
J(r) = ½ ρ w π (r⁴ − r_c⁴) + J_core; Rotor des Motors und Getriebeeintrieb fügen i² J_m hinzu. Eine Rolle, die Bahn dort
gewinnt oder verliert, wo sich die Bahn mit ihrer Oberfläche bewegt, bekommt vom Massenstrom kein Moment, also

```text
Abwickler   (J_u + λ_u i² J_m) ω_u' = λ_u i (τ_u − τ_f) + T1 r_u        (ω_u im Sinn des Abgebens)
Aufwickler  (J_r + λ_r i² J_m) ω_r' = λ_r i (τ_r − τ_f) − T2 r_r
```

nicht d(J ω)/dt: Die kinetische Energie ½ λ v³ je Sekunde, die die Bahn von Rolle zu Rolle trägt (λ = ρ w h), wird unten mit dem
Transport der Bahn gebucht. λ_k ist der Faktor des Getriebes, η^tanh(P / 0,5 W) auf der übertragenen Leistung P
(`effects.gearbox_efficiency`, wie das Getriebe jeder Maschine; mit `effects.thermal_feedback` η und das Leerlaufmoment bei
der Temperatur des Getriebes), τ_f die Reibung der Welle, das Leerlaufmoment des Getriebes (`effects.gearbox_drag`, als
Verlust des Getriebes gebucht) und bei ausgeschalteten Antrieben die Haltebremse (`mech::HoldingBrake`, je Motor ein
Zustand der Auslenkung). Das Moment, das jedes Getriebe weitergibt, λ i τ_in, ist das Signal `gearbox.<motor>.output_torque`.

**Bahn** (`effects.web_stretch`). Zwei freie Längen, Abwickler zum Tänzer und Tänzer zum Aufwickler, jede senkrecht, von der
Länge L_k0 + y (y der Weg des Tänzers aus der Mitte nach unten), jede mit M_k ungedehnter Bahn; T = EA (L / M − 1) + EA τ_d ε̇,
solange L > M, 0, solange schlaff (`web.slack_time` zählt die Sekunden). Die Bahn trägt ihre Dehnung mit: Was eine Grenze
überquert, überquert sie mit der Dehnung der Seite, von der es kommt,

```text
dM1/dt = v_u / (1 + ε_0) − v_d / (1 + ε_1),     dM2/dt = v_d / (1 + ε_1) − v_r / (1 + ε_2)
```

ε_0 = `roll.wound_tension_n` / EA die Dehnung, mit der die Abwickelrolle gewickelt wurde, v_d die Umfangsgeschwindigkeit der
Walze; rückwärts ist die Seite stromauf die andere (der Aufwickler gibt Bahn mit der Dehnung des Zugsollwerts ab). In erster
Ordnung ist das die Gleichung der freien Länge L dT2/dt = EA (v2 − v1) + v1 T1 − v2 T2 (+ EA dL/dt); die Form in M behält die
Länge der Bahn exakt. Die freien Längen ändern sich nicht mit den Radien der Rollen (die Bahn verlässt jede Rolle über eine
feste Umlenkwalze, nicht modelliert), und die eigene Masse der Bahn in den freien Längen ist weggelassen.

**Tänzer.** Die Walze dreht mit der Bahn, J_d ω_d' = R (T2 − T1) − Reibmoment; der Schlitten trägt sie, m y'' = F_cyl − k_air y + m g
− T1 − T2 − Reibung + Anschläge, m Schlitten und Walze (`mass.dancer_kg`) und ein Gewicht, das ein `payload` eines
Zyklusabschnitts daran hängt (`mass.payload_kg`). Die Kraft des Zylinders ist so eingestellt, dass sie den Zugsollwert hält,
F_cyl = 2 T_set − m g, das Gewicht des Tänzers (mit dem Gewicht daran) abgezogen, mit dem Taper T_set = T0 (1 − k (1 − r_c / r_rewind))
(`effects.tension_taper`). Ihr Potential ist −(F_cyl + m g) y + ½ k_air y²; während der Taper F_cyl ändert, bucht die Verlustzeile
`power.cylinder` = dF_cyl/dt · y die Energie, die das hineinsteckt.

**Starres Modell** (`effects.web_stretch` aus): Die Bahn dehnt sich nicht, der Tänzer steht bei y = (s_u − s_r) / 2, und die
Walze dreht mit (v_u + v_r) / 2R. Mit a_k = b_k ± k_k T_k, den Beschleunigungen der Oberflächen (b vom Antrieb, k = r² / J),
geben y'' = (a_u − a_r) / 2 und R ω_d' = (a_u + a_r) / 2 in den Bilanzen von Tänzer und Walze zwei lineare Gleichungen in T1
und T2, verlustfrei gelöst und noch einmal mit den Faktoren der Getriebe.

**Energie.** `energy.*`: die Rollen mit ihren Rotoren, der Tänzer und seine Walze; das Gewicht des Tänzers und der Zylinder;
das EA (L − M)² / 2M der freien Längen und die Anschläge. Die Verlustzeilen: jede Welle, jedes Getriebe, der Tänzer
(Schlitten und Walze), die Dämpfung der Bahn, die Anschläge, `power.web_transport` (die Bilanz aus dem, was die Zugkräfte an
den Körpern leisten, was die freien Längen speichern und was deren Dämpfung nimmt, plus die kinetische Energie, die die Bahn
von Rolle zu Rolle trägt: ½ λ (v_u³ − v_r³), und die Dehnungsenergie, die die Bahn in die freien Längen hinein- und
herausbringt, in erster Ordnung T v (ε_in − ε)) und `power.cylinder`.

**Regelung.** Beide Motoren folgen der Linienlage durch elektronisches Getriebe: `inverse` gibt den Winkel jeder Rolle beim
Radius ihrer gewickelten Länge (2 s / (r_0 + r)), der Drehzahlsollwert ist also i v / r, und der Lageregler hält die Rolle auf
der Linie. Die Momentenvorsteuerung (`feedforward_torque_moving`) ist das Moment des Bahnzugs und die Trägheitskompensation bei diesem Radius,

```text
τ = (J(r) ω' ∓ T r) / i,   ω' = (a ± h ω² / 2π) / r      (Abwickler −T r und +; Aufwickler +T r und −)
T1, T2 = T_set ∓ J_d a / (2 R²)                            (die Trägheit der Walze zwischen den freien Längen)
```

Der Lageregler des Tänzers (`dancer.position_loop`), ein PI, wie ihn der Technologieregler eines Wicklers rechnet, korrigiert
den Abwickler: trim = −(Kp y + Kp / Tn ∫ y dt), innerhalb von ± `trim_max_m_s`, in jedem Grundschritt, solange die Antriebe an
sind (`after_step`). Das Integral der Korrektur, die Bahn, die er den Abwickler über die Linie hinaus hat abgeben lassen, geht
in `inverse` in die gewickelte Länge des Abwicklers ein: Der Abwickler läuft mit der Liniengeschwindigkeit durch seinen Radius
plus der Korrektur, und sein Radius folgt der abgegebenen Bahn. Ohne den Regler lässt eine Rolle, die mit einem anderen Zug
gewickelt wurde, als die Bahn läuft, den Tänzer mit v (ε − ε_0) / 2 driften (der Verzug).

**Signale.** Die Zugkräfte der freien Längen `web.span.<k>.tension`, die höchste `web.tension_peak`, `web.slack_ratio` (der
kleinste Zug durch den der niedrigeren freien Länge), `web.tension_setpoint`, `web.slack_time`; `dancer.position`, `speed`,
`load_force`, `trim_speed`; `rewind.radius_from_speeds` (r_u ω_u / ω_r, wie ein Antrieb den Radius ausrechnet); je Rolle ihr
Radius, das Trägheitsverhältnis jetzt und bei voller Rolle und die Zahlen der Auslegung an beiden Enden der Rolle.

**Eigene Prüfurteile.** `web-tension` (höchster Zug einer freien Länge, `ratings.web_max_tension_n`), `web-slack` (der kleinste
durch den niedrigsten, höchstens 1), `dancer-travel` (`ratings.dancer_max_travel_m`), und je Motor: `inertia-ratio` (das
J / (i² J_m) der vollen Rolle, `ratings.max_inertia_ratio`), `torque-at-full-roll` und `torque-at-core` (das Moment der Formel
oben bei voller Rolle und am Kern, bei Geschwindigkeit und Beschleunigung der Linie in diesem Augenblick und dem Zug, den die
freie Länge dort hätte: dem Sollwert an diesem Ende der Rolle plus dem, was die freie Länge jetzt neben ihrem Sollwert liegt;
gegen `drive.peak_torque_nm`), `speed-at-core` (i v / r_c, `drive.max_speed_rad_s`) und `tension-torque-at-full-roll` (T r_f / i, `drive.rated_torque_nm`).
Ein Lauf nimmt Meter einer Rolle von Hunderten; diese tragen Liniengeschwindigkeit, Beschleunigung und Zug des Zyklus an beide
Enden, wo die Drehzahl am Kern und das Moment bei voller Rolle am höchsten ist. `rigid_checks` gibt sie dem zeitoptimalen Plan
(den Weg des Tänzers nicht: im starren Modell gibt es keinen).

**Eigenformen.** Der Tänzer an den freien Längen bei gehaltenen Rollen, k = EA / L1 + EA / L2 + k_air auf dem Tänzer und dem,
was er trägt; die Walze, die an den freien Längen dreht, R² (EA / L1 + EA / L2) auf J_d.

**Halte.** Ein Halt der Kategorie 2 bremst die Linie längs ihrer Bahn und behält den Bahnzug bei jedem Radius. Ein Halt der
Kategorie 1 bremst jeden Motor an seiner eigenen OFF3-Rampe, mit derselben Winkelverzögerung: Die Oberflächen werden im
Verhältnis ihrer Radien langsamer, wo sich die Radien unterscheiden, laufen die Rollen also auseinander, und die Bahn wird überlastet oder schlaff (Tests
`an_emergency_stop_along_the_line_keeps_the_web_within_its_limits`,
`a_stop_on_each_drives_own_ramp_overloads_the_web_where_the_radii_differ`). Ein Halt der Kategorie 0 nimmt das Moment weg, und die Haltebremsen übernehmen die Rollen binnen etwa 50 ms, während die Tänzerwalze weiterläuft und die Bahn ihren Zug verliert: in der Mitte der Rolle bis mindestens 0,068 N ihrer 30 N hinunter (derselbe Test; er verlangt unter 0,1 N). Was die Bahn dort vor dem Schlaffwerden bewahrt, ist das Schleppmoment der auslaufenden Rotoren aus den Eisenverlusten des Ständers (`effects.iron_loss`, im Auslieferungszustand an: 0,0057 N m je Motor bei Bemessungsdrehzahl, aus dem gedruckten Bemessungspunkt des mitgelieferten Motors; das Gesetz steht unter [Antrieb](#antrieb-und-motor)); ohne es wurde die Bahn eine Zeit lang schlaff, schlaff oder nicht ist also kein robustes Ergebnis dieses Halts. Sind die Antriebe aus, halten die Haltebremsen
die Rollen und mit ihnen den Zug; inzwischen nimmt die Korrektur auf, was der Abwickler mehr abgegeben als der Aufwickler
aufgenommen hat (den Weg des Tänzers), so dass wieder eingeschaltet jeder Motor hält, wo er steht, und der Regler des Tänzers den Tänzer
zurückbringt.

**Antriebe.** Die mitgelieferte Konfiguration hat die zwei Motor Modules eines S120-Verbands mit einem Braking Module (`drive.braking_module`),
jedes mit seinen eigenen 110 µF Zwischenkreis; mit `effects.shared_dc_link` (im Auslieferungszustand aus, wie an jeder Maschine)
teilen sich die beiden einen Kreis, und was der Abwickler bremst, nimmt der Aufwickler. An S210-Umrichtern von 66 µF schaltete der
Zwischenkreis des Abwicklers unter einem Strom von Sollwerten an der Geschwindigkeitsgrenze wegen Überspannung ab, weil die Trägheit seiner Rolle in Stufen gebremst wurde.

## Hexapod mit Drehantrieben (6-RSS)

`machine-hexapod-rotary` (id `hexapod-rotary`): sechs Kurbeln auf der Basis, jede von ihrem Motor über ein Getriebe gedreht
(`joint::RotaryJoint` in `chain::JointMachine`, wie die Arme), die Spitze jeder Kurbel über eine Stange mit einem
Kugelgelenk an beiden Enden mit der Plattform verbunden. Die Gelenke sind die Kurbelwinkel θ_i; die Werkzeuglage ist die
Mitte p der Plattform und ihr Rotationsvektor.

### Kinematik

Kurbel i dreht um die waagerechte Achse k_i = d_i × z durch B_i, d_i ihre Nullrichtung (waagerecht, in ihrer Ebene):

```text
Spitze   C_i = B_i + r (cos θ d_i + sin θ z),  t_i = dC/dθ,  t2_i = d²C/dθ²
Stange   |P_i − C_i| = L,  P_i = p + b_i,  b_i = R a_i,  u_i = (P_i − C_i) / L
invers   e = P_i − B_i:  a cos θ + b sin θ = c,  a = e · d_i,  b = e_z,  c = (|e|² + r² − L²) / 2r
         θ = atan2(b, a) ∓ acos(c / √(a² + b²))   ("out" −, "in" +; abgelehnt, wo |c| > √(a² + b²))
Raten    A ξ = diag(m) θ',  A Zeile i = (u_i, b_i × u_i),  m_i = u_i · t_i  (der Momentenhebel),  ξ = K θ',  K = A⁻¹ diag(m)
         A ξ' = diag(m) θ'' + s,  s_i = u_i · t2_i θ_i'² − |v + w × b_i − t_i θ_i'|² / L − u_i · (w × (w × b_i))
direkt   Newton auf dem Geschwindigkeitswinder ab der Mitte des Werkzeugquaders: ξ = A⁻¹ (L − |P_i − C_i|), p += v, R = exp(w) R
```

Der Momentenhebel ist m_i = e · t_i / L = r √(a² + b²) sin δ / L, δ der acos der geschlossenen Form: null an den Totpunkten
δ = 0 und π, wo die Stange in der Ebene aus der Kurbel und ihrer Achse liegt. `condition` ist die Konditionszahl von
diag(m)⁻¹ A mit den Drehspalten durch den Plattformradius.

### Dynamik

Durch virtuelle Arbeit in θ (M θ'' + h = τ an den Kurbeln):

- die Plattform mit der Nutzlast, ein starrer Körper: Masse m, erstes Moment S = R s und Trägheit I = R I_p R^T um p, s und
  I_p aus den Schwerpunkten beider Körper (`mass.platform_cg_m`, `payload_cg_m`) und ihren Trägheiten; M_ξ = [m 1, −[S]×; [S]×,
  I], c = (w × (w × S), w × I w), G = (m g, S × g): M += K^T M_ξ K, h += K^T (M_ξ A⁻¹ s + c − G);
- jede Stange ein gleichmäßiger schlanker Stab als drei Punkte, m/6 bei C_i und bei P_i und 2m/3 in der Mitte (exakt in
  Masse, Schwerpunkt und Querträgheit; die Drehung um die eigene Achse, zwischen zwei Kugelgelenken frei, ist weggelassen),
  jeder mit seiner Jacobi-Matrix P in θ und seiner Beschleunigung a0 bei θ'' = 0: M += m P^T P, h += m P^T (a0 − g);
- jede Kurbel ihre Trägheit um ihre Achse und ihr Gewicht bei `crank.cg_m`: h_i += m_c g r_cg cos θ_i.

Die Kräfte der Stangen (Signal `rod.<i>.force`, Druck positiv): A^T f = W, W die für den Körper nötige Dyname plus das
obere Sechstel und die halbe Mitte jeder Stange bei P_i; der Test `the_virtual_work_agrees_with_the_forces_along_the_rods`
prüft, dass das Moment jeder Kurbel aus M und h gleich ihrer eigenen Newton-Euler-Bilanz mit f_i m_i ist (auf 1e-9).

### Signale und Prüfurteile

Je Bein `crank.<i>.dead_centre_angle` (acos(|m_i| / r), 90° am Totpunkt), `rod.<i>.force`, `rod.<i>.compression`
(ihr positiver Teil), `crank.<i>.ball_joint_angle` (asin |u_i · k_i|) und `platform.<i>.ball_joint_angle` (acos(u_i ·
R z)); `kinematics.condition`. Die Prüfurteile `crank-dead-centre`, `rod-buckling` (π² E I / L² des Rohrs durch
`ratings.rod_buckling_safety_factor`), `crank-ball-joint` und `platform-ball-joint` beurteilen ihre Spitzen; das
Abtriebsmoment der Getriebe (`gearbox.<i>.output_torque`) beurteilen die gemeinsamen Prüfurteile für Getriebe.

## Delta H4 mit vier Armen

Quelle: [`machine-delta-h4/src/lib.rs`](../../crates/machine-delta-h4/src/lib.rs) (id `delta-h4`); die Platte und ihr
Verstärker unter [Mechanismen](mechanismen.md#zweiteilige-plattform-mit-zahnstangen-übersetzung-delta-h4). Vier Arme bei 90°,
die Arme 1 und 2 tragen den Plattenteil A, die Arme 3 und 4 den Teil B. Die Teile gleiten längs d = (1, −1, 0)/√2 um je den
halben Schub h gegeneinander, A bei p − h d und B bei p + h d; ein Ritzel zwischen Zahnstangen an den Teilen dreht über eine
Zahnradstufe das Werkzeug, c = κ h, κ = i_p / r_p. Das Werkzeug ist (x, y, z, c).

```text
Kinematik   je Bein die des D3 bei q_k = p + σ_k h d (σ = −1 an A, +1 an B);  J_x Zeile k = (u_k, σ_k u_k · d)
Dynamik     M(θ) θ̈ = τ_gear + Q_g − v + τ_joint      jeder Körper ein Punkt mit seiner Jacobi-Matrix P in θ: m Pᵀ P, m Pᵀ a0, −m g P_z
            die Teile je m_part + 2 (1 − s) m_fb (P = J_p ∓ d J_h), Träger und Nutzlast bei p, das Werkzeug I_t κ² ḣ² / 2
```

Mit `effects.forearm_inertia` sind die Unterarme Stäbe wie beim D3 (ein Sechstel an jedem Ende, zwei Drittel in der Mitte,
und ihre Eigendrehung). Zusammengefasst (aus) gilt die Aufteilung s nur der Trägheit, wie beim D3: Das Gewicht eines Stabs
wirkt in seiner Mitte, es nimmt also (s − ½) m_fb jedes Paars vom Ellbogen an sein plattenseitiges Ende (in Q_g und im
Potential), und der Gestellimpuls nimmt die Unterarme als Stäbe (ein Sechstel an jedem Ende, zwei Drittel in der Mitte); die
kinetische Energie bleibt die der Aufteilung. Bis zum 21. November hatte der zusammengefasste H4 Gewicht und Impuls beide an
der Aufteilung, 2/3 am Ellbogen (Test
`the_holding_torque_at_the_centre_is_a_quarter_of_the_plates_weight_and_the_arms_own`: −18,58980 N m an jedem Getriebe
in der Mitte 850 mm tief, vorher −18,60312; `the_forearms_weight_is_at_their_middles`: V + g · c längs des Standardzyklus
auf 1e-6 J). `effects.amplifier_compliance`: Das Werkzeug ist ein eigener Körper an der Feder des Verstärkers, τ_a = k (κ h − φ) +
c (κ ḣ − φ̇), I_t φ̈ = τ_a, die Arme spüren −κ J_hᵀ τ_a; mit `effects.amplifier_backlash` eine Totzone darin.

**Biegung der Arme** (`effects.arm_bending`, im Auslieferungszustand aus): Jeder Oberarm biegt sich wie die des
[D3](#delta-picker-d3) mit `link_elasticity`, in seiner Ebene auf k_b = 3 E I / L_a mit einem Dämpfer und daraus heraus auf
k_l = 3 E I / L_a³ mit einem Dämpfer, E I aus den Maßen des Armrohrs selbst (`[upper_arm]` `tube_outer_diameter_m` D, `tube_wall_m` s, `youngs_modulus_pa`;
I = π (D⁴ − (D − 2s)⁴) / 64). Das Rohr bleibt bei der Wurzel mit θ; der Ellbogenblock, der Anteil der Unterarme und alles
dahinter bewegen sich mit dem Winkel e = θ + δ des Ellbogens und den Versätzen y längs der Achsen a_k der Ellbogen:

```text
|q_k − c_k − y_k a_k|² = L_b²,   J_x ẋ = J_q ė + J_y ẏ,   J_y = diag(u_k · a_k)
M_d (ë, ÿ) = Q_d − v_d − (k_b δ + c_b δ̇, k_l y + c_l ẏ) − κ P_hᵀ τ_a            (8 Koordinaten hinter den Rohren)
I_arm θ̈ = τ_gear + g m_arm l_cg cos θ + k_b δ + c_b δ̇
```

Die Energie (k_b δ² + k_l y²)/2 der Federn ist elastische Energie, die Leistung der Dämpfer der Verlust `arm_bending`. Mit
`effects.arm_tube_inertia` dazu nimmt das Rohr seinen Anteil der Biegung in der statischen Form des Kragarms, mit der
Kopplung B und der Verdrillung des Ellbogenblocks, genau wie beim [D3](#delta-picker-d3) (`joint_load_at`, `bend_rates`).

Die Eigenformen (`Machine::modes`): die Arme an ihren Getrieben, Biegefedern und seitlichen Federn bei gehaltenen Motoren, wie
beim D3, dazu die des Verstärkers; `modes_small_amplitude` mit der Steifigkeit der Hysterese für die Arme. Die Eigendrehung
der Stäbe steht im Impuls des Gestells.

## Fünfgelenk in der waagerechten Ebene (Parallel-SCARA)

Quelle: [`machine-parallel-scara/src/lib.rs`](../../crates/machine-parallel-scara/src/lib.rs) (id `parallel-scara`). Das
Fünfgelenk des [D2](#delta-picker-d2), flach in die x-y-Ebene gelegt: zwei Arme um senkrechte Achsen, jeder mit einem
Unterarmpaar zu einer Platte, die ihre Orientierung behält; dieselbe Kinematik mit y für z, die direkte Lösung ist der von den
Schultern weiter entfernte Punkt. Wahlweise an der Platte: ein Z-Hub auf einem Kugelgewindetrieb (`[z_axis]`, Motor 3) und
die Drehung des Werkzeugs (`[tool_turn]`, Motor 4); Werkzeug (x, y[, z][, c]).

```text
M(θ) θ̈ = τ_gear − m_nt Jᵀ J_x⁻¹ w + τ_joint,   M = I_b 1 + m_nt JᵀJ,   I_b = I_arm + L_a² (m_elbow + s m_fb)
m_nt = Platte + Nutzlast + 2 (1 − s) m_fb + was die Platte trägt (Z- und C-Einheit, Schlitten)
```

Mit `effects.forearm_inertia` (im Auslieferungszustand ein) ist jedes Paar der schlanke Stab, der es ist, T = m_fb (v_e² + v_e·v_p + v_p²) / 6
mit den Geschwindigkeiten seines Endes am Ellbogen und an der Platte: s und 1 − s sind beide 1/3, und mit den c_i′ der Ellbogen als Spalten von E
bringt die Kopplung der Enden m_fb/6 (EᵀJ + JᵀE) zu M und m_fb/6 (EᵀJ̇θ̇ + Jᵀ Σ c_i″θ̇_i²) zum Glied der Geschwindigkeit.

Die Schwerkraft wirkt längs −z auf die Lager der Gelenke und gibt den Armen kein Moment; der Hub hebt seinen Schlitten, m_z q̈ = F −
m_z g, die Drehung dreht das Werkzeug, J_c c̈ = T, beide spüren die Motoren der Ebene nur über ihre Massen in m_nt. Mit
`effects.joint_elasticity` sind Hub und Drehung elastisch wie die Gelenke der Arme: der Rotor ein eigener Körper und die
Feder des Getriebes zwischen Rotor und Schlitten (beim Hub die Reihe aus der Steifigkeit der Spindel und der Kupplung, N/m) oder
Werkzeug. Das erste Moment des Arms ist m c aus `mass.upper_arm_kg` und `upper_arm_cg_m`.

**Eigenformen** (mit elastischen Getrieben): die zwei der Ebene, die Arme auf K = diag(k_1, k_2) gegen die Massenmatrix der
Last in der Lage, det M λ² − (k_1 M_22 + k_2 M_11) λ + k_1 k_2 = 0, Dämpfung vᵀCv / (2 ω vᵀMv); der Schlitten des Hubs und das
Werkzeug an ihren Getrieben bei gehaltenen Rotoren, √(K / m) / 2π, Dämpfung c / (2 √(K m)); die niedrigste zuerst. `resonance_hz`
ist die niedrigste der Ebene (wofür ein Shaper auf der Bahn da ist). Im Auslieferungszustand bei x = −0,04 m auf der Linie der Startlage: 46,58 und 48,75 Hz in der Ebene, 142,24 Hz
und 441,59 Hz (die Spindel des Hubs in der Höhe der Startlage, `effects.screw_stiffness_with_position`) (`sim-cli modes parallel-scara`).

## Hexapod (sechs Elektrozylinder)

Quelle: [`machine-hexapod/src/lib.rs`](../../crates/machine-hexapod/src/lib.rs) (id `hexapod`); die Geometrie unter
[Mechanismen](mechanismen.md#hexapod). Eine Stewart-Gough-Plattform auf sechs Zylindern mit Kugelgewindetrieb, jeder ein
Gelenk von `chain::JointMachine` (`RotaryJoint` mit einem `BallScrew`). Werkzeug (x, y, z, rx, ry, rz), die Orientierung ein Rotationsvektor.

```text
invers    P_i = p + R a_i,  d_i = P_i − B_i,  L_i = |d_i|,  q_i = L_i − L_closed
Winder    q̇_i = u_i · v + (b_i × u_i) · w   (Zeilen von J),   direkt: Newton auf dem Winder ab der Grundstellung auf 1e-13 m
Dynamik   M_ξ ξ̇ + c + g = Jᵀ f,   q̈ = J ξ̇ + a0,   M_q = J⁻ᵀ M_ξ J⁻¹,   h = J⁻ᵀ (c + g − M_ξ J⁻¹ a0),   M_q q̈ + h = f
```

Jedes Bein sind zwei Körper, wie am [Tripod](#tripod): der Teil der Kolbenstange (`leg.platform_share` von `leg.mass_kg`,
Schwerpunkt `leg.platform_part_centre_m` vom Plattformgelenk) und der Teil des Gehäuses (der Rest, Schwerpunkt
`leg.base_part_centre_m` vom Basisgelenk), jeder mit seiner Trägheit quer zum Bein, mit u = d / L drehend; jeder fügt m Aᵀ A + I_t A_uᵀ A_u zu M_ξ und
m Aᵀ (a0 + g e_z) + I_t A_uᵀ ü zu c + g hinzu. Die Nutzlast ist eine Punktmasse in der Mitte der Plattform mit eigener
Trägheit (`mass.payload_inertia_kgm2`, mit der Plattform drehend). Die Rotoren drehen längs ihrer Beine (im Impuls des Gestells) und schwenken mit ihnen (`effects.rotor_gyroscopic`, im Auslieferungszustand aus): Der Drehimpuls h = J i q' eines Rotors längs u dreht sich wie u, sein Bein muss ihm also das Moment h u' geben; das Kardangelenk der Basis nimmt kein Moment quer zum Bein auf, das Bein gibt es also als Kräftepaar über seine Gelenke an die Plattform weiter, F = h (u × u') / L am Plattformgelenk mit seinem Moment b × F (`rotor_gyroscopic`). F steht rechtwinklig zur Geschwindigkeit des Gelenks: Sie leistet keine Arbeit. h nimmt die Rotordrehzahl als i q' (der Rotor des elastischen Modells unterscheidet sich um die Dehnungsrate der Spindel). Gegen die Rate des Rotorimpulses in `frame_momentum` auf 1e-7 geprüft (`the_rotors_turning_with_their_legs_push_the_platform_as_their_momentum_turns`: J i = −0,242132 N m s je m/s, die 3,8537e-4 kg m² des Rotors sind die des Motors mit denen von Spindel und Kupplung, das h der Kette selbst; in der Grundstellung mit 0,1 m/s längs x gibt Bein 1 seinem Rotor 1,840e-3 N m und der Plattform (0; 3,344e-3; 3,461e-4) N; etwa 0,04 N und 1,7e-3 N m beim Geschwindigkeitswinder des Tests; die Energie bleibt damit erhalten); eingeschaltet verschieben sich die Spitzenmomente des Standardzyklus um bis zu 0,014 % (Motor 1), darum ist es im Auslieferungszustand aus.
**Ablehnungen**: `error-hexapod-joint-angle`, ein Bein steiler als `workspace.max_joint_angle_deg` gegen die Normale der
Basis oder der Plattform (die Stangen gegen beide geprüft), und `error-hexapod-singularity`. Prüfurteile: die der Spindeln.
Nicht modelliert: Reibung und Spiel in den Gelenken. Die Körper der Stangen gegen die Flächen von Plattform und Basis: Die Konfiguration hat weder Platte noch Gelenkgehäuse, also keinen Kontakt; die Ablehnung nach dem Gelenkwinkel (`workspace.max_joint_angle_deg`, 40°) hält die Beine jeder angenommenen Lage mindestens 50° von beiden Flächen (über den mitgelieferten Quader, 5⁶ Lagen, steht das steilste Bein 41,4° zur Normale der Basis und 47,0° zu der der Plattform, die Ecken über 40° abgelehnt).

## Seilroboter

Quelle: [`machine-cable-robot/src/lib.rs`](../../crates/machine-cable-robot/src/lib.rs): `cable-planar` (ein Schlitten als
Punktmasse in einer senkrechten Ebene an 4 Seilen, Werkzeug x, z) und `cable-spatial` (eine Plattform an 8 Seilen, Werkzeug x, y, z, rx, ry,
rz); Geometrie und Statik unter [Mechanismen](mechanismen.md#seilroboter). Jedes Seil verlässt seine Winde über eine
schwenkbare Seilrolle vom Radius r und läuft gerade zu seinem Anschlagpunkt: L = r β + l_f, dL/dP = −u.

**Seilkräfte.** Die Strukturmatrix A (Spalten (u, b × u)) hält eine Dyname w mit A t = w; genommen werden die Seilkräfte,
die `cable.reference_tension_n` am nächsten liegen, innerhalb von `cable.min_tension_n` bis `cable.breaking_load_n` / `cable.safety_factor`
(ein kleines QP, `distribute`). Eine Lage, deren Gewicht keine Seilkräfte im Band halten, wird abgelehnt. Der zeitoptimale
Plan hält die Seilkräfte jeder Lage, Geschwindigkeit und Beschleunigung in diesem Band (`rigid_tensions_moving`, `tension_band`), wobei der Anteil
`profile.tension_reserve` des Raums zurückgehalten wird.

**Dynamik.** M ξ̇ + c + g = A t. Jede Winde ist ein `RotaryJoint` in Metern Seil (der Trommelradius der Hebel, ihre Trägheit
J / r² am Seil, Lagerreibung `winch.friction_*`, Anschläge an ihrer Kapazität). Elastisch (`effects.cable_stretch`) zieht
ein Seil der freien Länge l straff mit t = EA (L − l) / l, die Trommel mit t (1 + (L − l) / (2l)); mit
`effects.cable_damping` ein Dämpfer c / l (`cable.specific_damping_n_s`). Starr ist l = L(Lage), und die Trägheit der Winden kommt
über G = −Aᵀ zu der der Plattform.

**Seilgewicht und Durchhang** (`cable.mass_per_m_kg` ρ, immer dabei, wenn der Schlüssel gesetzt ist; 0, wo er fehlt). Das
freie Seilstück hängt an beiden Enden: V = ρ g L (z_P − z_E) / 2, am Anschlagpunkt die Kraft ρ g / 2 (L e_z − (z_P − z_E) u) und ihr Moment.
Der Durchhang ist die flache Parabel: mit w = ρ g, l_h dem waagerechten Teil des Seilstücks und t0 = EA (L − l) / l,

```text
T³ − t0 T² − c / 2 = 0,   c = (w l_h)² EA l_f / (12 L)         die Sehnenkraft T, die eine positive Wurzel (`sagged`)
dT/dt0 = 1 / (1 + c / T³)                                       der Ersatzmodul nach Ernst
W = T² / 2 − c / T,   Energie (l / EA) W                         die Plattform nimmt T, die Trommel T L / l − W / EA
```

ein Seil ist also bei jedem t0 straff (schlaff hängt es mit T = √(c / (2|t0|))). Starre Seile haben keinen Durchhang. W
ändert sich mit der Lage auch über c (seit dem 22. November): Bei festem t0 ist dW/dc = −1/(2T) (aus dT/dc = T / (2 (T³ + c))),
der Anschlagpunkt nimmt also neben T u F = l / (2 EA T) ∇_P c auf, mit ihrem Moment (`sag_pull`). ∇_P c in geschlossener Form (`sag_gradient`):
c (2 ∇l_h / l_h + ∇l_f / l_f + u / L), ∇l_f = q / l_f (q von der Mitte der Seilrolle zum Anschlagpunkt; die Mitte der
schwenkbaren Rolle bewegt sich nur quer zu ihrer Ebene), und die Richtung des Seils dreht mit ∇u = −n nᵀ / l_f + (e_z × u) e_vᵀ / P_u (n ihre
Normale in der Ebene der Rolle, e_v die Normale der Ebene, P_u der Abstand des Anschlagpunkts von der Schwenkachse), l_h = l_f |u_h|;
auf 1,2e-14 N gleich zentralen Differenzen über 202 räumliche Lagen (`the_sags_gradient_is_its_differences`) und auf
1e-9 N längs des ganzen räumlichen Zyklus (einmal in einem Lauf geprüft). 1,9e-5 N am ebenen Roboter bei 0,01 kg/m und
100 N, 3,6e-3 N an einem räumlichen Seil, das mit 0,4 N fast schlaff hängt, gegen die 1e-11 N der Seilkräfte in Ruhe. Die
Dynamik, der Ruhezustand und das elastische `forward` nehmen sie mit, die Kraft der Seile ist also der Gradient ihrer
Energie (`the_sagging_cables_pull_is_the_gradient_of_their_energy`: 1,2e-9 N, ohne sie 1,9e-5 N).
Der Lauf des räumlichen Zyklus dauert 6,5 s gegen 5,0 s ohne sie (9,4 s mit Vorwärtsdifferenzen). Seine Zahlen: die
effektiven Momente und Fehler auf ihre Stellen unverändert; das Spitzenmoment des Motors 1 2,454134 N m ohne sie, 2,454051 mit
ihr (2,454135 mit den Differenzen, deren Kraft um etwa 1e-11 N abweicht: Die Spitze sitzt auf einem Augenblick, den kleine
Kräfte verschieben), die der anderen Motoren auf 4e-6 N m.

**Das Stück von der Trommel zur Seilrolle** (mit `effects.cable_inertia`; `frame.run_lengths_m` r, eines je Seil, `[estimate]`
0,15 m): Jede Trommel sitzt bei D = E + r a, a die Richtung der Winde vom Schwenkpunkt E der Seilrolle. Das Seil dieses
Stücks, ρ r, läuft mit der Geschwindigkeit der Trommel (eine Masse am Seil neben der der Trommel), und das abgegebene Seil
wird von der Höhe der Trommel auf die der Seilrolle gehoben, h = z_E − z_D = −r a_z: sein Potential ρ g h l, die Trommel um ρ g h zurückgezogen (0,049 N bei 10 g/m
und 0,5 m; die oberen Trommeln, über ihren Seilrollen, vorwärts gezogen) und starr die Plattform um ρ g h u. Bis zum
22. November war dieser Hub `winch.drop_m` (im Auslieferungszustand 0), getrennt von dem Stück. In der Energie (`the_cables_run_along_with_the_drums`).
Mit dem Schalter steht das Seil auch in Masse, erstem Moment und Impuls des Gestells (`cable_momentum`): ganz, ρ (Kapazität +
r), das aufgewickelte Seil bei D, das Stück von D nach E, das mit l' daran entlangläuft, die freie Länge l von E zum
Anschlagpunkt P (die Umschlingung der Rolle gerade genommen), deren Punkte beim Anteil f sich mit (1 − f) a + f P' bewegen, a = l' (P − E) / l, wie
die kinetische Energie sie hat: erstes Moment ρ ((Kapazität − l) D + r (D + E) / 2 + l (E + P) / 2), Impuls
ρ (l' (E − D) + l (a + P') / 2), genau dessen Rate, Drehimpuls ρ (l' D × E + l (E × (a + P') / 2 + (P − E) ×
(a / 6 + P' / 3))); gegen 4000 von Hand summierte Punkte jedes Stücks auf 1e-9, das erste Moment bewegt sich mit dem Impuls
und das Gewicht am ersten Moment (testkit), starr und elastisch. Das V des Gewichts und das erste Moment nehmen für das
Seilstück dieselbe Masse, ρ l (elastisch l die freie Länge, ein Zustand; starr l = L): V + g · c ist in zwei beliebigen
Zuständen bis auf die Rundung gleich (1e-12, `the_cables_run_along_with_the_drums`).

**Die eigene Trägheit der Seile** (`effects.cable_inertia`, im Auslieferungszustand aus, mit ρ). Das Seil läuft mit der
Geschwindigkeit l' der Trommel an sich entlang: die Windungen auf der Trommel mit ihr (am Trommelradius, also mit l'), das
abgegebene Seil längs seines Wegs und seines freien Stücks. Alles davon, `winch.capacity_m` der Trommel von seinem Ende auf
der Trommel bis zum Anschlagpunkt, ist eine konstante Masse ρ · Kapazität am Seil neben dem J / r² der Trommel (0,05 kg neben 0,444 kg am räumlichen Roboter, 0,015 kg neben 0,32 kg am
ebenen), in den Gleichungen beider Modelle, der Vorsteuerung und der kinetischen Energie. Im Impuls des Gestells dreht das
Seil auf der Trommel, ρ (Kapazität − l), außerdem mit ihr um h, neben Masse und Impuls des ganzen Seils oben, ein Grund
unter dem Roboter spürt die Seile also. Seit dem 22. November nimmt der Schalter auch
das Schwenken des Seilstücks quer zu sich mit: Das gerade Stück dreht um seinen Austrittspunkt, seine Querschnitte haben
s / l_f der Geschwindigkeit des Anschlagpunkts quer zum Seil, also T = μ |v_⊥|² / 2 mit μ = ρ l_f / 3: eine Masse M = μ (1 − u uᵀ) am Anschlagpunkt, die
sich mit dessen Ort ändert, in der Massenmatrix der Plattform (`platform_mass_at`, auch der der Vorsteuerung und der
Eigenformen) und in der kinetischen Energie. Ihre Geschwindigkeitsglieder nach Lagrange am Anschlagpunkt als Massenpunkt (`swing_bias`):
F = M (w × (w × b)) + μ' v_⊥ − μ (u' (u · v) + u (u' · v)) − ρ/6 ∇l_f |v_⊥|² + μ (u · v) ∇uᵀ v, μ' = ρ/3 ∇l_f · v,
u' = ∇u v (die Gradienten von `span_gradients`), mit ihrem Moment b × F. Tests: die Masse des ebenen Roboters in der Mitte
von Hand, die Leistung des Schwenkens längs einer Bewegung des räumlichen gegen die Rate seiner Energie auf 4,5e-7
(`the_cables_swing_with_their_anchors`), die Energiebilanz starr und elastisch geschlossen. Eingeschaltet (Längsbewegung
und Schwenken) geht das Spitzenmoment des räumlichen Zyklus von 2,4541 auf 2,4562 N m (+0,09 %), sein Schleppfehler von 0,2045 auf 0,2055 mm, sein Fehler im Verweilen von
0,0357 auf 0,0344 mm; der Schleppfehler des ebenen von 0,6499 auf 0,6502 mm. Der Lauf dauert 14,7 s gegen 6,5 s ohne.
Eine Trommel 0,5 m unter ihrer Seilrolle verschiebt das räumliche Spitzenmoment um −0,01 %.
Der Drall der Winden steht im Impuls des Gestells um
`frame.winch_spin_axes`.

Die Motorwinkel einer Lage (`inverse`) sind die der freien Längen, die die Plattform dort mit den Seilkräften der
Verteilung in Ruhe halten, l = L / (1 + t / EA), Lagesollwerte und Momentenvorsteuerung verlangen also dieselbe Vorspannung.

## Brückenkran

Quelle: [`machine-overhead-crane/src/lib.rs`](../../crates/machine-overhead-crane/src/lib.rs), mit dem erweiterten Modell in
[`full.rs`](../../crates/machine-overhead-crane/src/full.rs); die Maschine unter [Mechanismen](mechanismen.md#brückenkran-machine-overhead-crane).
Eine Brücke auf einer Kranbahn (x), eine Katze auf ihrem Träger (y) und ein Hubwerk, das das Seil auf seine Trommel wickelt;
jeder Antrieb ein Motor hinter einem Getriebe mit seinem Rad oder seiner Trommel als Hebel (`RotaryJoint` mit einem
`Converter`). Das Werkzeug ist der Haken, wie ihn die Antriebe stellen: x, y und die Höhe, die das Seil der Trommel dem
leeren Haken gibt. Das Seil läuft gerade von der Seilrolle T = (x_b, y_t, H) (`crane.rope_exit_height_m`) zur Last P:

```text
L = |P − T|,  u = (P − T) / L,  e = L − l                  l das freie Seil, das die Trommel abgegeben hat
t = EA e / l + c / l (L̇ − l̇)  solange e > 0, nie unter 0   (effects.rope_stretch; c mit effects.rope_damping)
(m_b + m_t) ẍ = drive_x + t u_x − F_roll,x + stops         m_t ÿ = drive_y + t u_y − F_roll,y + stops
J_drum / r² l̈ = drive_l + t (1 + e / (2l)) + stops         m P̈ = −t u − m g e_z
F_roll = w N tanh(v / v_s),  N = (Masse der Räder) g + t (−u_z)   (effects.guide_friction, `crane.rolling_*`)
```

Die Antriebe sind starr mit den Rotoren an der Achse (i² J_rotor) und dem Verlustfaktor des Getriebes auf der übertragenen Leistung.
`resonance_hz` ist das 1 / (2π) √(g / L) des Pendels bei der Seillänge, wo der Plan steht. In Ruhe hängt die Last an einem
von ihrem Gewicht gedehnten Seil, l = L / (1 + m g / EA); die Motorwinkel rechnen nur mit dem Gewicht des leeren Hakens, die
Trommel steht also still, wenn die Nutzlast an- oder abgehängt wird. Mit ausgeschaltetem `effects.rope_stretch` ist das Seil starr, L = l, seine Kraft
die Zwangskraft.

Fünf weitere Effekte, jeder mit eigenem Schalter (im Auslieferungszustand aus; ausgeschaltet genau das Modell oben), gemeinsam
durch eine Massenmatrix über q = (x_c, y, l, P1 (3) [, d (3)] [, ψ]) gelöst, M(q) q̈ = f(q, q̇), wobei jede Punktmasse m Jᵀ J zu M und Jᵀ (F − m
J̇ q̇) zu f hinzufügt:

- `effects.rope_mass` (`rope.mass_per_m_kg_m` μ): Das Material des freien Seils läuft mit der Geschwindigkeit der Trommel von
  der Seilrolle ab, seine Geschwindigkeit linear von v_A = v_S + l̇ u bis v_P, K = μ l / 6 (|v_A|² + v_A · v_P + |v_P|²); das
  aufgewickelte Seil bewegt sich mit der Katze und der Oberfläche der Trommel, K_w = μ (Kapazität − l) (|v_S|² + l̇²) / 2; V = μ g [l (H + z_P) / 2 + (Kapazität − l)
  H]. Die Lagrange-Gleichungen mit der wachsenden Masse μ l; nichts wird als Verlust gebucht. `rope.tension` ist die am Ende der Trommel, (m +
  μ l) g in Ruhe, `rope.shortfall` die des Hakens.
- `effects.hook_block`: die Unterflasche (`crane.hook_mass_kg`) bei P1 am Seil, die Last bei P2 = P1 + d an einem Anschlagseil von
  `crane.sling_length_m` l_s: ein sphärisches Doppelpendel. Das Anschlagseil hat das EA und die spezifische Dämpfung des
  Hauptseils, t_s = EA e_s / l_s + c ė_s / l_s mit e_s = |d| − l_s, nie unter 0 und 0, solange e_s ≤ 0: Es wird schlaff, wenn
  die Last auf dem Boden steht und die Unterflasche weiter gesenkt wird, oder bei einem Springen, und nimmt den Ruck, wenn es
  wieder straff wird, in seiner Dehnung auf (sein Dämpfer, mit `effects.rope_damping`, bucht, was dabei verloren geht, als den des Seils). In Ruhe ist es
  auf l_s (1 + m g / EA) gedehnt; eine Aufnahme hängt die Nutzlast in dieser Länge lotrecht unter die Unterflasche oder stellt
  sie, wo das unter dem Boden läge, mit schlaffem Anschlagseil auf den Boden. Die Signale der
  Last sind die von P2. Weiter gesenkt landet die Unterflasche auf der Nutzlast: ihr Quader (0,16 m hoch) auf dem der
  Nutzlast (0,4 m), die der Szene, ihr Punkt h = 0,28 m über dem der Nutzlast, über dem Quader der Nutzlast. Ein einseitiger Kontakt auf
  dem Seilstück, d_z ≥ −h: ruhend daran eine Zwangsbedingung d̈_z = 0, deren Druck (Unterflasche hinauf, Nutzlast hinunter)
  nie negativ ist, mit der des Bodens gelöst; eine herabkommende landet am Ende des Schritts, plastisch, die beiden mit einer
  senkrechten Geschwindigkeit (der der Nutzlast, wo sie auf dem Boden steht, sonst der ihres gemeinsamen Impulses), mit `power.other` wie
  das Aufsetzen auf dem Boden gebucht. Seit dem 21. November 2026 (vorher ging sie hindurch): 1,2 m über das Aufsetzen der Nutzlast hinaus gesenkt ruht die
  Unterflasche 0,28 m darüber, das Seil schlaff, und der Boden trägt beide, (15 + 250) g = 2598,762 N; die
  114,37 J des Falls sind beim Aufsetzen gebucht, kein Schritt erzeugte Energie, und ein straffes Seil hebt sie wieder ab
  (`a_hook_block_lowered_beyond_the_sling_lands_on_the_payload`; am starren Seil ebenso, und das eingeholte Seil hebt die
  Unterflasche allein, während die Nutzlast stehen bleibt, wo sie war: `a_hook_block_on_the_rigid_rope_lands_on_the_payload_and_lifts_off_alone`,
  vor dem 22. November hob sich die Nutzlast um 2 mm). Seit dem 22. November auch ihre Seiten (`Crane::faces`): überlappen
  sich die Quader in der Höhe und längs einer Seite, h = 0,36 m längs x und 0,34 m längs y, derselbe einseitige Kontakt auf
  d_x oder d_y des Seilstücks, ruhend und aufsetzend (plastisch, mit der Geschwindigkeit des gemeinsamen Impulses; die Oberseite zuerst, wo beide gelten);
  0,5 m/s in die Seite einer stehenden Nutzlast lassen beide mit 15 x 0,5 / 265 m/s und buchen 1,769 J
  (`the_hook_block_meets_the_payloads_sides`). Längs der Flächen reibt sie mit Coulomb-Reibung mu_f N (`crane.hook_block_friction_coefficient`, N der Druck der Fläche, ihre Leistung in der Zeile des Bodens: `the_hook_block_rubs_along_the_payloads_top`); auch an der Unterseite der Nutzlast (eine Nutzlast über dem Quader der Unterflasche, 0 < d_z <= 0,28 m, darauf ruhend oder darauf fallen gelassen: plastisch, die Nutzlast auf die Oberseite des Quaders zurückgesetzt, `a_payload_let_fall_onto_the_hook_block_lands_on_its_top`). Eine losgelassene Nutzlast (`free`, mit Unterflasche und Boden) bleibt als freier Körper in der Maschine: Die Koordinaten ihres Seilstücks gehören ihr, das Anschlagseil gibt keine Kraft, ihr Gewicht und die Kontakte (der Boden, die Flächen, die Reibung an beiden) sind die einzigen, und ihre kinetische und potentielle Energie stehen in der Energie der Maschine, so dass das Loslassen nur die elastische Energie des Anschlagseils mit dem Greifer bucht (etwa 2 J bei den 250 kg am Anschlagseil von 1 m mit EA 1,44e6 N) und eine Aufnahme an Ort und Stelle nichts. Sie fällt ab Ort und Geschwindigkeit des Greifers (exakt für konstantes g), landet auf dem Boden (plastisch, das m g h des Falls mit `power.other` gebucht: `a_payload_let_go_in_the_air_falls_to_the_floor`) und steht dort, ein Quader, auf den die Unterflasche trifft (als `payload-set-down` gezeichnet); eine darauf ruhende Unterflasche bleibt (vorher fiel sie hindurch, `a_hook_block_on_the_payload_stays_on_it_when_the_payload_is_let_go`), und eine von oben darauf gesenkte landet wie zuvor auf ihrer Oberseite. Die nächste Aufnahme nimmt sie, wo sie liegt, wenn das Anschlagseil sie erreicht (das Seilstück höchstens so lang wie das Anschlagseil: dieses schlaff, nichts gebucht); wo sie längs des Bodens innerhalb der Länge des Anschlagseils liegt, das Seil aber vor ihr endet, wird die Aufnahme abgelehnt (`error-pick-out-of-sling-reach`, `a_pick_out_of_the_slings_reach_is_refused_at_the_grip`); eine weiter entfernte wurde anderswo abgesetzt: Sie ist fort, und die Last der Aufnahme steht auf dem Boden unter der Unterflasche (die Aufnahmestation des Zyklus). Ein Zyklus, dessen Aufnahme die Unterflasche höher über den Boden hielte, als das Anschlagseil lang ist, wird beim Einlesen abgelehnt, mit dem Abschnitt. Die Bücher schließen über Aufnahme, Loslassen in der Luft, Fall, Ruhe, eine darauf gesenkte Unterflasche und die erneute Aufnahme (`the_energy_closes_through_pick_release_fall_rest_hook_block_on_top_and_re_pick`). Ohne Boden oder Unterflasche verschwindet die Nutzlast wie zuvor mit dem Greifer. Eine Aufnahme am Greifer mit der Unterflasche innerhalb der Nutzlast wird in der Simulation abgelehnt wie der Abschnitt beim Laden (`Sim::pick_refused`); eine Ablehnung am Greifer melden `sim-cli run`, die App und `run` in Python (eine Warnung), und eine Analyse des Zyklus endet damit. Ein Absetzen
  an schlaffem Seil setzt die Unterflasche nicht mehr ans Ende des Seils (vorher entstanden 28 J). Eine Unterflasche, die bei
  einer Aufnahme schon tiefer als die Oberseite der Nutzlast hängt (weniger als 0,28 m über deren Punkt), wird weder hinausgedrückt, was Energie
  erzeugte, noch darin festgehalten (`a_hook_block_inside_the_payload_at_a_pick_is_neither_pushed_out_nor_held`).
- `effects.joint_elasticity`: jeder Antrieb das elastische Gelenk der anderen Maschinen, Steifigkeit, Dämpfung und Spiel des
  Getriebes zwischen dem Rotor (einem Zustand) und dem Rad oder der Trommel. Damit sind die mitgelieferten Regelkreise stabil (`sim-cli margins
  overhead-crane --set effects.joint_elasticity=true`): Brücke 177,4 Hz, 51,7°, 9,68 dB; Katze 182,8 Hz, 51,0°,
  9,86 dB; Hubwerk 49,5 Hz, 78,2°, 20,68 dB.
- `effects.bridge_skew`: die Brücke ein starrer Träger auf zwei Kopfträgern bei x_A,B = x_c ∓ ψ g / 2 (g =
  `crane.bridge_gauge_m`), jeder mit einem Antrieb nach der Konfiguration der Brücke, die sich ihren Befehl teilen, Q_x = F_A + F_B, Q_ψ = (F_B −
  F_A) g / 2; die Seitensteifigkeit der Räder (`crane.bridge_wheel_lateral_stiffness_n_m`, über
  `crane.bridge_wheelbase_m`) hält den Schräglauf mit k_ψ ψ, gedämpft mit `crane.bridge_skew_damping_ratio`. Die Katze sitzt
  bei x_c + ψ (y − y_c), und ihr Ort teilt die Radlast auf die beiden Seiten auf.
- `effects.floor_contact`: Der stehende Körper (der Punkt der Last oder der der Unterflasche) ist eine einseitige
  Zwangsbedingung a_z = 0 bei `crane.floor_height_m` mit N ≥ 0, N = −a_z,free / (J_z M⁻¹ J_zᵀ), und Coulomb-Reibung μ_f N
  (`crane.floor_friction_coefficient`, über `crane.rolling_smoothing_m_s` geglättet), mit N iteriert; auch das starre Seil
  achtet den Boden, und ein straff werdendes Seil hebt die Last. Ein auf den Boden fallender Körper läuft im Schritt weiter,
  der ihn in Ruhe auf den Boden zurücksetzt (plastisch, mit `power.other` gebucht); die Zwangsbedingung hält nur einen
  ruhenden Körper, der Druck des Bodens leistet also keine Arbeit.

**Eigenformen** (`Machine::modes`, die niedrigste zuerst): das Pendeln (und mit der Unterflasche die obere Wurzel des
Doppelpendels), die Eigenformen längs des Seils bei gehaltenen Motoren und der Schräglauf des Trägers. Längs des Seils, nach
unten positiv: die Trommel mit `effects.joint_elasticity` (J / r² und das aufgewickelte Seil am k_g des Hubwerkgetriebes),
der Haken am elastischen Seil, die Nutzlast am Anschlagseil. Das Seil an seiner Ruhedehnung linearisiert, K = EA / l [L² / l², −L / l; −L / l, 1] auf (l, L), und
sein Dämpfer c / l auf L̇ − l̇, seine eigene Masse μ l / 6 [2, 1; 1, 2]; das starre Seil bindet den Haken an die Trommel.
Gehaltene starre Antriebe halten die Trommel: Das Springen ist √(EA / (l m)), 6,77 Hz bei den 265 kg bei z = 2 m. Mit elastischen Antrieben auch die Fahrwerke an
ihren Getrieben (die Brücke mit dem Schräglauf an denen beider Kopfträger), die Last an ihrem Pendel zurückgelassen: wie ausgeliefert
bei z = 2 m die Brücke 20,39 Hz, die Katze 79,00 Hz, das Hubwerk und das Springen 197,5 und 6,64 Hz; mit den Werten der
Handrechnungen (Getriebe von 2e4 N m/rad) 10,49, 41,09, 108,2 und 6,30 Hz. Mit diesen Werten hat das mit freien Motoren linearisierte Modell
die Rotoren darin und höhere Zahlen (die Antriebe bei 65,7, 88,0 und 111,0 Hz, das Springen bei 11,4 Hz; an starren Antrieben 12,14 Hz
mit freier Trommel und freiem Rotor). Die gehaltene Eigenform der Brücke ist, was die Konfiguration die Antiresonanz des
Antriebs nennt: Der mitgelieferte Drehzahlregler (etwa 4,5 Hz am starren Antrieb) hält den Rotor dort nicht.

Weggelassen: die Biegung des Seils an der Seilrolle und die eigene Drehung der Last (eine Punktmasse).

## Kurbel- und Kurvenmaschinen

Quelle: [`machine-crank-cam`](../../crates/machine-crank-cam/src/lib.rs); die Mechanismen unter
[Mechanismen](mechanismen.md#kurbel--und-kurvenmechanismen-machine-crank-cam). Jede ist ein motorgetriebenes Gelenk
(`chain::JointMachine`), Motor, Getriebe, Antrieb, Reibungsvorsteuerung, `rigid_checks` und die Zweimassenform sind also die
der Gelenkmaschine; jede kann ihre elektronische Kurvenscheibe fahren (`cam.run`, im Auslieferungszustand aus: Dann laufen die Zyklusabschnitte der Konfiguration).
Die [Kniehebelpressen](#kniehebelpresse), mit Kurbel und mit Spindel, sind zwei weitere.

**Schubkurbel** (`slider-crank`, [`crank.rs`](../../crates/machine-crank-cam/src/crank.rs)): x(θ) = r cos θ + √(l² − r²
sin² θ) ab der Mitte der Kurbel, θ = 0 am äußeren Totpunkt. Die Masse der Pleuelstange wird bei `rod.crank_end_share` geteilt:

```text
J(θ) = J_crank + m_pin r² + m_x x'²,   Geschwindigkeitsglied m_x x' x'' θ̇²,   V = g (m_x x sin β + m_pin r sin(θ + β))
```

β = `slider.incline_deg`. Die Prozesskraft (`effects.process_force`, eine Tabelle über den Abstand des Schiebers vom äußeren
Totpunkt) drückt zurück, solange der Schieber nach außen fährt, nicht auf dem Rückweg: Moment −F x'. Stangenkraft, Führungslast und
Last des Kurbellagers werden beurteilt (`ratings.rod_max_force_n`, `slider_guide_max_load_n`, `crank_bearing_max_load_n`).

**Rotationsmesser** (`rotary-knife`, [`knife.rs`](../../crates/machine-crank-cam/src/knife.rs)): eine Walze vom Radius R mit n
Messern; im Synchronbereich ±α um jeden Schnitt läuft das Messer mit der Bahn (Steigung 1/R), zwischen den Schnitten nimmt ein Gesetz nach VDI 2143
den Rest der Teilung 2π/n − 2α über L − 2Rα Bahn. Der Schnitt bremst die Walze mit einer Tabelle über den Winkel, solange sie
vorwärts dreht.

**Fliegende Säge** (`flying-saw`, [`saw.rs`](../../crates/machine-crank-cam/src/saw.rs)): ein Schlitten an einer Zahnstange; je
Schnittlänge synchronisiert er sich auf (Geschwindigkeit nach 3u² − 2u³ überblendet, v²/(2a) Weg), läuft über das
Schnittfenster W mit dem Material, verlässt es und kehrt nach `saw.return_law` über den Rest zurück, L − 2v²/a − W Material. Der Schnitt schiebt längs des Materials mit einer
Tabelle über den Weg in das Fenster hinein.

**Kurvenscheibe** (`disc-cam`, [`disc.rs`](../../crates/machine-crank-cam/src/disc.rs)): ein Rollenstößel an einem Schlitten, Versatz e,
auf einer Scheibe vom Grundkreisradius r_b; Hub s(θ) aus Abschnitten nach VDI 2143, s0 = √((r_b + r_r)² − e²), tan φ = (s' − e) / (s0 + s).
Auf der Scheibe ist N = (m s̈ + F0 + k s + m g) / cos φ, J(θ) = J_disc + m s'², das Moment aus Feder und Gewicht (F0 + k s + m g) s'.

`effects.follower_lift_off` (im Auslieferungszustand aus) lässt den Stößel die Scheibe verlassen: Sein Hub ist s + g mit dem Spalt g als
passivem Gelenk und mit der Coulomb-Reibung der Führung F_f = F_g tanh(v / 1 mm/s) (F_g = `follower.guide_friction_n`), die das Modell
ohne Abheben nicht hat:

```text
(J_disc + m s'²) θ̈ + m s' g̈ + m s' s'' θ̇² + (F0 + k s_f + m g + F_f) s' = τ
m s' θ̈ + m g̈ + m s'' θ̇² + F0 + k s_f + m g + F_f = F_c
F_c = max(0, Q(d) + c_d ḋ),  d = −g,  d = 3.84e-5 Q^0.9 / l^0.8 (mm, N, mm)     Linienkontakt der Rolle nach Palmgren
c_d = 2 ζ √(Q / (0.9 d) m)   (`follower.contact_damping_ratio`),   Energie 9/19 d Q
```

Die Leistung des Dämpfers und die Reibung der Führung werden als Verluste gebucht, die Energiebilanz schließt also durch einen Aufprall hindurch. Signale
`follower.gap`, `follower.off_disc`; die Vorsteuerung nimmt den Stößel auf der Scheibe an.

## Rundschalttische (Malteserkreuz, Kurvenschrittgetriebe)

Quelle: [`indexer.rs`](../../crates/machine-crank-cam/src/indexer.rs) (`geneva-drive`, `cam-indexer`). Ein Antrieb schaltet einen
Tisch mit n Stationen je Umdrehung um eine weiter und hält ihn in der Rast. θ = 0 in der Mitte des Schritts; der Schritt läuft über |θ − 2πk| < h.

```text
Malteser λ = sin(π/n),  tan φ = λ sin x / (1 − λ cos x),  φ' = λ (cos x − λ) / (1 − 2λ cos x + λ²),  h = π/2 − π/n
Kurve    φ = (2π/n) s(u),  u = (x + h) / (2h),  s der modifizierte Sinus (Spitze der Beschleunigung 5.528, der Geschwindigkeit 1.760)
Last     J(θ) = J_driver + J_t φ'²,  J_t = J_wheel + J_table + m r_s²,  Geschwindigkeitsglied J_t φ' φ'' θ̇²
```

Die Beschleunigung des Malteserkreuzes springt beim Eintritt des Zapfens um tan(π/n) θ̇² (der Antrieb spürt es nicht, dort ist φ' = 0); der Zapfen
drückt den Schlitz mit F = T / r. Die Rollen der Kurve auf dem Teilkreisradius r_p nehmen F = T / r_p auf; mit `indexer.cam_radius_m`
R_c neigt sich der Kontakt um den Druckwinkel der Kurve, tan α = r_p φ' / R_c, N = F / cos α (Signal `indexer.pressure_angle`
nur mit dem Schlüssel; ohne ihn α = 0). In der Rast hält die Sperrscheibe (der Raststeg) das Rad innerhalb von
`indexer.locking_play_rad`. Das ω_n² = k / J_s des Schwingens nimmt die eigene Trägheit der Tischseite, das Rad von der Kurve gehalten.

Der Tisch schwingt an seiner Welle (`table.stiffness_nm_rad` k, `table.damping_ratio` ζ). Als Vorgabe wird dieses Schwingen
neben der Dynamik ausgerechnet, x'' + 2ζω_n x' + ω_n² x = −φ'' θ̇², ω_n² = k / J_s, wobei seine Amplitude A am Ende des Schritts mit
exp(−ζ ω_n t) auf `ratings.index_settling_tolerance_m` am Stationsradius abklingt, ohne zurückzuwirken. Amplitude und
Einschwingzeit sind bei jedem ζ die des freien Abklingens selbst nach dem Schritt: seine größte Verdrehung und sein letzter
Zeitpunkt jenseits der Toleranz (die exakte Lösung dicht abgelesen, `decay`), sie laufen also stetig durch ζ = 1, wo das
A der Hüllkurve unbegrenzt wächst (ω_d → 0). Die Einschwingzeit springt um bis zu eine halbe Periode, wo eine Spitze des
Schwingens mehr das Band überschreitet (beim Malteserkreuz mit 60 je Minute und ζ = 0,03: 5,68 ms; ln(A / Toleranz) / (ζ ω_n) der Hüllkurve
gibt 9,26 ms). Mit
`effects.table_twist` (im Auslieferungszustand aus) ist die Verdrehung x ein passives Gelenk (J_s = J_table + m r_s²):

```text
(J_d + J_t φ'²) θ̈ + J_s φ' ẍ + J_t φ' φ'' θ̇² = τ
J_s φ' θ̈ + J_s ẍ + J_s φ'' θ̇² = −k x − c ẋ,   c = 2ζ √(k J_s)
```

das Schwingen wirkt also auf den Antrieb und seinen Regelkreis zurück; Signal `table.twist`, Verlust `power.table_twist`; der Teilungsfehler in der
Rast bekommt |x| am Stationsradius hinzu. Die Vorsteuerung kennt den starren Tisch.

**Impuls des Gestells** (für einen [nachgiebigen Grund](#nachgiebiger-grund); seit dem 21. November 2026, vorher keiner): Im System der
Szene dreht das Rad mit φ' θ̇ um +y und der Tisch mit der Rate seiner Verdrehung dazu, die Teile je ein Punkt am
Stationsradius (n davon gleichmäßig um den Tisch: kein Impuls, ihr erstes Moment in seiner Mitte), Antrieb und Rotor auf
der Antriebswelle, die Kurbel des Malteserkreuzes um −y neben dem Rad, die Welle der Kurve rechtwinklig zu der des Tellers, längs z. In
der Mitte des Schritts bei θ̇ = 2 rad/s mit den 0,01 N m s des Rotors: Malteserkreuz mit sechs 1,1 − 0,02 − 0,01 = 1,07 N m s um
y (1,33 mit der Verdrehung, die mit 0,5 rad/s dreht), Kurvenschrittgetriebe 0,950186 um y und 0,034 um z
(`the_frame_momentum_is_the_hand_calculated_one`). Der Tisch steht waagerecht, wie das Potential ihn hat (0): Sein Gewicht leistet keine
Arbeit, und `testkit::weight_is_at_the_first_moment` hat nichts zu beurteilen (es verlangt, dass sich das erste Moment senkrecht bewegt).

## Achsen des Gelenkbaukastens (Spindel, Zahnstange, Linearmotor, Rundtisch)

Quelle: [`slide.rs`](../../crates/machine-joint-kit/src/slide.rs), [`table.rs`](../../crates/machine-joint-kit/src/table.rs);
die Übertragungen unter [Mechanismen](mechanismen.md#kugelgewindetrieb). Je ein Gelenk von `chain::JointMachine`.

- `screw-axis`, `rack-axis`, `linear-motor-axis`: M = m (Schlitten und Nutzlast), h = m g sin(`slide.incline_deg`). Spindel
  und Zahnstange sind `transmission::Converter` hinter dem Getriebe; der Linearmotor treibt den Schlitten unmittelbar, sein
  `[motor]` in N und m gelesen (die Masse des Primärteils als Trägheit des Rotors), seine Anziehungskraft drückt auf die Führungen
  (`axis.x.guide_load`) und erhöht die Reibung. Das Vorgleiten der Schlitten steht [oben](#schlitten-vorgleiten).
- `rotary-table`: eine Trägheit um z, kein Moment der Schwerkraft, hinter `table.gear` = "planetary", "strain-wave" oder "worm". Eine
  Schnecke treibt mit tan γ / tan(γ + ρ') und wird mit tan(γ − ρ') / tan γ zurückgetrieben (`WormGear`, das Rückverhältnis des
  Getriebes); eine Schnecke mit nicht positivem Rückwirkungsgrad hemmt sich selbst, und der Tisch lehnt sie ab (`worm.lead_angle_deg`).
  Der Motor der Schnecke dreht um die eigene Achse der Schnecke (`worm.motor_axis`, quer zu z), der Rotor eines Planetengetriebes um z mit
  dem Tisch, der eines Wellgetriebes dagegen.

## Regalbediengerät, Gurtförderer, Planarmotor, zwei SCARA-Arme (Gelenkbaukasten)

Je eine `chain::JointMachine`; was die Maschinen sind: [Mechanismen](mechanismen.md#zwei-scara-arme-auf-einem-gestell-dual-scara).

**Regalbediengerät** ([`crane.rs`](../../crates/machine-joint-kit/src/crane.rs)). Gelenke x, z, y und die passive Auslenkung u der
Mastspitze. Ein Körper in der Höhe h geht mit x + φ(h/H) u, φ(s) = (3 s² − s³)/2, der Form des Kragträgers unter einer Kraft an
der Spitze; m_c das Fahrgestell, μ die Masse des Masts je Meter, m_t seine Spitze, m_l der Hubwagen mit allem darauf bei s_l:

```text
T = m_c ẋ²/2 + μ/2 ∫(ẋ + φ u̇)² dh + m_t (ẋ + u̇)²/2 + m_l (ẋ + d/dt(φ u))²/2 + m_l ż²/2 + (m_1/4 + m_2) ẏ²/2
V = m_l g z + k u²/2 − u² g/(2H) (m_t 6/5 + μ H 3/8 + m_l G(s_l)),   k = 3 E I/H³,   G(s) = ∫φ'² ds
```

Das letzte Glied von V ist das Absinken der Gewichte, wenn der Mast sich neigt; ein Mast, den es umwürfe, wird abgelehnt. Modale
Masse 33/140 μH + m_t + φ² m_l. Ohne `effects.mast_flex` ist der Mast starr. Signale: `mast.deflection`, `mast.sway` (φ u, solange
die Gabel draußen ist, sonst 0), `mast.stress` = 3 E u e/H² (e die halbe Tiefe des Masts), `travel.adhesion` = F durch die Last des
Antriebsrads, sein Anteil am Gewicht weniger dem Moment der Trägheitskräfte über den Radstand. Nicht abgebildet: Biegung quer zur
Gasse, die zweite Form des Masts, der Zug der Riemen an der Mastspitze, das Spiel der oberen Führung.

**Gurtförderer** ([`conveyor.rs`](../../crates/machine-joint-kit/src/conveyor.rs)). Gelenk s, der Weg des Trommelumfangs, und zwei
passive Schlupfwege: b des Gurts auf der Trommel, l der Ware auf dem Gurt. Der Gurt läuft mit ṡ + ḃ, die Ware mit ṡ + ḃ + l̇.

```text
W = C f g (m_R + (m_Gurt + m_l) cos δ) + μ_h m_h g cos δ         gegen die Bewegung des Gurts (DIN 22101; m_h am Anschlag gehalten)
T1 + T2 = 2 T0,   F = T1 − T2 ≤ F_max = 2 T0 (e^(μα) − 1)/(e^(μα) + 1)            (Euler, Eytelwein)
Ḟ = K (Δv − |v| F_max/EA · artanh(F/F_max)),   K = EA/(R α)      Kriechen F/EA der Trommelgeschwindigkeit v, Schlupf bei F_max
Ware:  F_l = σ l_el, l_el der elastische Teil von l (Dahl), höchstens μ m_l g cos δ,   Durchhang zwischen zwei Rollen  q g a/(8 T2)
```

Der Gurt haftet elastisch über den Umschlingungsbogen R α an der Trommel (bei stetiger Geschwindigkeit F = F_max tanh(EA Δv/(v F_max));
Dämpfung `drum.grip_damping_ratio`), die Ware mit `load.presliding_stiffness_n_m` σ am Gurt. An einer gebremsten Trommel steht eine
beladene Steigung also still und rutscht erst, wo sie steiler ist als die Reibung. Nicht abgebildet: Wellen längs des (kurzen) Gurts, sein Geradlauf, seine Biegung über C hinaus.

**Planarmotor** ([`planar.rs`](../../crates/machine-joint-kit/src/planar.rs)). Gelenke x, y, z, rx, ry, rz in der Mitte p der
Magnetunterseite, je ein Direktantrieb. Vier Magnetfelder im Windrad bei (±d, ±d), d = a/4, je mit einer Kraft nach oben und einer längs
des Bodens; der kleinste Kupferverlust für Kraft und Moment ist Σ F_i² = F_z²/4 + (F_x² + F_y²)/2 + (M_x² + M_y² + M_z²)/(4 d²), ohne
gemischte Glieder: Sechs Antriebe mit k_x = k_y = k_z/√2 und k_z d für die Momente verlieren, was die Spulen verlieren (die
ausgelieferten Konstanten tun das). `coils.power` = Σ R I² e^(4π(z − z_ref)/λ). Der Schwerpunkt der Last liegt h über p: T mit der
Geschwindigkeit ṗ + h (ṙy, −ṙx, 0), V = g (m z − m h (rx² + ry²)/2), für kleine Neigungen; geneigt, bis seine Kante auf den Kacheln
landet, trifft der Mover einen Anschlag. Nicht abgebildet: die Kraftwelligkeit über den Fugen der Kacheln, die mit der Höhe fallende
Spannung der Antriebe, die Ströme einzelner Spulen, mehrere Mover.

**Zwei SCARA-Arme** ([`dual.rs`](../../crates/machine-joint-kit/src/dual.rs)). Zwei `arm::Arm` in der geschlossenen Form des
[SCARA](#arme-im-werkzeugraum-scara-sechsachsiger-arm), M blockdiagonal. Die Teile der beiden Arme hält `Mechanism::collision_arms`
gegeneinander. Abgelehnt: `link_bending`, `link_bending_reaction`.

## Palettierer

Quelle: [`arm.rs`](../../crates/machine-joint-kit/src/arm.rs), [`config/palletiser.toml`](../../crates/machine-joint-kit/config/palletiser.toml)
(`palletiser`): ein vierachsiger Arm aus `builtin:palletiser`, seine URDF-Gelenke Summen der Gelenke der Motoren (`arm.joint_coupling`),
so dass ein Parallelogramm den Flansch waagerecht hält; Newton-Euler auf der Kette wie bei den [Armen](#arme-im-werkzeugraum-scara-sechsachsiger-arm).
Die Stangen des Parallelogramms, die die URDF weglässt, können eigene Körper sein (`arm.bars_on`, `bars_turns_with`, `bars_pin_m`,
`bars_mass_kg`, `bars_com_m`, `bars_inertia_kgm2`): Stange i an einem Punkt eines Glieds gelagert, zu einem anderen parallel bleibend und
mit ihm drehend, ihre Punkte bewegen sich mit v_pin + ω_turns × (r − pin). Der Palettierer hat das Antriebsparallelogramm
seines Unterarms seit dem 22. November so (Schätzungen): die Kurbel, 6 kg, auf der Welle des Motors 3 am Drehpunkt des Oberarms, mit dem
Unterarm drehend, ihr Schwerpunkt 0,15 m hinter dem Drehpunkt; die Stange, 8 kg, vom Ende der Kurbel zum hinteren Hebel des
Unterarms (0,3 m hinter dem Ellbogen), parallel zum Oberarm. Bei senkrechtem Oberarm und waagerechtem Unterarm nehmen ihre Gewichte
(8 × 0,3 + 6 × 0,15) g = 32,36 N m vom Gelenk des Unterarms, 0,2023 N m am Motor 3, nichts am Motor 2
(`the_palletisers_rod_and_crank_hold_by_hand`); die gehaltene Eigenform des Turms in der Startlage liegt bei 9,17 Hz (9,27 ohne
sie). Die MuJoCo-Referenz vergleicht allein die Kette der URDF.

**Die Dehnung der Stange** (`effects.bar_elasticity`, im Auslieferungszustand aus; `arm.bars_axial_stiffness_n_m`, `bars_carries`). Der
Unterarm ist an der Spitze des Oberarms gelagert und wird allein von der Stange gedreht, die axiale Steifigkeit k der Stange liegt also nicht
in Reihe mit der Biegung des Arms (die Biegung bewegt das Ende der Stange quer zu ihr, eine Änderung ihrer Länge zweiter Ordnung), sondern mit
dem Getriebe des Gelenks, dessen Drehung sie trägt, am Hebel c, dem Abstand ihres Bolzens vom Gelenk ihres Glieds:
K = 1 / (1 / k_g + 1 / (k c²)). Die Stange des Palettierers, ein 1 m langes Stahlrohr von ihren 8 kg, E A / L = 2,14e8 N/m an 0,3 m:
1,926e7 N m/rad neben einem Getriebe von 2e5 (das mitgelieferte hat 2,5e5), K = 197944,6 N m/rad, die Eigenfrequenz seines Strangs das 0,9948-Fache
(`the_parallelogram_rod_stretches_in_series_with_motor_threes_gearbox`). Der Dämpfer des Getriebes bleibt parallel zu K.

**Der auf der Stange wippende Unterarm** (`effects.bar_rocking`, im Auslieferungszustand aus, seit dem 22. November; damit ist die
Reihenfeder oben aus). Der Unterarm wippt auf der Feder der Stange als eigenes Gelenk r, passiv, nach den Gelenken der Motoren
(vor einer schwingenden Nutzlast): k c² hält es, `arm.bars_axial_damping_n_s_m` c_a dämpft es mit c_a c² (sein Verlust
`power.bar_rocking`, sein Winkel `bar.rocking`). Käme r nur zum Ellbogen hinzu, drehte die Kurbel mit dem Unterarm, und
die Spalten des Motorgelenks und von r in der Massenmatrix wären gleich: singulär. Also dreht r die URDF-Gelenke, wie es das
getragene Motorgelenk tut (seine Spalte von `arm.joint_coupling`: den Unterarm und das Handgelenk zurück, denn das eigene Waagerechthalten des Flanschs
ist starr), und die Kurbel, vor dem ersten Körper gelagert, den r bewegt, dreht allein mit dem Motorgelenk (`Arm::bodies` nimmt
sie aus den Körpern bei r = 0); allein ihre Trägheit unterscheidet die beiden, und eine Konfiguration ohne eine solche Kurbel wird abgelehnt.
An einer Wippe mit einem Motor (Kurbel 0,18 kg m², Unterarm und Stange 6,72 kg m² um den Drehpunkt) bei gehaltenem Motor sind die Eigenformen
die der zwei Massen von Hand, det(diag(k_g, k c²) − ω² [[I_c + I_f, I_f], [I_f, I_f]]) = 0: 26,96 Hz und 1676 Hz (die Kurbel
zwischen den Federn), auf 1e-6 (`the_rocking_forearm_rings_as_the_two_masses_by_hand`). In Ruhe gibt der Unterarm auf der
Stange um −h_r / (k c²) nach (`passive_rest`, durch Fixpunkt): am Palettierer mit senkrechtem Oberarm, waagerechtem Unterarm und Karton g (20 × 0,55 +
33 × 1,2 − 8 × 0,3) / 1,926e7 = 2,4542e-5 rad, auf 1e-6 (`the_palletisers_forearm_sags_on_its_rod_by_hand`); die Energie
bleibt starr und elastisch erhalten (1,0e-8 J von 2,8 mJ, 6,1e-9 J von 10,2 mJ), und die Verlustbilanz schließt
(`the_rocking_forearm_keeps_the_energy`). Das Wippen steht im Werkzeugraum in der Werkzeuglage (`Mechanism::passive_shift`: der
Flansch mit r abzüglich dem ohne; er steht in Ruhe 1,2 m × 2,45e-5 rad ≈ 29 µm tiefer, was `equilibrium` aus den Gelenken
herausnimmt, die es ausrechnet, die Lage liest sich also wie befohlen, `the_rocking_forearm_moves_the_tool_pose`). Die Stränge des
Planers und die gehaltenen Eigenformen eines Arms mit mehreren Motoren nehmen es frei als eigene Koordinate (der Strang des
tragenden Motors ist der der niedrigen Zweimassenform, 26,96 Hz und nicht die 27,10 Hz des gehaltenen Unterarms), und der Dämpfer
c_a c² der Stange steht in den Dämpfungszahlen der Eigenformen, φᵀCφ / (2 ω φᵀMφ) von Hand
(`an_arms_held_modes_and_trains_take_the_rocking_forearm_free`). Nicht darin: die gekoppelten Eigenformen der beidseitigen
Biegung der Glieder, die die passiven Gelenke noch halten.

**Ein Viergelenk ungleicher Glieder** (`arm.four_bar_*`, seit dem 22. November). Eine Schleife, die die URDF weglässt und deren
Stangen nicht zu einem Glied parallel bleiben: Ein Kurbelpunkt C an einem Glied treibt eine Koppel der Länge l_c zum Punkt T, den eine Schwinge der
Länge l_f von ihrem Lager F an einem anderen hält, in der Ebene rechtwinklig zu n. T aus dem Schluss der Schleife: d der Teil von
C − F in der Ebene, e = d / |d|, cos a = (l_f² + |d|² − l_c²) / (2 l_f |d|), T = F + l_f (cos a e ± sin a n × e). Die Raten aus
der Jacobi-Matrix der Schleife im System des Glieds mit dem Lager (das mit ω_g dreht): C bewegt sich dort mit c', die Schwinge dreht mit λ n mit
λ = (T − C) · c' / ((T − C) · (n × (T − F))), die Koppel mit μ n mit μ = (T'_rel − c') · (n × (T − C)) / l_c². Jede Stange ein
gleichmäßiger Stab; ihre Massenmatrix und ihre Geschwindigkeitsglieder nach Kanes Gleichungen wie die der parallelen Stangen (`bar_dynamics`), ihr Gewicht im
Potential. Am SCARA (Schwinge 0,12 m und 0,3 kg an Glied 1, Koppel 0,2 m und 0,5 kg ab 0,08 m außen an Glied 2) stimmt die
Massenmatrix über die Gelenke 1 und 2 in zwei Lagen auf 1e-7 mit der der geschlossenen Form überein, und die Energie bleibt erhalten
(`a_four_bar_of_unequal_links_closes_and_carries_its_bars_mass_by_hand`). An biegenden Gliedern (seit dem 22. November, vorher
abgelehnt): Die beiden Bolzen bewegen sich mit einer Form wie die Punkte ihrer Körper (am gebogenen Glied bei dessen Form), und die Stangen drehen, wie
die Jacobi-Matrix der Schleife sie bei diesen ausgelenkten Bolzen hat (`bar_field`; die Drehung des Bezugsglieds fällt heraus). Ihr Grenzfall, ein
Parallelogramm mit dem Lager auf der Achse des Gelenks 1, gibt die Eigenformen der beiden parallelen Stangen auf 1e-9; die Energie bleibt mit
rückwirkender Biegung erhalten (`a_four_bar_on_a_bending_link_has_the_parallelograms_modes_in_its_limit`). Die Massen der Formen werden
bei Gelenkwinkeln null genommen, ein Viergelenk, das dort in einem Totpunkt steht (flach oder offen), wird mit Biegung also abgelehnt.

**Biegende Glieder mit Stangen** (seit dem 22. November; vorher abgelehnt). Eine Stange, die an einem Körper vor einem gebogenen Glied gelagert ist
und mit einem Körper dahinter dreht (die Kurbel: am Turm gelagert, mit dem Unterarm drehend, über den Oberarm hinweg), gibt
die Drehung dieses Körpers von vor dem Glied vor: Die Biegung des Glieds in der Ebene seiner Gelenke (der Ebene, in der die Bolzen drehen) bewegt diesen Körper und
alles dahinter mit der Spitze, dreht sie aber nicht (`BentLink::held_from`; `field` gibt ihnen nur die Bewegung der Spitze, wie es
`field_rate` und die Verschiebung des Flanschs tun), sie zählen also mit ihrer Masse und nicht mit ihrer Drehträgheit, wie an einem
Kragarm mit Spitzenmasse und ohne Drehträgheit an der Spitze. Die Stangen haben eigene Felder (`bar_field`): Der Bolzen bewegt sich wie die
Punkte seines Körpers (am gebogenen Glied selbst bei der Form, wo er sitzt, `BentLink::shape_at`, hinter dem Gelenk
nichts), die Stange dreht wie der Körper, mit dem sie dreht; eine Stange, die mit dem gebogenen Glied dreht und dahinter gelagert ist (die Stange im engeren Sinn),
ist die dem Glied gegenüberliegende Seite des Parallelogramms und dreht mit dessen Sehne, w(1) d / L, sie schwenkt also um ihr anderes
Ende. Aus der Ebene der Gelenke heraus und in der Verdrillung halten die Bolzen nicht, und die Körper nehmen wie zuvor die Neigung der Spitze an. Der
Oberarm des Palettierers (Stahlrohr 150 × 10 mm, 25 kg) in seiner Ebene, einseitig: von Hand das Ritz-Paar von 25 kg mit
53 + 8/3 = 55,67 kg an der Spitze und den 2,2 kg m² der URDF (0,117 über denen der gleichmäßigen Stange), 52,9269 Hz, was die Eigenformen der Maschine geben; der exakte Kragarm nach Euler-Bernoulli,
eine gleichmäßige Stange, mit dieser Spitzenmasse und ohne Drehträgheit schwingt mit 52,9800 Hz (die exakte Eigenform allein 53,626 Hz,
+1,2 %); ohne die Stangen, der Unterarm mit der Neigung der Spitze drehend, 29,78 Hz (35,17 Hz mit der exakten Eigenform allein). Beidseitig bleibt die Energie mit Schwerkraft bis auf die Größenordnung des Integrators erhalten, 1,8e-8 J der 2,8 mJ, die ein Puls hineinsteckt, über 10 s (6,9e-9 J ohne die Stangen), die Anschläge der Gelenke ausgeschaltet. Mit eingeschalteten Anschlägen erreicht der schwingende Oberarm seinen Anschlag bei 0,9 rad, dessen Dämpfer innerhalb eines Schritts greift: Die Schritte, die auf einen Anschlag treffen, werden 16-mal feiner geteilt (`mech::STOP_SUBSTEPS`, `HardStop::met_within`: in einem Anschlag oder bei der Geschwindigkeit näher als zwei Schritte), 5,3e-9 J (`the_parallelogram_holds_the_forearm_against_the_upper_arms_bend`; vor dem 22. November 1,3e-5 J, in einem Schritt bei jedem Kontakt). Kein Standardzyklus trifft einen Anschlag, es wird also keiner geteilt.
Weggelassen: die eigene Steifigkeit der Schleife über das Halten der Drehung hinaus (Stange und Kurbel starr) und die allgemeine Geometrie einer Schleife: Die
Regel ist die des Parallelogramms (die Stange parallel zur Sehne des Glieds). Mit `effects.payload_swing` hängt die Nutzlast an einem Drehpunkt um zwei Achsen, zwei passive
Gelenke auf `arm.payload_swing_stiffness_nm_rad` und `_damping_nm_s_rad`.

## Moverstrecke

Quelle: [`machine-mover-track/src/lib.rs`](../../crates/machine-mover-track/src/lib.rs) (`mover-track`); die Strecke unter
[Mechanismen](mechanismen.md#mover-auf-geschlossener-strecke-machine-mover-track). Unabhängige Mover auf einer geschlossenen Schleife aus zwei
Geraden und zwei 180°-Kurven (konstanter Radius oder mit Klothoiden), jeder ein Gelenk von `chain::JointMachine` längs der
Mittellinie s (m), von den Spulen darunter in N und m getrieben wie die Linearmotorachse. Die Strecke liegt waagerecht: M = m je
Mover, keine weitere Kraft.

```text
k(s) = (θ(s + w/2) − θ(s − w/2)) / w                 die Krümmung über den Radstand w
guide load = √((F_a − m v² k)² + (m g)²)              Führungslast: Anziehung abzüglich Fliehkraft, und das Gewicht
Schwerpunkt e außen: Radius R + e, Querbeschleunigung v² k (1 + e k), Masse m (1 + e k)²
```

Über m v² k = F_a hebt der Mover ab (`mover.<k>.liftoff_ratio`). Der Strom eines Movers ist der seiner Kraft, I = F / k_t,
zuzüglich dessen, was die Sättigung zum Maximalstrom hin kostet (`DriveParams::current_for`), nach der Länge seiner Magnetplatte über jedem Segment
auf die Segmente darunter verteilt; der Kupferverlust R I² jedes Segments erwärmt es über einen Wärmewiderstand und eine
Zeitkonstante (`segment.temperature_rise`). Der Zyklus ist eine Kurvenscheibe (`track.cycle` "index" oder "flying") oder, mit `cam.run =
false`, die Abschnitte der Konfiguration.

**Eigenformen** (`Machine::modes`, `resonance_hz`, der der Input Shaper folgt): bei gehaltenen Motoren Körper und Nutzlast
jedes Movers an seiner Kupplung (`joint_elasticity`, die Steifigkeit k = 2e7 N/m des Getriebes im Auslieferungszustand) zur gehaltenen Platte,
sqrt(k / m (1 + e k̄)²) / 2π: 694,28 Hz am mitgelieferten Mover (1,051 kg), sein Dämpfungsgrad c ω / 2k; der Strang des
Planers (`Machine::trains`) ist derselbe, der Anteil der Last 1,051 / 1,251. Mit freier Platte ist die Zweimassenform
sqrt(k (1/m + 1/m_plate)) / 2π = 1736,39 Hz; bis zum 21. November gab eine Strecke mit einem Mover diese an (die
Eigenform der Kette für ein einzelnes Gelenk), während ihr Strang der gehaltene war (`the_movers_modes_are_the_held_two_mass_mode`).

**Impuls des Gestells** (für einen [nachgiebigen Grund](#nachgiebiger-grund); seit dem 21. November 2026, vorher keiner), in der Ebene der Strecke
(x längs der ersten Geraden, y quer, z nach oben): Körper und Nutzlast jedes Movers in seinem Schwerpunkt p(s) + e n(θ̄), θ̄ die
über den Radstand gemittelte Richtung (`Track::mean_heading`), deren Rate längs s die Krümmung k̄ ist, die die Dynamik nimmt,
er läuft also mit v t + e k̄ v längs θ̄ (v (1 + e k) auf einem konstanten Radius, wie seine Masse m (1 + e k)² es hat); die Magnetplatte,
der Rotor, auf der Mittellinie mit der Geschwindigkeit des Rotors, wie das Primärteil des Gelenkbaukastens. t ist die Richtung der Strecke und p(s) in
einer Kurve die kubische Linie durch die Punkte ihrer Tabelle längs t, das erste Moment bewegt sich also mit dem Impuls, und der Grund spürt
m v² / R einer Kurve gleichmäßig: 38,4037 N für 1,251 kg mit 2 m/s und R = 0,1303 m (`a_mover_pulls_the_base_evenly_through_a_curve`; bis zum
24. Dezember 2026 lief p(s) längs der Sehnen, und der Grund bekam den Zug in Stößen an den Punkten der Tabelle, die eine Auswertung zufällig traf
oder nicht). Ein Mover auf der zweiten Geraden mit 1,5 m/s:
−1,8765 N s längs x und d · 1,8765 N m s um z (d die Breite der Strecke); in einem Bogen konstanten Radius mit e = 35 mm, um
dessen Mitte 1,051 · 1,5 (R + e)² / R + 0,2 · 1,5 R = 0,36968 N m s (`the_frame_momentum_is_the_hand_calculated_one`).
Die Strecke liegt waagerecht: Das Gewicht leistet keine Arbeit, das erste Moment behält seine Höhe, und
`testkit::weight_is_at_the_first_moment` hat nichts zu beurteilen.

## Schneckenstufe (Maschinendateien)

Quelle: [`sim-netlist/src/worm.rs`](../../crates/sim-netlist/src/worm.rs) (`machine.worm` einer [Maschinendatei](maschinendateien.md)).
Eine Schnecke, die sich zurücktreiben lässt (Rückwirkungsgrad über 0), gibt das Moment t ihrer Feder weiter, wie es ein Getriebe tut: t η vorwärts, t
η_back⁻¹, solange die Last sie zurücktreibt, η aus der Ruhe über 0,5 W eingeblendet. Eine Schnecke mit einem Rückwirkungsgrad von 0 oder weniger hemmt sich
selbst und folgt in beiden Modellen ohne die Ausblendung dem Coulombschen Gesetz an ihrem Eingriff. Von o, dem, was das Rad aufnimmt, bremst der Eingriff
mit D = hinein − o von

```text
(1/η − 1) s o            auf der treibenden Flanke (s o > 0),     η = tan g / tan(g + p)
(1 − η_back) (−s o)       auf der durchziehenden (s o < 0),        η_back = tan(g − p) / tan g   (unter 0, wo g < p)
```

s das Vorzeichen ihrer Drehzahl, der Eingriff nimmt also nur Leistung auf. In Ruhe hält die Reibung alles zwischen den Werten der beiden
Flanken; eine selbsthemmende Schnecke hält ihre Last ohne Motormoment. Elastisch (`worm_drag`): o ist das Moment der Getriebefeder, der
Rotor bekommt die Bremskraft dazu, und unter 1e-3 rad/s des Rads (`STICK_SPEED`, das Band nach Karnopp) haftet sie, wobei die Bremskraft die Drehzahl
über 1 ms (`STICK_TIME_S`) innerhalb der Werte herausnimmt. Starr (`rigid_locking`): o wird neben den Beschleunigungen gelöst; auf
der durchziehenden Flanke, die mit einem schweren Rad keine eindeutige starre Lösung hat (Painlevé-Paradoxon), nimmt die Bremskraft ihre
Last aus dem Moment o_rest, das das Rad in Ruhe hält, wobei die größere der Bremskräfte beider Flanken sie verbindet, so dass die
Lösung eine einzige Antwort hat; eine Schnecke, die sich unter durchziehender Last ohne Motormoment bewegt, bremst mit (1 − η_back) o_rest,
hält an und haftet unter der Haftgeschwindigkeit.

## Nachgiebiger Grund

Quelle: [`sim-components/src/base.rs`](../../crates/sim-components/src/base.rs). Mit `effects.base_compliance` steht jede Maschine und jede Maschinendatei auf einem Grund, der nachgibt: ein starrer Körper auf Federn in bis zu sechs Richtungen, Verschiebung längs x, y, z und eine kleine Neigung um x, y, z durch `base.pivot_m`, im System der Werkzeuglage (x, y, z des Werkzeugs; das x der Schlitten längs ihrer Achse). Jede Richtung mit einer Steifigkeit über 0 ist ein Zustand d und seine Rate nach denen der Maschine:

```text
M d'' + 2 ζ sqrt(k M) d' + k d = L                          (je Richtung; M = base.mass_kg, oder base.inertia_*_kgm2 bei einer Neigung)
F = −dp/dt + m g + F_ext,   T = −dL/dt + c × g + r_ext × F_ext   (um den Ursprung; um den Drehpunkt T − P × F)
L = (F, T) − (F, T) in Ruhe in der Startlage
```

p und L sind Impuls und Drehimpuls von allem, was sich auf dem Grund bewegt (`Machine::frame_momentum`: Körper, Arme, der Drall von Rotoren und Riemenscheiben), m und c seine Masse und sein erstes Moment, F_ext eine Prozesskraft von einem Werkstück auf dem Boden; die Motoren drücken auf ihre Statoren, wie sie die Last drücken, der Grund bekommt dp/dt also zurück. dp/dt wird längs der eigenen Zustandsraten der Maschine genommen, durch zentrale Differenzen über ±1 µs. Was stehen bleibt, hebt sich gegen die Last der Startlage auf, bei der der Grund ausgerichtet wurde: Das Gewicht einer Maschine senkt ihn nicht, ihr nach außen fahrendes Gewicht schon. M ist alles, was mit dem Grund schwingt, die Maschine darauf eingeschlossen, die Eigenfrequenz einer Richtung ist also sqrt(k / M) / 2π (die Eigenformen führen sie auf, und `resonance_hz` nimmt für den Input Shaper die niedrigste, die das Werkzeug längs seiner ersten Achse bewegt).

Das Werkzeug fährt auf dem Grund mit, und das Werkstück steht auf dem Boden: Die Werkzeuglage ist die der Maschine plus die Bewegung des Grunds am Werkzeug, u + θ × (r − P) für die Achsen x, y, z und θ für die Drehungen (rx, ry, rz, c um z; `Machine::base_shift`); die Winkel der Motoren werden auf dem Grund gemessen und sehen sie nicht. In Ruhe steht die Maschine um die Auslenkung des Grunds unter ihrer Last versetzt, so dass das Werkzeug in seiner Lage ist. Die Szene bewegt sich als Ganzes um die Bewegung des Grunds am Werkzeug, überhöht. Signale `base.<x|y|z|rx|ry|rz>`.

Alles davon steht in einem Koordinatensystem: das Werkzeug an x, y und z seiner Lage (`Machine::tool_place`; eine Achse, die die Maschine nicht hat, auf 0), und Massen, Räder, Riemen, die äußere Kraft und der Drehpunkt dort, wo sie von da aus gesehen sind. Am T-Portal, die Spitze auf der Höhe z, liegt der Schwerpunkt der Z-Achse also bei z + `geometry.z_tool_drop_m` − `geometry.z_com_drop_m` (z + 0,4 m) und der Wagen, auf Höhe der Riemenscheiben, bei `z_tool_drop_m` (0,7 m); der Wagen der fliegenden Säge bei 0; die Arme des parallelen SCARA 0,12 m über dem höchsten Ort des Werkzeugs (0,32 m; wie gezeichnet, geschätzt). Eine Achse, die schräg steht, hat x längs und z quer zu sich. Wo ein Tisch der Maschine das Werkstück trägt (`machine.tcp` mit `table`), nimmt der Grund Werkzeug und Werkstück gleich mit: Seine Bewegung steht nicht in der Werkzeuglage, und eine Prozesskraft zwischen beiden ist keine von außen. Maschinendateien, deren gerade Achsen x, y und z nicht senkrecht zueinander stehen, haben kein solches System und bekommen keinen Grund. Keine Bilanz von Energie oder Impuls zeigt ein Teil in einem anderen System, darum vergleicht `crates/sim-machines/tests/base_frame.rs` für jede Maschine und Datei die Bewegung des Werkzeugs bei einer Neigung mit θ × (r − P), r dort, wo die Maschine die Kraft auf das Werkzeug und das vom Werkzeug Getragene hat. Bis zum 24. Dezember 2026 hatte das T-Portal die Kraft 0,4 m unter der Spitze, die Masse der Z-Achse 0,4 m zu tief, den Wagen bei 0,3 m und seinen Riemen bei 0; die Masse der Säge lag 0,35 m über ihrem Werkzeug, die Arme des parallelen SCARA bei 0, eine senkrechte Achse einer Maschinendatei drückte ihren Grund längs z, während der Grund das Werkzeug längs x bewegte, und der Schnitt des Messers hatte keinen Hebel um die Walze. Der Läufer eines Linearmotors fährt am Ort seines Schlittens mit (13 kg bei 0,2 m sind an der Linearmotorachse 0,52 kg m² um z; vorher ohne den Läufer, und der Läufer einer Maschinendatei fehlte im Impuls des Grundes ganz). Die 3D-Ansicht zeichnet den Werkzeugpunkt und seine Bahn auf dem bewegten Grund wie die Teile.

Prüfungen: Eine in Ruhe gehaltene Kraft verschiebt Grund und Werkzeug um F / k (Einzelachse, 50 N auf 2,5e6 N/m: 20 µm); nach einer Bewegung schwingt ein ungedämpfter Grund mit sqrt(k / M) / 2π (100 kg auf 2,5e6 N/m: 25,165 Hz, halbe Periode 19,869 ms, in der Position des Werkzeugs); der Impuls jeder Maschine ist die Rate ihres ersten Moments (`testkit::frame_momentum_moves_its_first_moment`). Beidseitig: Ein Schlitten (4 kg) an einer Feder (2e5 N/m) zu einem Grund von 200 kg auf 8e5 N/m schwingt in den Eigenformen des Zweimassensystems aus der geschlossenen Form, 10,057 Hz und 35,981 Hz, jede in ihrer Form (auf 1e-6 der Amplitude; einseitig schwingt der Grund mit 10,066 Hz, was der Schlitten auch tut); der Arm unter Schwerkraft auf einem Grund längs x, z und in der Neigung behält seine Energie (`testkit::energy_conservation`; ohne die Drehung der Schwerkraft durch die Neigung driftet sie um 0,32 %) und schließt die Verlustbilanz, und ebenso der H4 (einseitig driftet er um 4,5 %); am T-Portal gibt ein beidseitiger Grund längs X mit der Masse des Gestells und dem, was darauf fährt (30 + 11 kg und die 0,42 kg des Riemens), seiner Steifigkeit und Dämpfung die Bewegung der Gestellform (`effects.frame_compliance`) auf 5e-15 m bei einem Schwanken von 0,149 mm.

**Beidseitig** (`effects.base_reaction`, mit `base_compliance`; in jeder mitgelieferten Konfiguration aus). Ohne diesen Schalter ist die Kopplung einseitig: Die eigene Dynamik der Maschine spürt die Beschleunigung des Grunds nicht, die Motoren sehen das Schwanken weder in ihrem Schleppfehler noch halten sie dagegen, und die Energie des Grunds steht nicht in der Bilanz; exakt, wo der Grund viel schwerer ist als das, was sich auf ihm bewegt, oder die Regelung die Achsen steif an ihm hält. Mit ihm sind Grund und Maschine ein frei schwebendes System. Die Auslenkung x des Grunds ist die Verschiebung u seines Drehpunkts und seine Drehung um den Rotationsvektor θ, R = exp θ; ihre Raten in seinen eigenen Achsen sind ν = (V, W) = (Rᵀ u̇, J_r(θ) θ̇) = B ẋ. Der Impuls der Maschine ist linear in ihren Geschwindigkeiten v (den Zuständen, mit denen sich ihr Impuls bewegt und deren Änderung mehr als Geschwindigkeiten bewegt: Eine ausgeschaltete, auf null gehaltene Gestellform oder Werkzeugbiegung ist keine; in der Startlage bestimmt), P = A(q) v, linear und um den Drehpunkt, aus `Machine::frame_momentum` bei Einheitsgeschwindigkeiten. Ihre Massenmatrix über ihre Geschwindigkeiten ist die Hesse-Matrix ihrer kinetischen Energie, M = ∂²E/∂v², aus `Machine::energy` bei Einheitsgeschwindigkeiten (durch Polarisation: exakt, da E quadratisch in v ist). Die meisten Maschinen geben stattdessen M und viele auch A und das c unten aus einer Auswertung ihrer eigenen Dynamik (`Machine::speed_mass`, `Machine::speed_momenta`): dieselben Zahlen auf 1e-9, ein beidseitiger Lauf 10- bis 30-mal schneller. Mit I(q) der Masse, dem ersten Moment und der Trägheit der Maschine um den Drehpunkt (`FrameMomentum::inertia`) als 6 × 6-Matrix, q₀ der Startlage und M_B dem, was dort schwankt: `base.mass_kg` und `base.inertia_*_kgm2` um die Achsen, mit den eigenen Deviationsmomenten der Maschine bei q₀:

```text
T   = ½ νᵀ M_L ν + νᵀ A v + ½ vᵀ M v,      M_L(q) = M_B + I(q) − I(q₀),      (p, L) = M_L ν + A v
(ṗ + W × p,  L̇ + W × L + V × p) = die Dyname am Grund                          (Newton und Euler in den drehenden Achsen)
v̇   = v₀̇ + M⁻¹ (Aᵀ (w − ν̇) − c)            (v₀̇: die eigenen Beschleunigungen der Maschine)
w   = (Rᵀ g − g, 0)                         (die Drehung des Grunds dreht die Schwerkraft im System der Maschine)
c_k = ν · (dA_k/dt − ∂(A v)/∂q_k) − ½ ∂(νᵀ M_L ν)/∂q_k          (Coriolis und Fliehkraft, an der Geschwindigkeit k der Maschine)
Bᵀ N B ẍ = Bᵀ (L_m − Ṁ_L ν − (W × p, W × L + V × p) + A M⁻¹ (c − Aᵀ w) − N Ḃ ẋ) − K x − C ẋ,     N = M_L − A M⁻¹ Aᵀ
E_B = ½ νᵀ M_L ν + ν · P + ½ xᵀ K x − (m − m₀) g · u − g · (R − 1)(S − S₀)
```

L_m ist die einseitige Dyname längs der eigenen Raten der Maschine, ihr Gewicht um Rᵀ gedreht; d/dt geht längs der Bewegung der Maschine und ∂/∂q_k längs des Wegs, den eine Einheit der Geschwindigkeit k sie nimmt, beide mit zentralen Differenzen (eine Maschine, die c selbst gibt, nimmt die Trägheitskräfte der drehenden Achsen an jedem Körper, m (W × (V + W × c) + 2 W × ċ) und I (W × ω) + W × I ω + ω × I W + W × I W, längs dessen, was eine Einheit der Geschwindigkeit k mit ihm tut). Beide werden bei jeder Auswertung der Ableitungen gemeinsam gelöst, ohne Verzug. E_B steht in `Machine::energy` und in den Signalen `energy.kinetic`, `energy.elastic` und `energy.potential`; die Dämpfung ẋᵀ C ẋ ist das Signal `power.base`, abzüglich der Arbeit, die eine äußere Kraft (eine Prozesskraft) am bewegten Grund leistet, die Verlustbilanz schließt also mit eingeschaltetem Grund. `base.mass_kg` und `base.inertia_*_kgm2` enthalten auch die Maschine in ihrer Startlage: Was davon für den Grund selbst bleibt, muss ein Körper sein (M_B − I(q₀) positiv definit), sonst wird die Konfiguration abgelehnt, mit dem Schlüssel; bis zum 23. Dezember waren die 60 und 10 kg m² der mitgelieferten Arme weniger als die eigenen 79 und 7 des Arms (beim Palettierer 241 und 72), jetzt sind es 100 und 12 (260 und 80), ihre Steifigkeiten mit ihnen für dieselben 25 und 40 Hz. Wo ein Hindernis drücken kann (`effects.crash` mit Hindernissen), ist der Grund beidseitig, was immer `effects.base_reaction` sagt: Einseitig verschöbe der Druck den Grund, ohne dass die Maschine die Arbeit gibt, Energie aus dem Nichts (das T-Portal mit seiner Neigung federte so von einer Platte zurück).

Prüfungen: Ein freier Grund von 17 kg und der Arm darauf, ohne Schwerkraft, in eine Drehung um 0,6 rad um alle Achsen geworfen, behalten Impuls und Drehimpuls über dem Boden, aus den eigenen Orten der beiden Körper ausgerechnet, auf 1e-8 (ohne die Glieder des drehenden Grunds fehlten 15 %; `a_free_base_and_the_machine_on_it_keep_their_momentum`); ein auf einem drehenden Grund losgelassener Schlitten wird hinausgeschleudert und bremst ihn wie die Arme einer Eiskunstläuferin, ω = 20 / I(x) und v nach der Energie (`a_slider_flung_out_slows_the_turning_base_as_a_skaters_arms_do`). Das eigene M, A und c jeder Maschine und Maschinendatei gegen ihre Energie und ihren Impuls, mit jedem ihrer Effekte umgeschaltet (`a_machine_says_the_mass_matrix_its_energy_has`, `a_machine_says_what_a_turning_base_puts_on_its_speeds`), und das c eines Körpers gegen die Änderung seines Impulses (`a_turning_base_takes_the_change_of_a_bodys_momentum`). Eine Plattform an Seilen hat Drehungen im Raum unter ihren Geschwindigkeiten, keine Raten von Koordinaten: Bis zum 24. Dezember 2026 fehlte ihrem c der Teil W × p ihres eigenen Impulses.

Die Federn von `[base]` ziehen längs der eigenen Komponenten von x, was für eine kleine Neigung genau genug ist (die Steifigkeit eines wirklichen Grunds kennt man auf einige zehn Prozent). Das Gestell des T-Portals und der Maschinendateien (`frame_compliance`) ist der beidseitige Grund längs einer Achse, in Reihe mit diesem. Die Riementriebe der Maschinendateien zählen den Drall ihrer Riemenscheiben, Rotoren und Umlenkrollen um die Normale der Riemenebene (den des Rotors einer Spindel um deren Achse, gegen die Fahrt der Achse: siehe unten); der Schneckenmotor des Tischs dreht um die eigene Achse der Schnecke (`worm.motor_axis`), das T-Portal zählt den Drall seiner Umlenkrollen und den Drehimpuls seiner Riementrume (`idler_angular`, `belt_angular`); der Arm des Parallel-SCARA hat sein erstes Moment m c aus `mass.upper_arm_cg_m` (sein Gewicht liegt außerhalb der Ebene), die Rotoren der Kurbel- und Kurvenmaschinen drehen um −y mit ihrer Kurbel, Walze oder Scheibe (das Ritzel der Säge um y), und der Schnitt des Messers wirkt am Schnittpunkt.

Eine Spindel dreht gegen die Fahrt ihrer Mutter. Alle Spindeln gelten als rechtsgängig: Der Gang läuft durch (P φ / 2π, r cos φ, r sin φ), die am Drehen gehinderte Mutter trifft ihn unter einem festen Winkel, und ist die Welle um θ um +x gedreht, steht dort der Punkt, der bei φ₀ − θ war; die Mutter ist also bei −P θ / 2π. Eine Mutter, die auf stehender Welle dreht (Z des SCARA), hat denselben Sinn. Der Drehimpuls um die Achse ist −(J_r + J_s / i) ω_m, der Motorläufer mit seiner eigenen Drehzahl und die Spindel hinter dem Getriebe i mit 1 / i davon (`RotaryJoint::spin`; das Ritzel einer Zahnstange ebenso, + (J_r + J_p / i) ω_m um seine eigene Achse), an der Spindelachse, am Z der Arme und SCARAs, am Hub des Wafer-Handlers, an den Beinen von Hexapod und Tripod, an der Kniehebelpresse mit Spindel und an den Spindeln der Maschinendateien. Bis zum 24. Dezember 2026 war er längs der Fahrt gezählt, was das Vorzeichen des Reaktionsmoments um die Spindelachse umdrehte (und das von `effects.rotor_gyroscopic`). Von Hand bei 0,2 m/s und P = 0,02 m: −0,03651 N m s, hinter einem Getriebe von 3 −0,07169 N m s (`a_right_hand_screw_turns_against_its_carriage`).

Die Riementrume des T-Portals stehen, wo ihre Längen sie haben: die Klemme `geometry.span_min_m` über dem Ort der Z-Achse, die untere Umlenkrolle `span_min_m` und den Z-Hub, 0,65 m, darunter; X mit 2 m/s bei Z auf 0 gibt dem Riemen −0,0620 N m s um y, um die Höhe des Wagens genommen (`the_belt_hangs_as_deep_as_its_runs_are_long`). Auch im ersten Moment und in der Trägheit steht jedes Trum in seiner Mitte.

Die Zyklen der Standardkonfigurationen mit den mitgelieferten Schätzungen (`[base]` jeder Konfiguration): Grund aus → ein, einseitig → ein, beidseitig (`base_reaction`), Spitze des Schleppfehlers und Spitze des Fehlers im Verweilen (was das Prüfurteil zum Einschwingen beurteilt), m (rad, wo das Werkzeug eine Drehung ist oder die Gelenke sind). Jede Zeile gemessen am 27. Dezember 2026, mit den Teilen, mit denen die Maschinen ausgeliefert werden (fast alle Motoren mit ihrer Haltebremse); vorher, am 25. Dezember, mit dem Leerlaufmoment und dem Umkehrspiel der Getriebe, der Haftreibung der Motoren und den Stangen des D2 und des Lineardeltas als Stäben, und mit den Gliedern des drehenden Grunds, am 24. Dezember und davor am 15. November 2026, wiederholt am 17. November; nach den Modelländerungen vom November 2026 stichprobenweise am D3 (aus, einseitig), am T-Portal (aus) und an der Einzelachse (aus, beidseitig) geprüft, die bis zur dritten Stelle übereinstimmen, und am 21. November 2026 die Zeilen von T-Portal, Spindelachse, Zahnstangenachse, Parallel-SCARA und Hexapod (nach der Dämpfung von Spindel und Zahnstange, der Spindelsteifigkeit an der Mutter und dem Gewicht der Riementrume des T-Portals) und jede Zeile außer dem Sechsachsarm und dem Palettierer noch einmal am 26. November 2026 (diese beiden am 28. November) (`sim-cli analyze ID --set effects.friction_feedforward=false`, mit `--set effects.base_compliance=true` und dann `--set effects.base_reaction=true`); der H4 (sein Getriebe SP+ 100), der Rundtisch, der SCARA und der Sechsachsarm (mit der Kennlinie des Wellgetriebes des Gelenkbaukastens) noch einmal am 14. Dezember 2026; die beidseitigen Läufe dauerten 3- bis 10-mal so lange wie die einseitigen (der H4 161 s gegen 17 s, der SCARA 301 s gegen 34 s).

| Maschine | Grund | Spitze des Schleppfehlers aus → einseitig → beidseitig | Spitze im Verweilen aus → einseitig → beidseitig |
| --- | --- | --- | --- |
| D2 | 300 kg, 15/15/40 Hz | 9,978e-4 → 1,174e-3 → 1,167e-3 | 3,658e-4 → 3,759e-4 → 3,620e-4 |
| D3 | 300 kg, 15/15/40 Hz | 1,523e-3 → 1,658e-3 → 1,677e-3 | 3,136e-4 → 3,334e-4 → 3,200e-4 |
| D4 | 300 kg, 15/15/40 Hz | 3,228e-3 → 3,379e-3 → 3,410e-3 | 3,908e-4 → 3,743e-4 → 3,853e-4 |
| H4 | 300 kg, 15/15/40 Hz | 1,851e-3 → 2,111e-3 → 2,121e-3 | 3,536e-4 → 3,743e-4 → 3,345e-4 |
| H4, seine Drehung c (rad) | | 1,742e-2 → 1,742e-2 → 1,668e-2 | 3,131e-3 → 3,131e-3 → 2,970e-3 |
| Lineardelta | 300 kg, 15/15/40 Hz | 6,296e-4 → 6,470e-4 → 6,107e-4 | 4,863e-5 → 7,890e-5 → 5,663e-5 |
| Parallel-SCARA | 300 kg, 15/15/40 Hz | 9,842e-4 → 1,194e-3 → 1,293e-3 | 3,277e-4 → 5,837e-4 → 3,560e-4 |
| T-Portal | 150 kg, 20/20/50 Hz | 2,731e-4 → 3,445e-4 → 3,069e-4 | 1,141e-4 → 1,158e-4 → 1,145e-4 |
| Einzelachse | 100 kg, 25 Hz längs x | 1,337e-4 → 1,358e-4 → 1,360e-4 | 3,394e-5 → 3,914e-5 → 3,812e-5 |
| Spindelachse | 100 kg, 25 Hz längs x | 7,684e-5 → 1,725e-4 → 1,861e-4 | 4,246e-5 → 1,159e-4 → 9,827e-5 |
| Zahnstangenachse | 100 kg, 25 Hz längs x | 9,537e-5 → 3,688e-4 → 3,410e-4 | 6,227e-5 → 1,564e-4 → 8,711e-5 |
| Linearmotorachse | 100 kg, 25 Hz längs x | 5,019e-5 → 2,288e-4 → 2,922e-4 | 2,756e-5 → 1,238e-4 → 1,319e-4 |
| Rundtisch (rad) | 20 kg m², 30 Hz Verdrehung | 1,224e-3 → 1,459e-3 → 1,417e-3 | 4,272e-5 → 6,133e-5 → 5,198e-5 |
| SCARA (rad, Gelenke) | 30 kg m² Neigungen, 5 Verdrehung | 1,161e-3 → 1,161e-3 → 1,195e-3 | 2,256e-4 → 2,256e-4 → 2,351e-4 |
| Sechsachsarm (rad, Gelenke) | 100 kg m² Neigungen, 12 Verdrehung | 3,242e-3 → 3,242e-3 → 3,301e-3 | 1,451e-3 → 1,451e-3 → 1,451e-3 |
| Palettierer (m) | 260 kg m² Neigungen, 80 Verdrehung | 2,281e-3 → 2,581e-3 → 2,574e-3 | 1,593e-3 → 1,716e-3 → 1,706e-3 |
| Schubkurbel, Rotationsmesser, fliegende Säge, Kurvenscheibe | 20 kg m², 30 Hz Verdrehung um z | unverändert (4,434e-3 rad, 10,86e-3 rad, 3,100e-4 m, 3,877e-4 rad aus; einseitig und beidseitig gleich) | unverändert |
| Hexapod | 150 kg, 20/20/50 Hz | 3,352e-5 → 1,569e-4 → 1,621e-4 | 2,118e-5 → 4,367e-5 → 4,906e-5 |
| Ebener Seilroboter | 20 kg m², 30 Hz Verdrehung um z | 7,356e-4, unverändert | 1,563e-4, unverändert |
| Räumlicher Seilroboter, seine Drehung (rad) | wie der ebene | 1,676e-3 → 1,677e-3 → 1,680e-3 (Ort 2,590e-4 m unverändert) | 5,077e-4 → 5,115e-4 → 5,244e-4 (Ort 3,163e-5 → 3,172e-5 → 3,232e-5 m) |

Der Fehler der Deltas im Verweilen ist ihr eigenes Einschwingen, das die 0,1 mm Schwanken des Grunds in der Phase verschiebt; der Schleppfehler des T-Portals wächst einseitig um 26 %, da seine Querfahrt das Gestell längs x schiebt, und beidseitig um 12 %, wo die Antriebe den Wagen gegen das Schwanken des Gestells halten. Die Achsen auf ihrem Bett (25 Hz) spüren es am meisten: Einseitig steht das Schwanken des Betts ganz im Fehler des Werkzeugs, beidseitig ist der Fehler der Zahnstangenachse im Verweilen um 44 % kleiner, da ihr Antrieb den Schlitten über dem bewegten Bett still hält. Wo das Werkzeug die Gelenke sind (SCARA, Sechsachsarm), bewegt der einseitige Grund nichts (`base_shift`), und nur der beidseitige zeigt sich, in den Motoren. Der Sechsachsarm und der Palettierer wurden bis zum 23. Dezember beidseitig abgelehnt, da die eingestellte Trägheit ihres Sockels kleiner war als die eigene des Arms; mit der angehobenen verschiebt der Grund ihre Fehler um bis zu 13 %. Der Grund der Kurbel- und Kurvenmaschinen dreht nur um z, und ihre Bewegung liegt in der x-z-Ebene: Er bewegt sich nicht. Der beidseitige Zyklus des Hexapods (elastische Beine), am 15. November nach 20 Minuten abgebrochen, lief am 17. November.

## Bewegungssteuerung

Quelle: [`control.rs`](../../crates/sim-components/src/control.rs).

Die Steuerung plant in Werkzeugkoordinaten und führt je Motor einen Antrieb. In jedem Profiltakt:

1. Die laufende Bewegung gibt Lage-, Geschwindigkeits- und Beschleunigungssollwerte je Werkzeugachse: eine Punkt-zu-Punkt-Bewegung, der Zyklus, eine Trajektorie oder ein interpolierter externer Sollwert.
2. Der [Input Shaper](#input-shaper) verteilt sie über die Zeit, falls eingeschaltet.
3. Die inverse Transformation gibt die Lagesollwerte der Motoren. Drehzahl- und Beschleunigungssollwerte der Motoren sind die inverse Transformation längs des Plans einen Augenblick voraus und zurück (erste und zweite zentrale Differenz, siehe [Feininterpolation](#feininterpolation-und-vorsteuerung)).
4. Das starre Modell der Maschine gibt die Momentenvorsteuerung für Solllage, -geschwindigkeit und -beschleunigung, oder die konstante Trägheit jedes Motors mal seine Beschleunigung (`drive.torque_feedforward_model`).
5. Mit `effects.fieldbus_delay` bekommen die Antriebe, was vor `profile.fieldbus_delay_cycles` Takten gerechnet wurde. Mit `effects.fieldbus_jitter` braucht jedes Telegramm j Takte mehr, j je Telegramm gleichverteilt von 0 bis `profile.fieldbus_jitter_cycles` gezogen (pseudozufällig aus `drive.noise_seed`, eine eigene Folge, jeder Lauf ist also derselbe), und die Antriebe nehmen das neueste eingetroffene Telegramm: Ein verspätetes lässt ihnen das vorige, das sie mit dessen Geschwindigkeit und Beschleunigung fortführen (die Zeit seit dem Sollwert läuft weiter, der extrapolierte Sollwert steht also nicht einen Takt still und springt dann um zwei), und Telegramme treffen nie in falscher Reihenfolge ein. Mit N Takten Jitter ist das benutzte Telegramm mit der Wahrscheinlichkeit Π_{k=0..i} (N − k) / (N + 1) um mehr als i Takte älter als die Verzögerung: N = 1 gibt 0 oder 1 Takt, je zur Hälfte.

Die Sollwertsignale und der Bahnfehler der Analyse sind die der Steuerung, vor der Feldbusverzögerung. Die Signale `axis.<id>.position_setpoint`, `.velocity_setpoint` und `.acceleration_setpoint` sind die vom letzten Profiltakt gesetzten, bis zum nächsten gehalten; `setpoint_age` ist, wie lange das bei der Abtastung her war (0 bis ein Profiltakt).

### Lagefehler des Werkzeugs

Der Lagefehler des Werkzeugs ist der Plan im Augenblick der Abtastung abzüglich dessen, wo das Werkzeug steht, die Länge über die Achsen in m (die Achsen in rad getrennt, in rad): je Achse p + (v + a t / 2) t − x, mit p, v, a den gehaltenen Sollwerten oben, t = `setpoint_age` und x = `axis.<id>.position` (das Werkzeug, wie die Maschine es hat: Riemendehnung, Durchbiegung und Gestellverformung eingeschlossen, anders als der geberseitige `following_error` der Antriebe). Der Plan ist der der Steuerung, nach dem Shaper und vor der Feldbusverzögerung, eine Feldbusverzögerung ist also Teil des Fehlers. Er ist die „Tool position error, peak“ der Analyse (`tracking_error_peak_m`, `Controller::plan_now` bei jeder Abtastung des Durchlaufs), die Laufzahl, die Bahnfärbung und das Diagramm im Reiter Ansichten der Desktop-App (`charts::axis_errors`, aus den Spalten des Laufs) und das Diagramm des Berichts. Nicht gegen den für den Takt gehaltenen Sollwert: Das rechnete das Werkzeug bei Fahrt um bis zu den Weg eines Takts daneben, 0,79 mm bei 1 m/s mit dem Profiltakt von 1 ms des T-Portals, wo der Fehler 0,18 mm beträgt. Einer Laufdatei ohne `setpoint_age` (vor dem Signal aufgezeichnet) wird das Alter aus ihrer eigenen Zeitfolge ausgerechnet (`charts::setpoint_age_of`): Der Profiltakt T ist die kürzeste Zeit zwischen Abtastungen mit verschiedenen Achssollwerten (die Abtastperiode, wo sie sich bei jeder Abtastung unterscheiden), die Steuerung setzt sie bei jedem Vielfachen von T der Simulationszeit nach der Abtastung dieses Augenblicks, das Alter bei t > 0 ist also t abzüglich des letzten Vielfachen von T davor, in (0, T]. Eine Datei, die mit einem Mehrfachen ihres Profiltakts abgetastet ist, enthält den Takt nicht und liest ihn als ihre Abtastperiode. Tests: `the_tool_error_is_one_number_in_the_run_the_chart_and_the_analysis` (sim-app), `a_run_file_without_the_setpoint_age_has_it_from_its_timing` (sim-machines, das T-Portal alle 1 und 0,25 ms abgetastet: das Alter auf 1e-13 s gleich dem aufgezeichneten, der Fehler derselbe; gegen den gehaltenen las er 0,446 statt 0,082 mm), `the_setpoint_age_of_a_run_without_it_follows_from_its_timing`.

| Befehl | Verhalten |
| --- | --- |
| Bewegen | Synchronisierte Punkt-zu-Punkt-Bewegung. Abgelehnt, solange eine Bewegung läuft oder außerhalb der Hübe |
| Zyklus | Fährt die konfigurierten Abschnitte der Reihe nach, wiederholend. Bei der Ankunft schaltet die Nutzlast auf den Zustand des Abschnitts, und die Verweilzeit läuft. Mit `effects.gripper_time` verweilt ein Abschnitt, der den Zustand des Greifers ändert, mindestens dessen Schließ- oder Öffnungszeit (in ganzen Profiltakten), und die Maschine übernimmt (gibt ab) die Masse der Nutzlast linear über diese Zeit, wobei der Greifer hält, wenn sie um ist (siehe „Greifer“ unten). Mit Input Shaping ist ein Abschnitt mit Verweilzeit oder Greiferaktion angekommen, wenn es der geformte Sollwert ist |
| Stopp | Beendet den laufenden Abschnitt und bleibt dann stehen. Eine Schnellstopprampe gibt es nicht |
| Sollwert (SPS) | Lineare Interpolation vom jetzigen zum neuen Sollwert über `profile.setpoint_interval_s`, gezählt ab dem Profiltakt, in dem der Sollwert kam, so dass einem Strom von einem Sollwert je Intervall ohne Pause gefolgt wird. Der Geschwindigkeitssollwert ist der der Interpolation, bis einschließlich des Takts der Ankunft; der Beschleunigungssollwert ist 0. Ein Sollwert, der weiter vom letzten liegt, als die Achse in einem Intervall mit ihrer Geschwindigkeitsgrenze fährt, wird abgelehnt |
| Trajektorie | Lagen zu Zeiten. Ein kubischer Spline durch die Punkte mit stetiger Beschleunigung (C2, `profile.trajectory_spline = "c2"`), an beiden Enden in Ruhe: Die Geschwindigkeiten in den Punkten lösen m_{i−1}/h + 2 m_i (1/h + 1/h′) + m_{i+1}/h′ = 3 ((p_i − p_{i−1})/h² + (p_{i+1} − p_i)/h′²), h und h′ die Abstände vor und nach Punkt i (ein tridiagonales System). Mit `"hermite"` wie vor dem 14. November 2026: die Geschwindigkeit in jedem Punkt die Steigung zwischen seinen Nachbarn (von fünf, wo sie gleichen Abstand haben), wobei die Beschleunigung in jedem Punkt springt. Lagen bis `Machine::setpoint_slack` jenseits des Fahrbereichs werden genommen (als Vorgabe 0,1 mm; einige Maschinen setzen einen eigenen Wert, darunter der Delta H4, der Waferroboter und die Seilroboter das, was sich ihre Getriebe in Ruhe irgendwo im Bereich verdrehen können, und der Kran die Dehnung des längsten Seils durch die Nutzlast plus 0,1 mm): Der Sollwert einer ruhenden Maschine ist, wo ihre Motoren stehen, und das liegt am Ende eines Hubs einige hundertstel Millimeter dahinter. Lagen einer geplanten Bahn, die die Rundung (um weniger als einen Nanometer) aus dem Bereich bringt, werden auf dessen Ende gesetzt |
| Sperren / Freigeben | Antriebe aus: Die laufende Bewegung wird verworfen. Jeder andere Befehl wird bis zur Freigabe abgelehnt |

**Greifer** (`effects.gripper_time`, `[gripper]`, `crates/sim-components/src/gripper.rs`). Backen (`kind = "mechanical"`) schließen in `close_s` und öffnen in `open_s`. Ein Vakuumgreifer (`kind = "vacuum"`): Der Erzeuger mit dem Saugstrom Q evakuiert den Sauger vom Volumen V als Verzögerung erster Ordnung auf sein Vakuum p_v zu, Δp(t) = p_v (1 − e^(−tQ/V)), und das Teil ist gegriffen, wenn der Vakuumschalter p_hold sieht: t_grip = V/Q · ln(p_v / (p_v − p_hold)). Mit Q_vent belüftet lässt er bei p_release los: t_release = V/Q_vent · ln(p_v / p_release). Der Sauger der Fläche A hält längs seiner Achse A · p_hold. Solange der Zyklus für diese Zeit beim Aufnehmen oder Ablegen steht, beurteilt das Prüfurteil zum Einschwingen ihn wie zuvor (die zweite Hälfte der Verweilzeit, die nun mindestens die Zeit des Greifers dauert).

Die Übernahme (`Controller::payload_share`, `Machine::set_payload_share`): Über die Zeit T des Greifers (seine Schließ- oder Öffnungszeit, in ganzen Profiltakten) trägt die Maschine beim Greifen den Anteil s(t) = t / T der Nutzlastmasse und beim Loslassen 1 − t / T, t ab der Ankunft, in jedem Grundschritt ausgewertet; ihr Gewicht, ihre Trägheit und das starre Modell der Vorsteuerung mit ihm. Das Signal `payload` ist dieser Anteil. Eine Aufnahme, die die Maschine dort, wo ihr Werkzeug steht, ablehnt (`Machine::refuses_pick`: die Unterflasche des Krans innerhalb der Nutzlast), wird abgelehnt, wenn der Greifer zu schließen beginnt, bevor sie etwas davon trägt, und der Greifer hält an (`a_pick_with_the_gripper_time_is_refused_as_the_gripper_starts_to_close`). Wo die Maschine die Last mit einem Hub ablegt oder aufnimmt (die Plattform des Scherenhubtischs, die sich auf die Auflage ihrer Last setzt und von ihr abhebt), geht die Last von der Auflage auf die Maschine über, wie die Steifigkeiten von Auflage und Maschine sie sich teilen, über eine Zeit und nicht in einem Grundschritt, und die Rampe steht dafür. Wo Backen oder ein Sauger ein Teil von einer festen Auflage nehmen, trägt die Auflage das Gewicht des Teils, bis die Maschine es abhebt: Das Greifen selbst nimmt kein Gewicht, und die Rampe über die Schließzeit ist dort eine Wahl zur Glättung, nicht die Physik, die das Gewicht mit dem Beginn des Hebens übergäbe. In beiden Fällen: Als Sprung ließen die 200 kg auf dem Scherenhubtisch das Getriebe innerhalb eines Schritts von 15,6 µs von 31,2 auf 37,1 N m schwingen, und die Spitze, die das Prüfurteil sah, hing davon ab, ob die Abtastung eines Grundschritts diese Zacke traf (35,94 / 36,96 N m bei 62,5 / 31,25 µs). Die Gerade ist die einfachste stetige Form; die Steifigkeit der Auflage, die die wirkliche Kurve gibt, ist nicht modelliert (die des Griffs ist es mit `effects.gripper_dynamics`: [Der Greifer als bewegter Körper](#der-greifer-als-bewegter-körper)). Die Energie, die der Anteil bringt oder nimmt, wird bei jedem Schritt in der Zeile der Nutzlast der Bilanz gebucht. Maschinen, deren Nutzlast keine einfache Masse ist (das Anschlagseil des Brückenkrans, das Schwingen am Gelenkarm), nehmen sie als Sprung, wenn der Greifer fertig ist. Tests: `the_scissor_lift_takes_its_load_over_linearly_over_the_gripper_time`, `the_scissor_lifts_budget_closes_while_the_load_is_taken_over` (machine_file_linkage), `every_machine_with_a_payload_mass_carries_the_share_taken_over` (effects).

Das Prüfurteil `gripper-hold` (nicht beurteilt und als nie gehalten genannt, wo der Lauf das Teil nie gehalten hat; Vakuumgreifer, mit `ratings.gripper_safety_factor` S): Der Sauger sitzt oben auf dem Teil, seine Achse senkrecht. Das gehaltene Teil der Masse m (die Nutzlast) zieht bei der Beschleunigung a des Werkzeugs mit m (a_z + g) vom Sauger ab und schiebt mit m |a_xy| zur Seite, was der Sauger durch Reibung μ (`gripper.friction_coefficient`) auf dem hält, was der Zug von seiner Kraft übrig lässt; es rutscht, wenn m |a_xy| > μ (A p_hold − m (a_z + g)). Das Prüfurteil beurteilt das Höchste, was das Teil über den gemessenen Durchlauf verlangt, m (a_z + g) + m |a_xy| / μ, gegen A p_hold / S. Die Beschleunigung ist die des Werkzeugs längs seiner Achsen x, y, z (in m), aus seiner im Abstand einer Millisekunde abgetasteten Geschwindigkeit, solange der Greifer hält und nicht arbeitet; eine Maschine ohne solche Achsen wird nicht beurteilt. Der Optimierer beurteilt es wie jedes andere Prüfurteil. Tests: `the_vacuum_gripper_takes_the_hand_calculated_times_and_holds_area_times_pressure`, `the_part_asks_the_hold_exactly_at_the_hand_calculated_slip_acceleration` (gripper.rs); `the_gripper_time_lengthens_the_dwells_and_moves_the_payload_switch_by_hand`, `the_gripper_hold_judges_the_held_part_against_the_cup_and_the_optimiser_keeps_to_it` (Einzelachse).

Der Sollwert der Steuerung beginnt, wo die Motoren stehen, einige Mikrometer neben der konfigurierten Startlage (Riemendehnung und Getriebeverdrehung unter Last), der erste Schritt hat also keinen Ruck.

Der Schleppfehler je Werkzeugachse (Signal `axis.<id>.following_error`) sind die mit der direkten Transformation umgerechneten Schleppfehler der Motoren. Er ist eine geberseitige Zahl und sieht weder die Riemendehnung noch das geneigte Werkzeug, es sei denn, die Lageregler schließen über lastseitige Messsysteme (`effects.load_encoder`).

**Prüfung der Achsgrenzen gegen die Motorgrenzen.** Beim Übernehmen einer Konfiguration, für jede Kombination der Achsrichtungen in der Mitte des Arbeitsbereichs: die Motordrehzahl bei den Geschwindigkeitsgrenzen der Achsen gegen `drive.rated_speed_rad_s` und das Vorsteuermoment bei den Beschleunigungsgrenzen der Achsen gegen `drive.peak_torque_nm`. Eine Diagonalfahrt belastet einen Motor mit beiden Achsen. Verletzungen werden gemeldet, nicht erzwungen.

## Profilgenerator

Quelle: [`profile.rs`](../../crates/sim-components/src/profile.rs).

Eine ruckbegrenzte S-Kurve aus sieben Abschnitten von Ruhe zu Ruhe: Ruck auf, konstante Beschleunigung, Ruck ab, Konstantfahrt und das Spiegelbild. Mit den Grenzen v, a, j:

```text
t_j = a / j,  t_a = v/a − a/j         wenn v · j ≥ a²      (Beschleunigungsgrenze erreicht)
t_j = sqrt(v / j),  t_a = 0           sonst
```

Reicht der Weg nicht, um die Geschwindigkeit der Konstantfahrt zu erreichen, wird die Spitzengeschwindigkeit gesenkt: Die Phase konstanter Beschleunigung wird verkürzt und fällt bei sehr kurzen Bewegungen weg (t_j = cbrt(d / 2j)).

Eine Bewegung mehrerer Achsen ist ein einziges Profil, das eine Gerade von 0 bis 1 durchläuft. Seine Grenzen sind die engsten aller bewegten Achsen (Grenze / |Weg|), alle Achsen beginnen und enden also gemeinsam, und keine überschreitet ihre eigenen Grenzen.

**Formen** (`profile.shape` oder `shape` eines `[[cycle.segment]]`):

| Form | Gesetz | Spitzen über einen Weg h in T |
|---|---|---|
| `s-curve` | sieben Abschnitte (oben) | die Grenzen |
| `sin2` | Geschwindigkeit v·sin²(π t / (2 T_r)) über jede Rampe von T_r, dazwischen Konstantfahrt (Bestehorn) | a = (π/2) v / T_r in der Mitte der Rampe, Ruck (π²/2) v / T_r² an ihren Enden; T_r = max(π v / (2a), π sqrt(v / (2j))) |
| `poly345` | s = h (10u³ − 15u⁴ + 6u⁵), u = t / T (VDI 2143), keine Konstantfahrt | v 1,875 h/T, a 5,7735 h/T², Ruck 60 h/T³ (an den Enden) |
| `poly4567` | s = h (35u⁴ − 84u⁵ + 70u⁶ − 20u⁷), keine Konstantfahrt | v 2,1875 h/T, a 7,5132 h/T², Ruck 52,5 h/T³ (an den Enden null) |

Ein Polynomgesetz nimmt das kürzeste T, das alle drei Spitzen einhält: T = max(c_v h/v, sqrt(c_a h/a), cbrt(c_j h/j)).

**Eigenes Bremsen**: Mit `profile.deceleration_ratio` unter 1 hat die Bremsrampe diesen Anteil der Beschleunigungsgrenzen; S-Kurve und sin² beschleunigen dann auf einer Rampe und bremsen auf einer anderen, jede die kürzeste innerhalb ihrer Grenze, und die Geschwindigkeit der Konstantfahrt ist die Grenze, wo beide Rampen in den Weg passen, sonst die Geschwindigkeit, bei der sie ihn allein zurücklegen (Bisektion: Sie legen v (T_up(v) + T_down(v)) / 2 zurück). Ein Polynomgesetz hält die niedrigere der beiden ein. Mit dem Verhältnis 1 ist die S-Kurve die geschlossene Form oben.

**Schwerkraft** (`profile.vertical_axis`, `up_acceleration_ratio`): Die hebende Achse hat für eine Beschleunigung nach oben diesen Anteil ihrer Beschleunigungsgrenze. Beim Anfahren beschleunigt jede Achse auf ihr Ziel zu, beim Bremsen von ihm weg; eine Bewegung nach oben fährt also innerhalb der gesenkten Grenze an und bremst (beschleunigt nach unten) innerhalb der vollen, eine nach unten umgekehrt.

**Zeitstreckung** (`Profile::stretched`): Ein auf das k-Fache seiner kürzesten Dauer gestrecktes Profil hat dieselbe Form mit den Grenzen v/k, a/k², j/k³, für einen Planer, der Bewegungen auf eine Dauer synchronisiert.

## Programme: G-Code und Roboterprogramme

Quelle: [`program.rs`](../../crates/sim-components/src/program.rs). `sim-cli run|analyze --path FILE` und das Bahnfeld der App lesen eine Datei nach ihrer Endung in Bahnstücke (Geraden und Bögen, `path::Piece`) für den Bahnplaner unten: `.nc`, `.ngc`, `.gcode`, `.g`, `.cnc`, `.tap` als G-Code, `.src` als KUKA KRL, `.mod` und `.prg` als ABB RAPID, eine Datei mit Zeilen, die mit `MoveL`, `MoveJ`, `MoveC` beginnen, als Roboterbewegungen in CSV und alles andere als Bahndatei. Die Teilmengen und was mit seiner Zeile abgelehnt wird, stehen im [Benutzerhandbuch](benutzerhandbuch.md#programme-g-code-und-roboterprogramme).

- **Bögen**: G2/G3 in der Ebene von G17 (X, Y), G18 (Z, X) oder G19 (Y, Z), im Uhrzeigersinn von der Plusseite der Normalen (Z, Y, X) gesehen. Die Mitte ist der Anfang plus I, J, K oder kommt aus R: auf der Mittelsenkrechten der Sehne bei sqrt(R² − d²/4) von deren Mitte, bei G2 mit R > 0 (dem kürzeren Bogen) rechts der Sehne, mit R < 0 links. Anfang und Ende müssen auf 1e-4 des Radius (und 1 µm) gleich weit von der Mitte liegen. Die Richtung wird nach der Orientierung der Achsen der Ebene unter denen der Maschine in die des Planers umgesetzt (`cw` mit der ersten Achse nach rechts und der zweiten nach oben bei zwei Achsen; von +z, -y oder +x bei dreien). Die Normale der Ebene geht mit dem Bogen mit (`Piece::Arc::plane`, aus G17/G18/G19 nach der Position, aus den drei Punkten eines MoveC oder CIRC): Bei drei Achsen oder mehr liegt ein Halbkreis, dessen Ende seinem Anfang gegenüberliegt, in dieser Ebene, wo Anfang, Ende und Mitte allein sie offen lassen; ein Stück ohne Ebene nimmt die erste der Ebenen x-y, x-z und y-z, die den Radius des Anfangs enthält.
- **MoveC und CIRC**: der Kreis durch Anfang, Hilfspunkt und Ende, seine Mitte s + ((|u|² w − |w|² u) × n) / (2 |n|²) mit u = via − s, w = end − s, n = u × w; die Richtung nach n gegen die Blickseite des Planers.
- **Vorschübe**: Jede Bewegung hat die Geschwindigkeit längs der Bahn, auf die sie begrenzt ist (G1/G2/G3 mit F je Minute, in Längeneinheiten, in Grad bei einem Satz, der nur Drehachsen bewegt, und bei einem Satz mit beiden setzt der Weg der Linearachsen mit F die Zeit, und die Drehachsen folgen darin, `G1 C90 F3600` dauert also 1,5 s und `G1 X10 C90 F600` 1 s; G2/G3 mit I, J, K und ohne Ende ist ein Vollkreis, als drei Bögen von 120 Grad geplant; bei RAPID dessen Geschwindigkeit, `v100` in mm/s oder die TCP-Geschwindigkeit eines speeddata; bei KRL `$VEL.CP` in m/s für LIN und CIRC); die Lesart von F ist die der Siemens SINUMERIK mit ihrer voreingestellten FGROUP (die Geometrieachsen; Fanucs Zählung von Grad wie mm in einem gemischten Satz ist nicht übernommen, keine Primärquelle). Ein Lauf wird innerhalb der Achsgrenzen geplant, wobei die Bahngeschwindigkeit jedes Stücks auf dessen eigenen Vorschub begrenzt ist (`path::plan_feeds`: Die Geschwindigkeitsgrenze jedes Stücks und die Geschwindigkeit, für die seine Übergangskurven bemessen sind, nicht höher als sein Vorschub). In G-Code ist F modal, und die Bewegungen zwischen zwei G0 sind ein Lauf, ein von Satz zu Satz wechselnder Vorschub ändert die Grenze also ohne Halt (`F600 G1 X10`, `F1200 G1 X20`, `F600 G1 X30` fahren 10 mm mit 10 mm/s, 10 mm mit 20 mm/s, 10 mm mit 10 mm/s; die Übergänge werden mit dem niedrigeren Vorschub durchfahren, und über den Wechsel wird weder eine Ecke verrundet noch eine Übergangskurve gelegt); eine Ecke hält die Bahn an wie ohne Vorschub. Ein KRL- oder RAPID-Lauf folgt der Geschwindigkeit, mit der er gelesen wurde, und die Läufe folgen mit einem Halt dazwischen aufeinander; G0, `vmax`, PTP und die Roboter-CSV fahren an den Grenzen der Achsen, mit `--time-optimal` so schnell, wie es die Motoren erlauben. Vor dem 14. November begrenzte der Vorschub jede Achse, und eine Diagonale fuhr bis zu sqrt 2 schneller. An einem Arm im Werkzeugraum (Achsen x, y, z, rx, ry, rz) ist die Geschwindigkeit eines Roboterprogramms die des Werkzeugmittelpunkts, allein der Position, und die Umorientierung hat ihre eigene Grenze, `program.orientation_speed_rad_s` (Vorgabe 500 Grad je Sekunde, der Standardwert von RAPIDs `v_ori`; RAPIDs eigenes `v_ori` im speeddata und KRLs `$VEL.ORI1` werden nicht gelesen): Eine Bewegung dauert so lange wie das Längere aus dem Weg des Werkzeugmittelpunkts (bei CIRC oder MoveC längs des Bogens) durch seine Geschwindigkeit und dem Winkel zwischen ihren beiden Orientierungen durch jene Rate, und ihre Grenze längs der Bahn, deren Länge die Radiant des Rotationsvektors mit den Metern zählt, ist diese Länge durch diese Zeit (`program::tcp_cap`); eine Bewegung, die nur umorientiert, fährt mit der Rate. G-Code behält seine Vorschubregel. Die Orientierung geht auf Geraden wie auf Bögen nach Slerp, mit gleichmäßiger Rate um eine Achse.
- **Orientierungen**: An einer Maschine mit den Achsen rx, ry, rz (einem Arm im Werkzeugraum) werden RAPIDs Quaternion [q1, q2, q3, q4] (q1 der Skalarteil, normiert) und KRLs A, B, C (R = Rz(A) Ry(B) Rx(C), weggelassene Komponenten beibehalten) in den Rotationsvektor umgerechnet, den diese Achsen nehmen (`rigid::from_quaternion`, `rigid::log`).

- **Werkstückkoordinatensystem** ([`frame.rs`](../../crates/sim-components/src/frame.rs)): p' = R p + t mit R = Rz Ry Rx (`program.frame_turn_rad`) und t (`program.frame_origin_m`). Das Programm wird ab R^T (Start − t) gelesen, so dass sich inkrementelle Bewegungen und weggelassene Komponenten auf das Werkstück beziehen, und jedes Stück wird dann hineingelegt. Die Achse eines Bogens (die Normale, um die er gegen den Uhrzeigersinn dreht) wird mit R gedreht und seine Richtung nach der Blickseite des Planers neu angegeben. Eine Orientierung als Rotationsvektor wird zu log(R exp(r)). Ihre beiden Enden liegen dann in der Länge des Planers, die Radiant mit Metern zählt, verschieden weit auseinander: Die Grenzen werden mit dem Verhältnis skaliert, so dass die Zeit der Bewegung bleibt.
- **Zeichnungen** ([`dxf.rs`](../../crates/sim-components/src/dxf.rs)): Der Bogen einer Polylinie mit dem Bulge b dreht um 4 atan b, seine Mitte liegt (1 − b²) / (4 b) der Sehne links von deren Mitte. Ein rationaler Spline wird nach de Boors Rekursion an acht Punkten je Knotenspanne ausgewertet und als die glatte Kurve des Planers durch sie gelegt. Ein gerundetes Quadrat mit Seite a und Radius r kommt 4 (a − 2 r) + 2 π r lang heraus, seine vier Bögen als Bögen.

## Überschleifen

`effects.corner_blending`: Der nächste Zyklusabschnitt beginnt, während der laufende sein Bremsen noch vor sich hat, und der Restweg der alten Bewegung wird zur neuen addiert. Der Vorlauf ist das Kleinste aus `profile.blend_time_s`, der Bremszeit der laufenden und der Rampenzeit der nächsten Bewegung. Es geschieht nur, wo die Maschine nicht halten muss: Der Abschnitt hat keine Verweilzeit, keine Greiferaktion, kein Pressen, keinen Befehl an ein Ventil und keinen Sensor, auf den er wartet, keine Achse kehrt um, und kein anderes Überschleifen läuft.

Da beide Bewegungen auf ihren Rampen sind, addieren sich die Geschwindigkeiten bei Zyklen aus Heben, Querfahren und Senken zu nicht mehr als einer der beiden Geschwindigkeiten der Konstantfahrt. Bei anderen Zyklusformen wird die Summe zweier Abschnitte auf einer Achse nicht gegen die Grenzen geprüft.

## Bahnplaner

Quelle: [`path.rs`](../../crates/sim-components/src/path.rs) und `path/`. Beide Planer machen aus Geraden, Bögen und Splines Lagen zu Zeiten, eine je Profiltakt, die dann als Trajektorie laufen. Eine *Ecke* ist ein Übergang, an dem die Richtung um mehr als 1 mrad dreht; beide Planer halten dort, es sei denn, `profile.corner_tolerance_m` verrundet sie (unten).

**Eckenverrundung (`profile.corner_tolerance_m`, `round_corners`).** Eine Ecke zwischen zwei Geraden mit den Richtungen t_a und t_b wird durch eine Kurve von d vor der Ecke bis d dahinter ersetzt, ein Polynom in u von 0 bis 2d:

```text
p(u) = Ecke − d t_a + t_a u + (t_b − t_a) (u³ / (4 d²) − u⁴ / (16 d³))
```

Sie geht mit einer Geschwindigkeit nach u von 1 in den Richtungen der Geraden ab und an und hat an beiden Enden keine zweite Ableitung, die Bahn springt also weder in Position noch in Richtung noch in Krümmung (G2), und die Beschleunigung keiner Achse springt. Ihre Mitte liegt 3 d / 16 · (t_b − t_a) von der Ecke, 3 d sin θ / 16 von jeder Geraden bei einer Drehung θ; dort dreht sie mit einer Krümmung von 3 |t_b − t_a| / (d |t_a + t_b|²), bei einem rechten Winkel 3√2 / (2d), einem Radius von √2 d / 3. d wird so gewählt, dass der größte Abstand der Kurve von den beiden Geraden (an 65 Stellen gemessen, er wächst mit d) die Toleranz ist: d = 16/3 davon bei einem rechten Winkel, wo der engste Radius das 2,51-Fache der Toleranz ist (eine kreisförmige Rundung derselben Abweichung hätte das 3,41-Fache: Die Kurve bezahlt G2 mit einer engeren Mitte). d ist höchstens die Hälfte jeder der beiden Geraden, zwei verrundete Ecken überlappen sich also nie. Die Kurve ist für die Planer ein Splineabschnitt. Eine Drehung um fast einen Halbkreis (die Kurve hielte fast an) und eine Ecke an mehr als sechs Achsen bleiben Halte.

Eine Ecke neben einem Bogen oder einem Spline (`round_corner`) wird durch die quintische Hermite-Kurve in u von 0 bis h = 2d verrundet, die das Stück davor d vor der Ecke mit dessen Richtung t₀ und Krümmungsvektor k₀ verlässt und d weiter auf dem Stück danach mit t₁ und k₁ ankommt, an beiden Enden mit einer Geschwindigkeit nach u von 1 (in τ = u / h):

```text
p = p₀ + h t₀ τ + h² k₀ τ² / 2 + (10 (p₁ − p₀) − h (6 t₀ + 4 t₁) − h² (3 k₀ − k₁) / 2) τ³
    + (15 (p₀ − p₁) + h (8 t₀ + 7 t₁) + h² (3 k₀ / 2 − k₁)) τ⁴ + (6 (p₁ − p₀) − 3 h (t₀ + t₁) − h² (k₀ − k₁) / 2) τ⁵
```

die Bahn behält also an beiden Enden Ort, Richtung und Krümmung (G2); zwischen zwei Geraden (k = 0) ist sie die Kurve oben. Ihre Abweichung wird an 65 Stellen gegen die ersetzten Teile der beiden Stücke gemessen (als Streckenzüge aus je 64 Teilen), und d wird mit Toleranz durch Abweichung skaliert, bis die Abweichung bis zu 2 % unter der Toleranz liegt (höchstens 30-mal, höchstens die Hälfte jedes der beiden Stücke). Eine Gerade in einen Bogen vom Radius 1 m unter rechtem Winkel mit 0,1 mm beginnt die Kurve 0,533 mm vor der Ecke, wie zwischen zwei Geraden, da sich der Bogen über d nur um d² / (2R) = 0,14 µm biegt; die Kurve endet mit der Krümmung des Bogens von 1 / m (`a_line_arc_corner_is_rounded_within_the_corner_tolerance`). Was vom Bogen übrig bleibt, ist derselbe Bogen ab dem Ende der Kurve; von einem Splineabschnitt das Polynom ab diesem Parameter. Das größte d ist nicht das schnellste: Eine Verrundung, die kürzer ist als der Weg, den die Geschwindigkeit zum Fallen und Steigen braucht, verlängert nur das Kriechen, und bei einer kleinen Ruckgrenze kann ein Halt schneller sein als jede Verrundung. Jede Ecke nimmt daher das d bis zu diesem, mit dem der Weg von der Mitte des einen Schenkels zur Mitte des nächsten innerhalb der Achsgrenzen am wenigsten Zeit braucht (`corner_time`), oder bleibt ein Halt. Das ist eine Schätzung je Ecke; deshalb wird danach die ganze Bahn innerhalb der Achsgrenzen durchgerechnet (`quickest_corners`), mit der Toleranz und den Zweierpotenzen darunter, nur mit den Ecken und mit Kurven entlang von Ketten kurzer Geraden (unten), und mit einem Halt an jeder Ecke; die schnellste wird geplant. Eine größere Toleranz macht eine Bahn also nicht langsamer, bis auf höchstens 1 %, wo eine kleinere zufällig besser passt; bei Bahnen mit mehr als 100 Stücken werden weniger Toleranzen versucht, über 800 nur die gegebene. Test: `a_right_angled_corner_is_rounded_within_the_tolerance_at_the_hand_calculated_radius`.

**Mehr als drei Achsen.** Eine Gerade läuft auf beliebig vielen Achsen. Ein Spline läuft auf zwei bis sechs: der kubische Spline durch alle Positionen seiner Stützpunkte, sein Parameter der gerade Abstand über alle Achsen. Ein Bogen auf drei Achsen oder mehr (`arc,`, das Ende mit einer Position je Achse, die Mitte mit dreien) liegt wie am Delta auf den ersten dreien, und die anderen Achsen (die Drehung eines SCARA oder des D4, die Orientierung eines Arms im Werkzeugraum) gehen gleichmäßig mit dem Weg längs des Bogens (`Geo::Carried`): Das Stück zählt den Weg über alle Achsen, sqrt(L² + |Δ|²) für das L des Bogens und die Änderung Δ der anderen Achsen, so dass seine Richtung wie auf einer Geraden die Länge 1 hat. Test: `a_four_axis_arc_keeps_its_fourth_axis_linear_in_the_arc_length`. Die Orientierung eines Arms (rx, ry, rz) geht nach dem Slerp der Quaternionen zwischen ihren beiden Enden mit, wie auf einer Geraden (`Geo::Slerp`; auf einem Bogen `Geo::Carried::turn`, `arc_on`): Das Werkzeug dreht mit gleichmäßiger Rate um eine feste Achse, was es komponentenweise im Rotationsvektor nicht täte, wo die beiden Rotationsvektoren nicht parallel sind. Wo sie es sind (`one_axis`), sind Slerp und komponentenweise Interpolation dasselbe, und das Stück bekommt seine Zeiten wie zuvor. Übergangskurven und angeglichene Splines bleiben Sache von zwei und drei Achsen.

**Stücke, die eine Kurve sind ([`chords.rs`](../../crates/sim-components/src/path/chords.rs)).** Geraden auf einer Geraden und Bögen auf einem Kreis, mit einem Vorschub und in einer Richtung, sind ein Stück (`merged`, innerhalb von 1 nm); der Plan hängt also nicht davon ab, wie oft ein Programm sie teilt. Eine Verweilzeit oder ein Wechsel des Eckenmodus beendet die Bahn dort weiterhin. Mit einer Eckentoleranz wird eine Kette kurzer Geraden, die von einer zur nächsten wenig drehen (höchstens 0,35 rad), wie ein CAM eine Kurve schreibt, als eine glatte Kurve innerhalb der Toleranz gelegt (`smoothed_chords`): Eine Sehne der Länge c an einer Kurve, die je Sehne um θ dreht, liegt c θ / 8 innerhalb von ihr, und der Spline geht durch die um die Hälfte davon nach innen verschobenen Ecken. Ein Halbkreis von 50 mm Radius in 90 Sehnen mit F6000 auf zwei Achsen mit 10 m/s² und 100 m/s³ läuft so fast wie das eine G2. Lange Geraden neben einer Kette bleiben Geraden, und was nicht in die Toleranz passt, behält seine Ecken.

### Innerhalb der Achsgrenzen (Vorgabe)

Jedes Stück bekommt eine Grenze für Geschwindigkeit, Beschleunigung und Ruck längs der Bahn, die auf ihm überall gelten:

- **Gerade:** die engste von Grenze / |Richtungskomponente| über die Achsen.
- **Bogen vom Radius R:** Die Richtung dreht durch die Achsen, für die Länge des Vektors gilt also die kleinste Grenze irgendeiner Achse. Längs der Bahn (t) und zur Mitte hin (n), bei der Geschwindigkeit v:

  ```text
  Beschleunigung = t · dv/dt + n · v²/R
  Ruck           = t · (d²v/dt² − v³/R²) + n · 3 · v · dv/dt / R
  ```

  Die Grenzen werden im Verhältnis 3 : 4 : 5 aufgeteilt. Beschleunigung: 0,6 längs, 0,8 zur Mitte. Ruck: 0,4 für die Rampen und 0,4 für v³/R², und 0,6 zur Mitte. Also ist v ≤ min(v_max, sqrt(0,8 a R), cbrt(0,4 j R²)), und die Beschleunigung längs des Bogens ist höchstens min(0,6 a, 0,2 j R / v).

- **Bogen mit mitgeführten anderen Achsen** (eine Schraubenlinie, `Geo::Carried`): Mit s dem Anteil des Wegs des Stücks, der auf dem Bogen liegt, zählt er für die Beschleunigung als Bogen vom Radius R / s² und im v³-Glied des Rucks mit R² / s³ statt R².
- **Torsion** (ein Splineabschnitt auf drei Achsen oder mehr): Der Ruck hat einen dritten Teil, b · v³ κ τ längs der Binormalen. Er nimmt den Anteil g der Ruckgrenze, den v³ κ τ bei der Geschwindigkeit braucht, die die volle Grenze erlaubt, höchstens 0,3 (`BINORMAL_SHARE`), und die anderen beiden Teile nehmen sqrt(1 − g²) ihrer Anteile, so dass die drei zusammen innerhalb der Grenze bleiben; für sich begrenzt die Binormale v auf cbrt(0,3 j / max κτ). Eine ebene Kurve hat g = 0.
- **Orientierung nach Slerp** (die Gerade eines Arms, `Geo::Slerp`, oder ein Bogen, dessen Orientierung nach Slerp dreht): Die Raten des Rotationsvektors sind nicht die der Sehne, und das Stück biegt sich (bis zu 0,2 je rad bei einer Vierteldrehung um eine geneigte Achse). Seine Ableitungen nach dem Weg p′, p″, p‴ werden längs des Stücks gelesen (p′ und p″ an 257 Stellen, die Parabel der besten Stelle für das Größte von p′; p‴ durch dritte Differenzen an 33 Stellen im Abstand eines Zwanzigstels des Stücks), und je Achszeile w gilt mit P1, P2, P3 als dem Größten von |w · p′|, |w · p″|, |w · p‴|: v ≤ min(v_max / P1, sqrt(0,5 a_max / P2), cbrt(0,25 j_max / P3)); die Beschleunigung ≤ min((a_max − P2 v²) / P1, 0,25 j_max / (3 P2 v)); der Ruck der Rampen ≤ (j_max − 3 P2 v a − P3 v³) / P1 (`sampled`). Eine Drehung um eine feste Achse biegt sich nicht (P2 = P3 = 0), und die Grenzen sind die einer Geraden durch P1.

- **Übergang** (keine Ecke): Die Richtung darf ein wenig drehen und die Krümmung springen (Gerade in Bogen), wodurch Geschwindigkeiten und Beschleunigungen der Achsen springen. Über einen Profiltakt genommen darf jeder der beiden Sprünge die Hälfte der Ruckgrenze einer Achse nutzen. Für eine Gerade in einen Bogen ist das v = sqrt(0,5 j T R): 0,07 m/s bei 0,1 m mit 100 m/s³ und einem Takt von 1 ms. Übergangskurven (unten) nehmen den Sprung weg.
- **Übergangskurve:** zählt als Bogen ihres engsten Radius R. Ihre Krümmung ändert sich längs ihr um dk je Weg, was dem Ruck n · v³ · dk hinzufügt; das bekommt 0,4 der 0,6 zur Mitte und das Glied 3 v dv/dt / R die anderen 0,2. Also zusätzlich v ≤ cbrt(0,4 j / dk), und die Beschleunigung längs der Kurve ist höchstens 0,2 j R / (3 v).

- **Splineabschnitt:** Aufeinanderfolgende `spline`-Stücke sind ein kubischer Spline durch ihre Punkte: Der Parameter u läuft mit dem geraden Abstand zwischen den Stützpunkten, jeder Abschnitt ist kubisch in u, und erste und zweite Ableitung nach u stimmen in jedem Stützpunkt überein, Position, Richtung und Krümmung springen dort also nicht. An einem Ende nimmt die Kurve die Richtung der Geraden oder des Bogens an, an die sie anschließt (die erste Ableitung ist dieser Einheitsvektor); ohne Anschluss endet sie ohne zweite Ableitung. Die Ableitungen in den Punkten folgen aus einem System mit drei Einträgen je Zeile. Jeder Abschnitt ist für die Zeitplanung ein Stück. Der Weg längs ihm ist eine Tabelle an 65 Werten von u (Gauß-Legendre mit fünf Punkten je Teil), nach dem Newton-Verfahren umgekehrt. Seine Krümmung k = (p′ × p″) / |p′|³ und deren Änderung je Weg werden an 257 Stellen genommen; der größte Wert von beiden, um 5 % für das dazwischen Liegende erhöht, gibt dem Abschnitt seine Grenzen wie bei einer Übergangskurve: ein Bogen vom Radius 1 / k_max mit dk = max |dk/ds|. Ein Abschnitt läuft also nirgends schneller, als es seine engste Stelle erlaubt, und die Geschwindigkeit ändert sich von Abschnitt zu Abschnitt, nicht innerhalb eines Abschnitts. Wo ein Spline an eine Gerade oder einen Bogen anschließt, springt die Krümmung, und die Übergangsregel oben bremst die Bahn dort, es sei denn, eine Bahntoleranz erlaubt, das Ende des Splines anzugleichen (unten). Ein Abschnitt ist ein Polynom fünften Grades, wo er angeglichen wurde, sonst ein kubisches. Eine Kurve, deren |p′| irgendwo unter 0,05 fällt (im Mittel 1), wird abgelehnt: Ihre Stützpunkte und Endrichtungen ließen sie auf der Stelle umkehren.

Die Vorausschau senkt dann die Übergangsgeschwindigkeiten, bis jedes Stück lang genug ist, um von der Geschwindigkeit an seinem Anfang zu der an seinem Ende zu wechseln. Auf jedem Stück geht die Geschwindigkeit über eine ruckbegrenzte Rampe auf die höchste, für die das Stück Platz hat, bleibt dort und geht über eine zweite Rampe auf die Geschwindigkeit an seinem Ende. Beiderseits eines Übergangs werden zwei Takte mit gleichbleibender Geschwindigkeit gehalten.

**Ketten.** Stück für Stück gerampt ist die Beschleunigung an jedem Übergang null, was Zeit kostet, wo die Bahn es nicht braucht (eine Gerade mit 200 wenig verschiedenen Vorschüben). Die Stücke zwischen zwei Halten werden daher auch als eines geplant: Die Geschwindigkeitsgrenze längs aller ist eine Kurve über dem Weg, und ein ruckbegrenzter Lauf folgt ihr, mit der Beschleunigung über die Übergänge hinweg. An einem Übergang nehmen die Sprünge von Richtung und Krümmung ihren Teil der Ruckgrenze, bis zur Hälfte, die Rampen den Rest. Genommen wird der schnellere der beiden Zeitverläufe; eine Strecke von mehr als 100 Stücken wird nur als Kette geplant. Beide Planer tun das.

### Übergangskurven (`profile.path_tolerance_m`)

Mit einer Toleranz über null planen beide Planer eine geänderte Bahn: Wo eine Gerade und ein Bogen oder zwei Bögen in derselben Richtung aufeinandertreffen, wird eine Kurve eingesetzt, deren Krümmung k gleichmäßig mit dem Weg von der des einen Stücks zu der des anderen geht (eine Klothoide). Bei der Geschwindigkeit v ändert sich die Beschleunigung zur Mitte dann mit der Rate v³ dk / L, statt zu springen (L: Länge der Kurve, dk: Sprung der Krümmung, 1/R bei einer Geraden in einen Bogen).

Zwischen eine Gerade und einen Kreis, die sich berühren, passt eine solche Kurve nicht. Sie passt, wenn der Kreis nach innen gerückt wird um

```text
e = L² / (24 R)          erstes Glied; der Code löst die genaue Länge durch Halbieren
```

Jeder Bogen mit Übergang behält also seine Mitte und bekommt den Radius R − e, und die Kurven ersetzen etwa L/2 der Stücke beiderseits jedes Übergangs. Die geplante Bahn liegt nirgends weiter von der gegebenen als das größte e, das `path::deviation` meldet. Jeder Bogen bekommt sein eigenes L:

```text
L = min( max über die beiden Übergänge des Bogens von v³ dk / (0.4 j),  sqrt(24 · Toleranz · R) )
```

mit v der Geschwindigkeitsgrenze des langsameren der beiden Stücke eines Übergangs und j der kleinsten Ruckgrenze irgendeiner Achse. Ist ein Bogen um sein e nach innen gerückt, liegt eine Gerade daneben um e von ihm entfernt, und die Kurve dort wird etwa L lang. Zwei gegensinnig drehende Bögen liegen um die Summe ihrer e auseinander, was bei jedem L passt. Zwei gleichsinnig drehende Bögen liegen um die Differenz ihrer e auseinander (der engere rückt weiter nach innen), und die ist nur bei einem gemeinsamen L positiv: Bögen, die gleichsinnig drehend ineinander übergehen, teilen sich ein L, das längste, das einer von ihnen braucht, und das kürzeste, das einer von ihnen erlaubt. Jede Kurve wird dann genau eingepasst: Ihre Länge ist die, bei der die Kreise, die zu ihren beiden Enden passen, so weit auseinanderliegen wie die wirklichen, und sie wird so gedreht und gelegt, dass sie zusammenfallen. Ein Punkt auf der Kurve ist die längs ihr aufsummierte Richtung (Simpson-Regel, 64 Intervalle).

**Ein Bogen mit einem festen Ende.** Ein Bogen an einer Ecke, an einem Ende der Bahn oder wo ein Spline an ihn anschließt muss an diesem Ende dort enden, wo es ihm gegeben ist, in der gegebenen Richtung. Trifft sein anderes Ende auf eine Gerade oder einen Bogen in dessen Richtung, schrumpft sein Kreis um s, und seine Mitte rückt um s auf das feste Ende zu: Der neue Kreis geht in derselben Richtung durch das feste Ende (er berührt den alten dort von innen) und liegt am anderen Ende um s (1 − cos φ) innerhalb des alten, φ der Winkel, um den der Bogen dreht. Dieser Spalt wird zu e = L² / (24 R) gemacht, also s = e / (1 − cos φ), und die Kurve zur Geraden oder zum nächsten Bogen hin wird wie oben eingepasst (neben einem Bogen wird der Spalt für dessen Einrücken als e genommen, und die Kurve wird dort eingepasst, wo die Kreise sind). Beim Winkel θ vom festen Ende liegt der neue Kreis r − sqrt(r² − 2 s (r − s)(1 − cos θ)) vom alten, was bis θ = π wächst, wo es 2 s ist: etwa e am freien Ende eines Bogens von bis zu einer halben Drehung. Ein Bogen, der weiter dreht, bekommt s ≤ Toleranz / 2, also e = (Toleranz / 2)(1 − cos φ) und ein kürzeres L (`an_arc_fixed_at_one_end_that_turns_three_quarters_gets_its_curve`: 270°, r = 0,1 m, 0,1 mm: s = e = 0,05 mm, L = sqrt(24 e r) = 10,95 mm, 0,1 mm gemeldet). Gemeldet wird das größere von e und diesem Abstand. Das geschieht bei Bögen, deren Radius über der Hälfte des früheren bleibt, nicht bei einer ganzen Drehung (kein freies Ende); bei einer Vierteldrehung ist s = e, und die Zahlen sind die eines freien Bogens (`an_arc_at_an_end_or_a_corner_gets_its_transition_curve`: 15,49 mm, 0,3957 m/s in den Bogen statt 0,0707 m/s bei 0,1 mm).

**Auf drei Achsen.** Eine Gerade, die einen Bogen in dessen Richtung trifft, liegt in der Ebene des Bogens, und ebenso eine Gerade oder ein Bogen, die diese Gerade in deren Richtung treffen und (auf 1 nm) in der Ebene liegen. Eine solche Folge von Stücken wird in ihrer Ebene mit Übergängen versehen, auf den Koordinaten längs des Anfangsradius des ersten Bogens und seiner dortigen Richtung, mit den Geschwindigkeiten der Stücke im Raum, und in den Raum zurückgelegt; die Kurven behalten ihre Ebene, und die Abweichung ist die in der Ebene. Eine Gerade zwischen zwei Bögen in verschiedenen Ebenen liegt in beiden und wird halbiert, jede Hälfte geht mit ihrem Bogen. Zwei Bögen, die sich in ihrer Richtung in verschiedenen Ebenen treffen, behalten ihren Übergang, den die Bahn mit der Übergangsgeschwindigkeit durchfährt: Eine Kurve zwischen ihnen müsste aus einer Ebene in die andere drehen (mit Torsion), und das ebene Einpassen hat dort kein Gegenstück. Übergänge zu Splines werden wie auf zwei Achsen angeglichen. `a_path_in_a_tilted_plane_gets_its_transition_curves` (Delta, ein Viertelbogen von 0,1 m in einer um 30° geneigten Ebene, 0,1 mm): L = sqrt(24 e r) = 15,49 mm, e = 0,1 mm gemeldet, 0,551 s gegen 0,616 s innerhalb der Achsgrenzen.

**Ein in eine Gerade oder einen Bogen hinein angeglichener Spline.** Ein Spline verlässt eine Gerade oder einen Bogen in dessen Richtung mit einer Geschwindigkeit nach u von 1, aber mit der Krümmung, die seine Stützpunkte verlangen, die Krümmung springt am Übergang also um dk. Mit einer Toleranz bekommt der Abschnitt neben dem Übergang über eine Länge l von ihm aus (u von 0 bis l, w = u / l)

```text
delta(u) = D · l² · w² (1 − w)³ / 2
```

hinzu, D die Änderung der zweiten Ableitung quer zur Richtung, die die Krümmung am Übergang zu der des Nachbarn macht (|D| = dk). delta hat bei w = 1 weder Wert noch erste oder zweite Ableitung und bei w = 0 nur die zweite (D), der Übergang behält also Ort und Richtung, die Krümmung dort wird die des Nachbarn, der Rest des Splines bleibt, wie er war, und der angeglichene Teil ist ein Polynom fünften Grades, zeitlich geplant wie ein Abschnitt. Das Größte von w² (1 − w)³ / 2 ist 0,01728 (bei w = 0,4), der Spline verschiebt sich also um höchstens 0,01728 dk l², und

```text
l = min( sqrt(Toleranz / (0.01728 dk)),  9 · 1.05 · dk · v³ / (0.4 j),  halber Abschnitt )
```

Der zweite Term ist die nötige Länge: Am Übergang ändert sich die Krümmung je Weg um 9 dk / l (die dritte Ableitung von w² (1 − w)³ / 2 bei 0 ist −9 und nirgends größer), und das muss mit der Reserve der Grenzen der Abschnitte die Geschwindigkeit v des langsameren der beiden Stücke erlauben. Der dritte hält die Stützpunkte, wo sie sind. Jeder Übergang bekommt sein eigenes l. Die Krümmung schwingt auf dem angeglichenen Teil um bis zu 0,36 dk über (die zweite Ableitung von w² (1 − w)³ / 2 fällt bis −0,36), und die Änderung der Krümmung am Übergang ist etwa das Neunfache der einer Klothoide gleicher Länge, ein angeglichener Übergang wird also langsamer durchfahren, als es eine Klothoide erlaubte: etwa 1,8-mal bei gleicher Abweichung (für eine Klothoide zwischen einem Spline und einer Geraden müsste der Spline verschoben werden wie ein Bogen, was ohne Änderung seiner Stützpunkte nicht geht). Beispiel (`a_spline_eased_into_a_line_is_entered_at_the_hand_calculated_speed`): Ein Abschnitt, der eine Gerade mit 10 1/m verlässt, wird bei 0,1 mm über 24,06 mm angeglichen und mit 0,2189 m/s statt 0,0707 m/s befahren.

Grenzen: Ein Bogen mit zwei festen Enden, oder mit einem festen Ende und einem Bogen am anderen, behält seinen Radius und bekommt keine Kurve; wo eine Kurve nicht passte (ein weiterer, eingerückter Bogen neben einem engeren, der es nicht wurde), bleiben beide Bögen wie gegeben; Stücke, die für ihre Kurven zu kurz sind, halbieren L für die ganze Bahn, bis zu achtmal, und danach bleibt die Bahn wie gegeben. Was eine Kurve von einem Bogen nimmt, ist der Winkel vom eigenen Ende des Bogens bis dorthin, wo die Kurve ihn trifft; Kurven, die zusammen mehr nehmen, als der Bogen hat, sind zu lang, und ebenso eine Kurve, die um einen halben Kreis oder mehr dreht (eine Toleranz, die groß gegen einen engen Radius ist). Der zeitoptimale Planer plant dieselbe Art Bahn, L und l mit den Geschwindigkeiten ausgerechnet, die seine Motoren erlauben, seine Kurven können also länger sein als die des Plans innerhalb der Achsgrenzen und seine Abweichung (`path::deviation_time_optimal`) größer, bis zur Toleranz. Ein L bedient weiterhin alle Kurven zwischen den Geraden und Bögen einer Bahn: Ein Bogen, dessen eigene Übergänge weniger bräuchten, wird trotzdem um sein e = L² / (24 R) eingerückt.

### So schnell, wie es die Motoren erlauben (`--time-optimal`)

Die Bahn, wie sie die Zeitplanung innerhalb der Achsgrenzen auslegt (oben, einschließlich der Übergangskurven, deren Längen für die Geschwindigkeiten, die die Motoren erlauben), Punkt für Punkt innerhalb dessen zeitlich geplant, was die Motoren erlauben. Die Ruckgrenzen bleiben die der Achsen, und ebenso bleiben die Vorausschau über die Übergänge, die Geschwindigkeit an einem Übergang und der Halt an einer Ecke (`path::plan_time_optimal`).

**Stellen.** Jedes Stück wird an Stellen im Abstand von etwa 2 mm gelesen (mindestens 32 und höchstens 1000 je Stück). Mit p′, p″ und p‴ als den Ableitungen der Lage nach dem Weg längs der Bahn dort geben die Geschwindigkeit v und die Beschleunigung a längs der Bahn

```text
Werkzeuggeschwindigkeit = v p′
Werkzeugbeschleunigung  = a p′ + v² p″
Werkzeugruck            = j p′ + 3 v a p″ + v³ p‴        (j: der Ruck längs der Bahn)
```

und das starre Modell gibt das Moment jedes Motors als τ = c a + d v² + e: c je Beschleunigung längs der Bahn, d je Quadrat der Geschwindigkeit (Zentripetal- und Coriolismoment, `Machine::feedforward_torque_moving`, und der Teil von p″), e das Moment, das das Werkzeug dort hält. Mit w dem Winkel des Motors je Weg (zentrale Differenzen der inversen Kinematik) begrenzt jede Stelle:

```text
| w | v                                ≤  Höchstdrehzahl (`drive.max_speed_rad_s`)
−T_b(| w | v)  ≤  c a + d v² + e      ≤  T_m(| w | v),   T(ω) = min(curve(ω), k_t I_drive) − (1 − profile.torque_reserve) · T(0)
3 | p″_i | v | a | + | p‴_i | v³       ≤  J_i − j_ramp | p′_i |      je Achse i, J_i ihre Ruckgrenze
```

Jeder Motor hat seinen eigenen Antrieb und Motor (`[drive.<id>]`, `[motor.<id>]`, `[parts.<id>]`; vor dem 14. November hatte hier jeder Motor den gemeinsamen `[drive]`). T_m ist, was die Kennlinie in der Drehrichtung des Motors gibt, und T_b, was sie beim Bremsen gibt, bei der Drehzahl, mit der er dreht: bis zur Bemessungsdrehzahl konstant, dann fallend (linear zur Leerlaufdrehzahl oder mit Feldschwächung, wie das d-q-Modell sie hat). Der Plan hält bei jeder Drehzahl (1 − Reserve) mal das Stillstandsmoment zurück, für Reibung und Elastizität, die das starre Modell weglässt und die mit der Drehzahl nicht kleiner werden: Bis zur Bemessungsdrehzahl ist das wie zuvor die Reserve mal die Kennlinie; darüber fällt der Raum schneller als die Kennlinie, und wo die Kennlinie weniger als das übrig hat, muss das starre Moment ebenso weit auf der Bremsseite bleiben. Innerhalb einer Stelle gilt die Grenze bei der höchsten Geschwindigkeit des Bereichs, da die Kennlinie nicht steigt (`MotorCurve`, bei 257 Drehzahlen bis zur höchsten gelesen und bei der nächsthöheren genommen). **Reibung** geht bei jeder Drehzahl von der motorischen Seite von T ab: die stationäre Reibung der Welle und das Schleppmoment des Getriebes, c tanh(ω / ω_s) + b ω + T₀ (ω / n₀)^(2/3) (`PlanLimits::friction`, aus der eigenen Konfiguration jedes Motors, wie `mech::ShaftFriction` sie liest, ohne den Stribeck-Anstieg des Losbrechens), und je Stelle die Reibung der Führungen als Moment an den Motoren, wo die Maschine sie angibt (`Machine::rigid_friction`: Maschinendateien, die Coulombsche und viskose Kraft jeder Führung an ihrer Achse über die Abbildung der starren Kräfte, hinter einem verlustbehafteten Getriebe durch dessen Wirkungsgrad), c + b v bei der Geschwindigkeit v längs der Bahn, und bei den Maschinendateien dazu der Stribeck-Anstieg jeder Führung (`Machine::rigid_friction_rise`, ein [Höhe, Geschwindigkeit] je Führung und Motor): f(v) = c + Σ Höhe · exp(−(v / v_s)²) + b v. Sie wird mit ihrem größten Wert über die Geschwindigkeiten bis zu der der Stelle (im Stillstand keine) vom Raum auf ihrer Seite abgezogen; mit Anstiegen beiderlei Vorzeichens an einem Motor (zwei Achsen, die gegeneinander drehen) wird der größte unter den Enden und den inneren Extrema von f gesucht, durch Bisektion jedes Vorzeichenwechsels von f′ auf einem Gitter im Abstand von 2 % von einem Tausendstel der kleinsten Stribeck-Geschwindigkeit bis zum Sechsfachen der größten (`Friction`, `two_rises_have_the_extremes_of_their_sum`). Beim Bremsen des Motors hülfe die Reibung; das wird nicht gezählt. Vor dem 14. November stand allein die Reserve für die Reibung: Der auf 0,2 N m gehaltene Z-Motor des XYZ-Portals (0,04 N m zurückgehalten) hat bei 400 rad/s 0,02 + 1e-4 · 400 = 0,06 N m Wellenreibung und 0,02 N m von der Z-Führung, und sein Lauf verlangte mehr als sein Spitzenmoment; nun dauert die Bahn hinab und quer (0,1; 0,1; 0,02), (0,3; 0,2; 0,2) 1,064 s statt 0,886 s ohne Reibung, und bei seiner schnellsten Fahrt nach oben (249 rad/s) passen das Haltemoment 0,0686 N m und die Reibung unter die Kennlinie abzüglich der Reserve (`a_motor_whose_friction_exceeds_its_reserve_is_planned_slower_within_its_peak`). Vor dem 14. November hielt der Plan jeden Motor mit seinem vollen Moment bei seiner Bemessungsdrehzahl an: Kein Plan nutzte die Kennlinie darüber. Die Einzelachse fährt eine Bewegung von 1 m nun mit bis zu 398,8 rad/s, 420 − 106 · 0,76 / 3,8 (`the_time_optimal_plan_turns_a_motor_above_its_rated_speed_along_its_curve`). Mit `effects.drive_current_limit` hält der Antrieb den Strom auf `ratings.drive_max_current_a`, T ist also auch höchstens die Reserve mal das Moment dieses Stroms (`DriveParams::torque_of`, mit Sättigung, wo sie eingeschaltet ist): Eine Einzelachse, deren Antrieb einem Motor mit 0,45 N m/A 2 A gibt, beschleunigt eine Steigung von 30° hinauf und hinab mit (0,8 · 0,9 N m · i / r ∓ F) / m (`the_drive_current_limits_the_time_optimal_acceleration_to_the_hand_calculated_one`: 26,186 und 32,590 m/s², 0,68649 s bei der Höchstgeschwindigkeit abzüglich 1 %, unten). Die Schwerkraft zählt in jeder Richtung, wie sie ist (vor dem 13. November wurde | e | von beiden abgezogen). Der Plan hält 0,02 % von T für das zurück, was zwischen zwei Stellen fällt. Die **Höchstgeschwindigkeit** einer Stelle ist die höchste, bei der sie ohne Beschleunigung alle ihre Grenzen einhält.

**Getriebe und Riemenscheibe.** Wo die Maschine das Abtriebsmoment eines Getriebes meldet (`gearbox.<motor>.output_torque`) und die Konfiguration es bemisst, `ratings.gearbox_max_torque_nm` (M2max) oder `pulley_max_torque_nm` (die Riemenscheibe sitzt am Abtrieb; das kleinere von beiden zählt), ist auch das Abtriebsmoment eine Zeile: die Übersetzung i mal das, was der Motor gibt, abzüglich dessen, was die Trägheit am Getriebeeingang dreht (Rotor und Getriebe, J_in), mit der Winkelbeschleunigung w a + w′ v² des Motors (w′ durch zweite Differenzen der inversen Kinematik längs der Bahn):

```text
−M  ≤  i ((c − J_in w) a + (d − J_in w′) v² + e)  ≤  M,      M = profile.torque_reserve · min(M2max, Bemessung der Scheibe)
```

Die Reserve ist die des Motors: Das starre Modell lässt auch dort die Reibung des Abtriebs und das Schwingen der Elastizität weg. Das Abtriebsmoment ist, was die Last aufnimmt, was auch immer das Getriebe verliert. Was es verliert, gibt der Motor dazu: Mit dem Wirkungsgrad η (`gearbox.efficiency`, mit `effects.gearbox_efficiency`) gibt der Motor J_in (w a + w′ v²) + (τ − J_in (w a + w′ v²)) / η, solange er die Last treibt (das Moment der Last dreht in Drehrichtung des Motors), und J_in (w a + w′ v²) + η (τ − J_in (w a + w′ v²)), solange die Last ihn treibt (er bremst die Last). Für einen Motor, der längs der Bahn vorwärts dreht, ist das die größere der beiden Formen, für einen rückwärts drehenden die kleinere, welches Vorzeichen auch immer das Moment der Last und das eigene J_in α des Rotors haben: Die Form mit η gilt also gegen beide Grenzen, die mit 1 / η gegen die obere, wo der Motor vorwärts dreht, und gegen die untere, wo er rückwärts dreht (`Place::against`). Reibung, die beim Bremsen hilft, wird nicht gezählt: Im Stillstand gibt es sie nicht, und die Grenze gilt bei jeder Geschwindigkeit. Mit der Form 1 / η allein gegen die obere Grenze wäre ein Rotor, dessen Trägheit eine weiterschiebende Last überwiegt, über seinem Moment geplant worden (0,4227 N m bei einer Grenze von 0,4 N m im Modultest). An der Einzelachse mit η = 0,9 braucht das Beschleunigen 0,0075 + 0,017 / 0,9 = 0,026389 N m je m/s² gegen 0,0245 verlustfrei: 15,158 m/s² statt 16,327, und das Bremsen 0,0075 + 0,017 · 0,9 = 0,0228 N m je m/s²: 17,544 m/s² (`a_lossy_gearbox_lowers_the_time_optimal_acceleration_by_its_loss`). Ein Getriebe kommt in den Plan, wo es bemessen oder verlustbehaftet ist. Wo es bindet, beschleunigt eine Einzelachse mit 0,8 · M / 0,085 N m je m/s² (`a_gearbox_or_pulley_rating_that_binds_limits_the_time_optimal_acceleration`: 94,118 m/s² bei M2max 10 N m, 75,294 m/s² mit einer auf 8 N m bemessenen Scheibe). Am mitgelieferten Delta bindet es (0,8 · 192 N m am Abtrieb gegen 0,8 · 15 N m · 20 der Motoren): Seine Gerade quer über den Bereich dauert mit einem auf 192 N m bemessenen Getriebe 0,432 s statt 0,414 s (`--set ratings.gearbox_max_torque_nm=192`; das mitgelieferte SP+ 100 war damals auf 278 N m bemessen und ist es nun auf 347 N m, und seine Gerade dauert 0,414 s; beide ohne die Grenzen über den Zyklus, mit ihnen 0,436 s und 0,423 s), und jedes Abtriebsmoment bleibt innerhalb von 0,8 · M2max (0,1 %). Ein Haltemoment über M wird abgelehnt (`error-path-torque`).

**Führungen.** Wo die Maschine die Lasten ihrer Führungen im starren Modell angibt (`Machine::rigid_guide_loads`: eine Last in Ruhe plus die Größe eines Teils, der linear in der Werkzeugbeschleunigung ist; das T-Portal, die Einzelachse, die Wagen des Lineardeltas (der Teil des Zugs der Stangen und des Wagengewichts rechtwinklig zu seiner Säule, in Ruhe und aus dem, was das Beschleunigen der Platte braucht, m a, durch dieselben Stangen), die Linearmotorachse (Anziehung und Gewicht, nichts aus der Beschleunigung längs der Schiene) und die Maschinendateien (Gewicht und Anpressung, und Kippen und Seitenlast eines Überhangs, m a (2 |Hebel| / Abstand (+ 1)))) und die Konfiguration sie bemisst (`ratings.guide_max_load_n`), ist jede Führung eine Zeile mit demselben Raum in beide Richtungen: | g · (a p′ + v² p″) | ≤ R L − Ruhelast, R = `profile.torque_reserve`, wie die Motoren R ihres Moments behalten: Der Rest ist für das, was das starre Modell weglässt (Schwingung, Reibung). Vor dem 14. November nutzten die Führungen ihre ganze Bemessung. Am T-Portal trägt die X-Führung m_X g + | 2 m_Z a_x (z_com − z) / s | und die Z-Führung | m_Z a_x | (1 + | 2 (z_com − z) / s |); auf 150 N bemessen beschleunigt eine Gerade längs X bei z = 0,35 m mit (150 − 107,87) / 5,833 = 7,222 m/s² (`the_guide_load_rating_limits_the_time_optimal_acceleration`). Eine Ruhelast über der Bemessung wird abgelehnt (`error-path-guide`). Keine Reserve: Was die Reibung der von den Motoren verlangten Beschleunigung (`commanded_ax`) hinzufügt, ist nicht darin.

**Was die Prüfurteile sonst beurteilen (seit dem 15. November 2026).** Der Plan liest jede Bemessung, deren Prüfurteil von der Bewegung an einem Punkt der Bahn abhängt, so dass ein zeitoptimaler Plan, gefahren, seine eigenen Prüfungen besteht:

- **Der Maximalstrom des Antriebs**, `ratings.drive_max_current_a` („drive-peak-current“), ob `effects.drive_current_limit` den Antrieb darauf hält oder nicht (vorher las ihn der Plan nur mit eingeschaltetem Effekt, während das Prüfurteil ihn immer beurteilt): T ist höchstens das Moment dieses Stroms.
- **Die Antriebsdrehzahl des Getriebes**, `ratings.gearbox_max_input_speed_rpm` („gearbox-input-speed“): Die Höchstdrehzahl des Motors ist die niedrigere von seiner eigenen und dieser.
- **Von den Drehzahlbemessungen bleibt ein Anteil zurück** für das Nachlaufen der Drehzahlregler (`PlanLimits::speed_kept`): Ein Plan mit den 420 rad/s der Motoren fuhr die des T-Portals bis auf 420,66 rad/s, und „motor-speed“ fiel um 0,16 % durch. Der Anteil ist der größte über die Motoren aus `path::speed_kept_of`: Ein PI-Drehzahlregler läuft auf einer Rampe der Beschleunigung a, mit dem Anteil f des Moments J a aus der Vorsteuerung, um höchstens (1 − f) a / ω_n nach, ω_n = sqrt(k_i / J), und das durch die Höchstdrehzahl des Motors wird zurückgehalten, mindestens 1 % (`SPEED_KEPT`) und höchstens 50 %; J ist die Trägheit des starren Modells an der Stelle, an der der Plan ist (seit dem 25. November 2026 hält jede Stelle eines Stücks den Anteil ihrer eigenen Lage zurück, mit ihren eigenen Strängen, Trägheiten und Rucken: `PlanLimits::kept_at`, `the_share_kept_back_is_taken_at_the_place_not_the_start`; `PlanLimits::speed_kept` ist der der Startlage, den die Vorplanung der Stücke behält), und a, was die Momentenreserve gibt, R T_peak / J (`the_speed_kept_back_follows_the_velocity_loop`: k_i = 100 N m/rad, J = 0,01 kg m², 1000 rad/s² mit halb vorgesteuertem Moment laufen um 5 rad/s nach, 0,025 von 200 rad/s). Mit der mitgelieferten vollen Vorsteuerung sind es die 1 %: Die Höchstgeschwindigkeit der Einzelachse ist 0,99 · 314 · 0,02 / 5 = 1,2434 m/s, wo sie 1,256 m/s war. Dazu kommt, wo der Antriebsstrang eines Motors elastisch ist (`Machine::trains`: die Feder K1 des Getriebes in Reihe mit den Riemenabschnitten; hinter einer Spindel oder Zahnstange enthält K1 schon die Feder des Wandlers, und der Strang ist die Zweimassenform des elastischen Modells, `the_screw_axis_train_is_its_two_mass_mode`; auf der einen Seite der Rotor, auf der anderen der Rest der starren Trägheit J des Motors in der Startlage), die Drehzahl, die seine Verdrehung hinzufügt (`path::train_speed`): Zwei Massen an einer Feder k, der Anteil s der Last an J und ihre Frequenz w = sqrt(k / J_load) bei gehaltenem Motor, der Motor mit dem starren J a(t) getrieben, laufen der gemeinsamen Drehzahl um s j / w² voraus, solange sich die Beschleunigung mit dem Ruck j ändert (dem größten, den die Ruckgrenzen der Achsen dem Motor geben, `control::motor_jerks`), und um höchstens s a W / w² nach einem Sprung der Beschleunigung a (das eigene W = w / sqrt(1 − s) der Schwingung), das kleinere der beiden (`an_elastic_train_puts_the_motor_ahead_by_the_hand_calculated_speed`: J_m = 1e-4, J_L = 3e-4 kg m², k = 30 N m/rad, 1e6 rad/s³ bringen ihn über die Rampe im Mittel 7,5 rad/s voraus; `an_elastic_train_after_a_step_of_acceleration_leads_by_the_swing`: ein Sprung von 1e3 rad/s² 4,743 rad/s). Die mit einem Achsruck von 2000 m/s³ geplante Ecke des T-Portals fuhr seine Motoren mit dem 1 % allein auf 420,7 und 423,5 rad/s, über die 420 des Antriebs (mit starren Riemen 416,5); mit den 2,6 % der Stränge auf 414,3 und 416,8 rad/s (21. November 2026; 414,4 und 416,7, bevor sich die Läufe genau an ihrer Kreuzung trafen) (`a_jerky_corner_on_the_belt_gantry_keeps_its_motors_within_their_speed`). Die mitgelieferten Rucke halten die Anteile zwischen 1,0 und 2,1 %. Ein Arm, dessen Gelenke über die Last koppeln (`JointMachine::trains`: das M_kk jedes Gelenks bei gehaltenen anderen), schwingt bei gehaltenen Motoren tiefer als die Stränge: Die niedrigste gehaltene Eigenform des Hexapods liegt bei 183,2 Hz, seine Stränge bei 289,6 Hz. Das Ruckglied nimmt die Frequenz der Stränge zu Recht: Mit getriebenem Motor k und gehaltenen anderen gehorchen die Verdrehungen y der Gleichung M y″ + K y = M e_k a, unter einem Ruck ist also y_k′ = [K⁻¹ M]_kk j = M_kk j / K_k (K diagonal), und das ist die modale Summe der Spalte k der gehaltenen Eigenformen, Σ φ_ki (M φ_i)_k / ω_i² (K⁻¹ = Φ Ω⁻² Φᵀ); die niedrigeren Eigenformen kommen nur über das Schwingen nach dem Sprung herein, Σ |φ_ki (M φ_i)_k| / ω_i, was das s a W / w² der Obergrenze nicht enthält. In den Standardzyklen ist die Obergrenze nicht die genommene: In der Startlage beträgt der Ruck 2,8e-4 bis 7,6e-3 von a W an Tripod, Hexapod, Waferroboter und dem SCARA des Gelenkbaukastens (21. November 2026), und die Stränge halten an Tripod und Hexapod 0,0044 bis 0,015 rad/s zurück (von 620 und 615 rad/s), am Waferroboter 0,0015 bis 0,078 rad/s (von 838).
- **Die Bremsleistung**, `ratings.braking_resistor_peak_w`, wo die Konfiguration den Zwischenkreis bemisst (`dc_link_capacitance_uf`; „braking-resistor-peak“): Bremst ein Motor bei der Drehzahl ω, wird sein Moment auch auf P / |ω| gehalten, die mechanische Leistung, die beim Bremsen um die Verluste über der elektrischen liegt, die Grenze liegt also auf der sicheren Seite; ein Antriebsverband, der über ein Braking Module bremst (`drive.braking_module`), teilt P gleichmäßig auf seine Motoren auf. Bis zur Geschwindigkeit P / (m a_max) bindet das Moment des Motors, darüber die Leistung: Die auf 50 W gehaltene Einzelachse bremst mit höchstens 50 / (6,125 kg · v), 6,565 m/s² ab 1,2434 m/s (`the_braking_resistor_bounds_the_time_optimal_deceleration`; die Geschwindigkeitsstufen der Läufe machen es bis zu 4 % weicher). Ein Bremsen, das der Zwischenkreis nicht aufnehmen kann, steht nicht zur Verfügung. Die mittlere Leistung des Widerstands („braking-resistor-continuous“, über den ganzen Zyklus mit seinen Verweilzeiten) ist keine Grenze an einem Punkt der Bahn: Sie gehört zu den Grenzen über den ganzen Zyklus (unten).
- **Die eigenen Teile der Maschine** (`Machine::rigid_checks`): Für jede Prüfung aus `Machine::rating_checks` gibt die Maschine den Wert ihres Signals im starren Modell bei Werkzeuglage, -geschwindigkeit und -beschleunigung an (NaN für eine Lebensdauer oder ein Signal, das das starre Modell nicht gibt). Die Gelenkmaschinen geben die Signale ihres Mechanismus und die Kraft M q″ + h jedes Gelenks: Drehzahl und d n einer Spindel („screw-speed“, „screw-dn“), ihre Axialkraft („screw-buckling“, „screw-static“), die Vorschubkraft einer Zahnstange („rack-feed-force“). Der Plan liest jede in Ruhe, bei der Beschleunigung 1 und bei den Geschwindigkeiten 1 und 2 längs der Bahn, was c a + b v + d v² + e gibt, und hält | c a + b v + d v² + e | innerhalb der Grenze: dem Anteil der Reserve davon, wo die Größe mit der Beschleunigung wächst (wie bei den Momenten), abzüglich der zurückgehaltenen Geschwindigkeit, wo sie allein eine Geschwindigkeit ist, und ganz (mal die Marge) bei einer Grenze des Plans selbst (einem Signal `plan.`: Winkelgeschwindigkeit und -beschleunigung des Flanschs, an der geplanten Bewegung beurteilt, die das starre Modell genau gibt), abzüglich, wo sie mit der Beschleunigung wächst, dessen, was die kubischen Stücke der Steuerung zwischen den Punkten des Plans hinzufügen: Wo eine Rampe mit dem Ruck J in ein Plateau endet, schwingt der C2-Spline um bis zu 0,0851 J h über das Plateau, der kubische Hermite-Spline um 0,138 J h mit den Steigungen aus fünf Punkten und um 2/3 J h mit denen aus den Nachbarn (die er neben den Enden der Trajektorie nimmt), der Plan hält also 0,0851 (mit `profile.trajectory_spline = "hermite"` 2/3) der Änderung der Größe je Beschleunigung mal dem Ruck der Rampen (und je Achse, die das Stück biegt, dem Ruck, der ihr neben dem der Rampen bleibt) mal dem Takt zurück; die Drehung des Palettierers nutzt 9,93 ihrer 10 rad/s² (2/3 · 100 rad/s³ · 1 ms = 0,067 zurück; vor dem 17. November die 8 der Reserve, und ohne etwas für die kubischen Stücke zurückzuhalten erreichte sein zeitoptimal geplanter Zyklus 10,003). Ein Wert, der sich über der Beschleunigung nach oben krümmt (der Spulenverlust des Planarmotors geht mit dem Quadrat der Kraft), wird stattdessen durch seine Sehnen gehalten: vom Ruhewert gerade zu der Beschleunigung und zu der Verzögerung, bei der er seinen Raum erreicht, in einer Kurve auch zu diesem v²; dazwischen liegt er darunter. Der Teil b v nimmt seinen Raum auf seiner Seite mit seinem größten Wert über die Geschwindigkeiten bis zu der der Stelle weg, wie es die Reibung der Führungen tut. Ein Ruhewert über der Grenze wird abgelehnt (`error-path-rating`). Die 1,6 m lange Spindel hat ihre biegekritische Drehzahl bei 1250 1/min: Der Plan fährt sie mit 0,99 · 1250 / 60 · 0,02 m = 0,4125 m/s (`the_time_optimal_plan_keeps_the_screws_speed_rating`); eine auf 500 N bemessene Zahnstange schiebt mit dem Betriebsfaktor 1,25 80 kg mit 0,8 · 400 / 80 = 4 m/s² (`the_time_optimal_plan_keeps_the_racks_feed_force`). Die Vorschubkraft einer Zahnstange ist die Kraft durch den Wirkungsgrad, solange das Ritzel treibt, und mal ihn, solange die Last es zurücktreibt (`RackPinion::feed_force`), wo die Ruhelast gegen die Bewegung zieht, hat die Kraft also nicht die Form c a + b v + d v² + e, und die Anpassung aus den vier Ablesungen ist dort nicht exakt.
- **Die Reibung der Gelenke** (`Machine::rigid_friction` der Gelenkmaschinen: der Coulomb-Wert und der viskose Teil jedes Gelenks durch seine Übersetzung und das, was eine Spindel oder Zahnstange weitergibt), vom Raum des Motors abgezogen wie die Reibung der Führungen. Vorher ließ der Plan der Gelenkmaschinen sie weg: Die Reibung der Linearmotorachse nahm bei 6 m/s etwa 210 N ihrer 900 N, und der Lauf verlangte vom Motor 944 N („motor-peak“ 1,05).
- **Eine Marge** `profile.time_optimal_margin` (in den mitgelieferten Konfigurationen 1; höchstens 1): der Anteil jeder Grenze, den der Plan nutzen darf, zusätzlich zu den Reserven. Sie multipliziert die Momentenreserve, den Anteil des Riemens, die Drehzahlbemessungen und die Bremsleistung, 0,9 plant also bei 90 % der Grenzen (`the_time_optimal_margin_plans_at_its_share_of_the_limits`).

**Die Grenzen über den ganzen Zyklus** (`profile.time_optimal_cycle_limits`, in den mitgelieferten Konfigurationen ein; `control::cycle`). Der Plan oben wird zuerst zeitlich bestimmt und als Ganzes beurteilt: „motor-thermal“, „motor-s1“, „drive-current“, „gearbox-continuous“, „gearbox-life“, „gearbox-gearing-life“, „gearbox-thermal-speed“, „strain-wave-life“, „guide-life“, „screw-life“, „pulley-bearing-life“, „motor-bearing-life“, „gearbox-thermal“, „guide-thermal“ und „braking-resistor-continuous“, durch den eigenen Code der Prüfurteile (`analysis::verdicts`, die Verlust- und Wärmefunktionen der Antriebe, das Konto `LinkAccount` des Zwischenkreises). Die Last, die sie beurteilen, kommt aus dem starren Modell längs des Plans, Verweilzeiten und Nutzlastwechsel eingeschlossen, nicht aus einer Simulation: dessen Moment mit der Reibung der Maschine (`Machine::steady_friction`), der Prozesskraft (ein Schnitt, eine Presskraft) und den Verlusten der Getriebe. Was die Simulation hinzufügt, ist das Schwingen der Last an den Federn des Antriebsstrangs und in dessen Spiel: In den zeitoptimalen Zyklen liegt das simulierte effektive Moment der Motoren nahe einer Grenze bis zu 7 % über dem starren (an den schwach belasteten Armen des Deltas mit vier Armen 8 %, am vierachsigen Delta 12 %), und mit ausgeschaltetem `effects.joint_elasticity` innerhalb von 1,2 % am Delta mit vier Armen und 0,3 % am Rundtisch und an den Armen des Parallel-SCARA; Reibung, Momentenwelligkeit, Sättigung und die Erwärmung der Wicklung ändern es um höchstens 1 %. Wie lange eine Schwingung dauert, hängt von den Regelkreisen und den Kopplungen zwischen den Motoren ab: Eine je Motor ausgerechnete Zweimassenschwingung (`Machine::trains`) verfehlte das simulierte effektive Moment um −35 % bis +11 %, mit einer Dämpfung zwischen 5 % und dem, was die Verstärkung des Drehzahlreglers gibt, sie wird also nicht benutzt. Das Moment zählt daher um 5 % höher, am Abtrieb eines Getriebes um 12 % (seine Spitzen schwingen um die starren, um bis zu 11,5 % im kubischen Mittel), die Bremsenergie um 10 %. Das ist eine empirische Reserve, keine Schranke. Geprüft wurde sie an 60 simulierten Zyklen: den sieben im Auslieferungszustand verlangsamten Maschinen und dem SCARA und den Deltas mit drei und vier Achsen, jede wie ausgeliefert, mit der doppelten Nutzlast, einem Fünftel der Verweilzeit, einem Motor mit 0,7 der Bemessung und all dem zusammen. Jeder besteht jede Prüfung über den Zyklus, der vollste bei 0,98 seiner Grenze. Ein Zyklus, der mit diesen Reserven nicht bestehen kann, wird mit 2 % beurteilt, bevor er abgelehnt wird: So langsam schwingt nichts, und das simulierte Moment lag 1,6 % über dem starren.

Bestehen alle, bleibt der Plan, wie er ist. Wenn nicht, bekommt jeder Motor, dessen Prüfung durchfällt, ein Budget: an Moment für Wärme, Strom und Verschleiß, an Drehzahl für das, was gebremst wird, und für die thermische Drehzahl des Getriebes (eines für alle Motoren an einem gemeinsamen Zwischenkreis). Eine Prüfung, die zu keinem einzelnen Motor gehört (die Lebensdauer einer Führung, die Erwärmung eines Teils), verstellt das Budget aller. Zuerst wird der Plan ohne Budgets beurteilt, als würde er 32-mal langsamer durchfahren: Was selbst dann durchfällt, dem hilft kein Budget, und der Zyklus wird sofort abgelehnt (`error-cycle-limits`); die Lager der Riemenscheiben bleiben dabei außen vor, denn ihr Schmierfilm wächst mit der Drehzahl (a_ISO), im Kriechgang können sie also kürzer halten. Sonst werden alle Budgets gemeinsam verstellt, jedes nach dem Potenzgesetz durch seine letzten beiden Pläne (beim ersten Mal nach dem Quadrat des Effektivwertgesetzes), bis jede Prüfung bei 0,98 bis 1 ihrer Grenze liegt oder sich die Zeit nicht mehr ändert, in höchstens 12 Plänen, sofern einer von ihnen besteht. Was zurückgegeben wird, hat als Ganzes bestanden. Die Maschine wird je Bahn einmal gelesen und jeder Plan nur zeitlich neu bestimmt.

Das Momentenbudget b ist, was ein Motor neben dem Moment geben darf, das das Werkzeug hält, und es fällt mit der Geschwindigkeit als b sqrt(1 − v / V), V = sqrt(3 a₀ L / 8), a₀ die Beschleunigung, die b im Stillstand gibt, und L die Länge der Bahn. Das ist der kleinste Kupferverlust für die Zeit: Mit dem Preis λ des Verlusts gibt die Hamilton-Funktion 1 + λ a² − 2 λ a · a + p v = 0 a² = (1 + p v) / λ, jede Bewegung eines Zyklus beginnt also mit demselben a₀ = 1 / sqrt(λ), wie lang sie auch ist, und von Ruhe zu Ruhe ist ihre Geschwindigkeit eine Parabel, deren Scheitel V ist. Eine unveränderliche Reibung oder ein unveränderliches Gewicht lässt das, wie es ist. Bei einer Achse und einer Trägheit ist der Verlust ∫ a² dt über einen Weg d in der Zeit T gleich 12 d² / T³; ein Trapez aus Dritteln braucht 13,5, ein Dreieck 16. An der starren Einzelachse (0,8 m, 0,3 s Ruhe, 0,13 A Effektivwert erlaubt) ist das Optimum 1,0095 s, ein Trapez 1,0415 s, der Plan 1,0190 s: 0,9 % über dem Optimum (`a_time_optimal_line_under_an_rms_limit_takes_the_hand_calculated_least_loss_time`). Die Linearmotorachse, deren Reibung, Eisenverlust und Ruckgrenze die Handrechnung weglässt, liegt bei 0,770 s gegen 0,768 s eines numerischen Optimums (ein quadratisches Programm über die Beschleunigungen der Bewegungen, bei gleicher effektiver Kraft und Ruckgrenze). Bei mehreren Motoren, einer Geschwindigkeitsgrenze oder einer veränderlichen Trägheit liegt das Gesetz nahe am Optimum, ohne dass es als solches bewiesen wäre. Gegen eine Abtastung von 49 × 49 Paaren von Budgets war der Plan (bis auf das Gitter der Abtastung, 0,3 %) so schnell wie der beste bei den beiden Armen des Parallel-SCARA und bei Moment und Drehzahl von Rundtisch und Linearmotorachse und 0,4 % langsamer bei der fliegenden Säge.

Eine Bahn (`--time-optimal`, OPC UA, die App) wird beurteilt, wie ihre Analyse sie beurteilt: immer wieder gefahren mit 0,3 s Ruhe danach: Die Gerade des D3 quer über seinen Bereich dauert 0,423 s, wo die 0,414 s des Plans ohne diese Grenzen an „motor-thermal“ (119 von 100 K) und „braking-resistor-continuous“ (127 von 100 W) durchfallen. Ein Programm, dessen jede Bewegung einen Vorschub hat, wird nicht beurteilt: Der Plan kann es nicht verlangsamen. Ebenso wenig ein Zyklus mit einer Kurvenscheibe oder einem Förderband (`[conveyor]`): Die Kurve oder das Band gibt seine Bewegung vor. Die Budgets eines Zyklus werden gesucht, wenn die Simulation aufgebaut oder ihre Konfiguration geändert wird; das braucht einen Plan mehr als zuvor, wo nichts bindet, und etwa 3 bis 12, wo etwas bindet: 0,1 bis 0,5 s Prozessorzeit an den mitgelieferten Maschinen (0,4 s am URDF-Arm, 0,2 s am Parallel-SCARA). Der Palettierer und der räumliche Seilroboter brauchen mit oder ohne diese Grenzen 2,5 s, zum Lesen ihrer Bahnen.

**Lebensdauern und die Wärme der Teile** (seit dem 24. Dezember 2026). Die Last einer Führung längs des Plans ist die aus `Machine::rigid_guide_loads`, die eines Scheibenlagers der Zug des Riemens in Ruhe in der Lage (was das Beschleunigen der einen Seite hinzufügt, nimmt es der anderen), die Schädigungsrate einer Spindel oder eines Wellgetriebes die aus `Machine::rigid_checks` mit der stationären Reibung in ihrer Last; ihre kubischen Mittel über den Weg geben die Lebensdauern nach den Formeln der Prüfurteile. Der Teil einer Last, der vom Beschleunigen kommt, zählt um 12 % höher, wie an den Getrieben, die Last einer Scheibe, einer Spindel oder eines Wellgetriebes als Ganzes um 2 %. Die beiden Hälften einer vorgespannten Mutter zählen mit der Summe ihrer Raten, das sind bis zu 7 % mehr Last, als die Formel des Paares gibt. Eine Lebensdauer kann auf zwei Wegen binden: über die Last, die das Momentenbudget senkt, und über die Stunden, die ein langsamerer Zyklus streckt; eine Last, die nur ruht (der Wagen der Einzelachse), lässt den Weg je Stunde übrig, und der Plan fährt die Gerade dann mit der mittleren Geschwindigkeit, die die Lebensdauer erlaubt (von Hand 0,8 m in 1,0334 s für 20 000 h bei C = 373,6 N, `a_time_optimal_line_under_a_guides_life_takes_the_hand_calculated_time`). Mit `effects.part_heating` ist die Endübertemperatur jedes Getriebes und jeder Führung ihr Wärmewiderstand mal ihrem mittleren Verlust: im Getriebe das Schleppmoment an seinem Eingang und das, was die Zähne und eine Zahnstange oder Schnecke dahinter von dem nehmen, was sie weitergeben (beim Bremsen abzüglich dessen, was die Reibung dahinter schon genommen hat), in der Führung ihre Reibung mal ihrer Geschwindigkeit. Diese Wärme geht mehr mit dem Quadrat der Höchstgeschwindigkeit als mit dem Moment, also hält sie ein Drehzahlbudget ein, und das Profil ist ein Trapez, keine Parabel (`a_time_optimal_line_under_a_gearboxs_rise_takes_the_hand_calculated_time`). Gegen die simulierten Zyklen liegen die vorhergesagten Lebensdauern beim 0,6- bis 1,1-Fachen der simulierten, wo die Last eine ist, die verschleißt (an den Führungen des T-Portals, deren Last mit dem Gieren der Brücke schwingt, beim 1,3-Fachen), die vorhergesagten Erwärmungen beim 0,95- bis 1,2-Fachen. Verlangt man das 1,3-Fache der Stunden, die ihr am kürzesten haltendes Teil bei voller Geschwindigkeit erreicht, fahren der Lineardelta, die Plattform auf Spindeln, die Spindelachse und der SCARA langsamer und erreichen sie in der Simulation (`a_cycle_is_slowed_to_the_life_asked_for`).

Nicht im Plan: das Einschwingen an den Zielen, eine eigene Prüfung, zu der die Maschine keinen starren Wert gibt (die Hubwerksbremse des Krans, die Hubspindel des Parallel-SCARA), was allein die Schwingung auf ein schwach belastetes Handgelenkgetriebe legt, und was immer das vollständige Modell über die Reserven hinaus zum starren hinzufügt. Ein kurzes Stück, dessen Geschwindigkeitskurve schneller in sein Ende hinein steigt, als ihr ein Lauf vom Ende her mit dem Ruck folgen kann (das Absenken um 25 mm des Deltas mit vier Armen aus seiner Ablagelage, 195 m/s² gegen 2500 m/s³), wurde als Kriechen abgelehnt, bis der Lauf auf die langsamste Geschwindigkeit des restlichen Stücks steigen durfte. Es wird seither geplant, und ein Lauf hält sich nicht mehr an Stellen jenseits seines eigenen Endes: 25 mm, deren Höchstgeschwindigkeit gleichmäßig von 0,1 auf 2 m/s steigt, dauern 0,074 s (vor dem 26. Dezember 0,263 s), wo der Ruck allein 0,068 s erlaubte.

Test über die Maschinen (`crates/sim-machines/tests/time_optimal.rs`, ein Test je Maschine aus `MACHINES`): Der Zyklus jeder Maschine, mit `profile.cycle_timing = "time_optimal"` geplant, gefahren und mit der mitgelieferten Konfiguration beurteilt, besteht jedes Prüfurteil, das der Plan einhält („motor-peak“, „motor-speed“, „drive-peak-current“, „gearbox-peak“, „pulley-torque“, „gearbox-input-speed“, „guide-load“, „belt-tension“, „belt-least-tension“, „braking-resistor-peak“, die über den ganzen Zyklus und die eigenen Prüfungen der Maschine mit einem starren Wert).

**Ruck längs der Bahn.** Auf einer Geraden dürfen die Rampen die Ruckgrenzen der Achsen ganz nutzen: j_ramp = min über die Achsen von J_i / | p′_i |. Auf einer Kurve bekommen sie 0,4 des kleinsten Werts davon über das Stück, und der Rest der Grenze jeder Achse ist für die Glieder aus Geschwindigkeit und Beschleunigung (die dritte Grenze), wie `curved` sie für den Plan innerhalb der Achsgrenzen aufteilt.

**Die Geschwindigkeitskurve.** Jedes Stück bekommt eine Kurve der höchsten Geschwindigkeit, der es folgen darf (`path::smoothed`, als Quadrate x der Geschwindigkeit an seinen Stellen): Sie beginnt mit den Höchstgeschwindigkeiten der Stellen und wird nur gesenkt, in Durchgängen vorwärts und rückwärts, bis ihre Beschleunigung x′ / 2 innerhalb von 0,9 dessen liegt, was die Stellen bei ihrer Geschwindigkeit erlauben (wo eine langsame Stelle zum Bremsen zu schnell käme, kommt die Kurve rechtzeitig auf sie herunter), und ihr Ruck, v mal die Änderung von x′ / 2 je Meter, innerhalb der Hälfte von j_ramp (eine zu scharfe Spitze wird auf die Grenze gesenkt, eine zu scharfe Senke bekommt gesenkte Flanken). Sie fällt nie unter die Höchstgeschwindigkeit der langsamsten Stelle. Der Rest von Beschleunigung und Ruck ist dafür da, dass ein Lauf die Kurve einholt und ihren Biegungen folgt (`the_speed_curve_comes_down_to_a_slow_place_within_its_acceleration_and_jerk`: von einer Stelle mit 0,5 m/s unter Stellen mit 1 m/s, 10 m/s² und 10 mm Abstand steigt x 0,25, 0,43, 0,61, 0,79, 0,97, 1 m²/s²).

**Die Läufe.** Zwischen den Geschwindigkeiten an seinen Übergängen fährt ein Stück: zwei Takte gleichbleibend, wo ein Übergang in Fahrt durchlaufen wird, einen Lauf hinauf von seinem Anfang zu seiner Höchstgeschwindigkeit, Konstantfahrt, einen Lauf hinab zu seinem Ende (`path::follow`; der Lauf hinab wird vom Ende rückwärts unter den Grenzen für das Bremsen geplant). Ein Lauf wird in Schritten von einem Viertel des Profiltakts mit konstantem Ruck je Schritt integriert. In jedem Schritt steigt die Beschleunigung mit j_ramp, soweit es drei Dinge erlauben: die größte Beschleunigung, die die Stellen voraus erlauben (auf 32 Geschwindigkeitsstufen zwischen null und der höchsten der Kurve ausgerechnet, jede Momentenzeile bei ihrer ungünstigsten Geschwindigkeit bis zur Stufe, die Ruckgrenze bei der Stufe; der Lauf nimmt die Stufe der höchsten Geschwindigkeit, die er erreicht, wenn seine Beschleunigung von dort auf null fällt, v + a² / (2 j_ramp); vor der Stelle, an der sie fällt, um j_ramp mal die kleinste Zeit zwischen zwei Stellen gesenkt, damit der Ruck ihr folgen kann); dass sie noch auf null fallen kann, gerade wenn die Geschwindigkeit die Höchstgeschwindigkeit erreicht ((a + Δa)² ≤ 2 j_ramp (top − v)); und dass sie noch mit dem Ruck, der neben dem der Kurve selbst bleibt, auf die Geschwindigkeitskurve herunterkommen kann (y² ≤ 2 k g für die Beschleunigung y über der der Kurve und den Abstand g zu ihr), es sei denn, ein sofortiges Fallen auf null hält die Geschwindigkeit den ganzen Weg unter der Kurve. Ein Lauf steigt also längs der größten Beschleunigung, trifft die Geschwindigkeitskurve, folgt ihr hinauf und hinab und geht auf die Höchstgeschwindigkeit; bis er für sie bremst, ist es derselbe Lauf, wie hoch sie auch ist. Auf einer Geraden mit konstanten Grenzen ist das bis auf einen Bruchteil eines Schritts die ruckbegrenzte Rampe des Plans innerhalb der Achsgrenzen.

**Die Höchstgeschwindigkeit** eines Stücks ist die höchste bis zum Höchsten der Kurve, für die beide Läufe sie erreichen, bevor sie sich treffen, und die Konstantfahrt dazwischen an jeder durchfahrenen Stelle zulässig ist, durch Halbieren auf 1e-9 davon gefunden. Eine höhere, die passt, ist die schnellere, da die Läufe dieselben sind, bis sie für sie bremsen.

**Zusammentreffen auf der Kurve** (`curve_join`). Wo sich die Läufe träfen, während die Geschwindigkeitskurve noch steigt oder fällt, lässt eine Höchstgeschwindigkeit ohne Beschleunigung den Plan unterhalb ihres Treffpunkts konstant fahren, und ein Stück, das irgendwo unter beide Endgeschwindigkeiten abbremsen muss, hat gar keine. Jedes Stück wird also auch mit zwei Läufen ohne Höchstgeschwindigkeit geplant, von denen jeder der Kurve folgt, soweit das Stück reicht (er zielt 0,1 % unter sie, da er von beiden Seiten auf sie kommt; einer, der über die Kurve gerät, begann schneller, als die Kurve ihn abbremsen lässt, und wird abgelehnt), an der ersten Stelle verbunden, an der der Lauf vom Anfang so schnell ist wie der Lauf vom Ende: Dort sind beide auf der Kurve, mit ihrer Geschwindigkeit und Beschleunigung (auf 0,02 % und den Ruck von vier Schritten), und der Plan wechselt unmittelbar von einem zum anderen. Genommen wird die schnellere der beiden Zeitplanungen. Test: `a_path_without_the_forced_cruise_is_quicker_than_with_it`.

**Übergangsgeschwindigkeit.** Ein Übergang wird nicht schneller durchfahren, als `junction_speed` erlaubt (der Sprung der Raten der Achsen, wie innerhalb der Achsgrenzen) und als es die Geschwindigkeitskurve jedes der beiden Stücke am Übergang erlaubt (an seiner letzten oder ersten Stelle, von wo die Kurve noch abbremsen kann), und nicht schneller, als ein Lauf von dort in jedes der Stücke nach seinen zwei gleichbleibenden Takten seiner Kurve folgen kann; die Vorausschau senkt sie dann, bis beide Stücke passen. Vor dem 14. November war sie nicht schneller als die langsamste Stelle jedes der beiden Stücke: Zwei tangentiale Bögen von 0,2 und 0,1 m Radius, der zweite nur an seinem fernen Ende langsam (0,05 m/s), werden nun mit sqrt(0,5 · 100 · 0,001 / 5) = 0,1 m/s verbunden, der eigenen Grenze des Übergangs, nicht mit 0,05 m/s (`the_junction_of_two_arcs_is_passed_at_the_hand_calculated_speed`). Wo die Geschwindigkeiten aus der Vorausschau ein Stück lassen, das nicht passt, fallen die beiden Übergänge dieses Stücks auf die frühere Regel zurück (wo diese langsamer ist), und die Vorausschau läuft noch einmal, solange nicht passende Stücke übrig sind (höchstens einmal je Stück; danach die ganze Bahn wie vor dem 14. November, was bis dahin beim ersten solchen Stück geschah).

**Singularitäten.** Wo die inverse Kinematik keinen endlichen Winkel gibt, oder ein Motor je Weg längs der Bahn mehr dreht als seine Höchstdrehzahl mal 1000 s durch die Länge des Stücks (`singular_turn`: Es müsste langsamer gekrochen werden als die Länge über 1000 s; höchstens 1e6 rad je Meter: 400 rad/s auf einem Stück von 2 m geben 2e5), oder der Plan mehr als 1000 s dauerte (`PLAN_LONGEST`) (ein Kriechen nahe einer Singularität, eine Lage je Takt ohne Schranke), wird die Bahn abgelehnt (`error-path-singular`; `the_time_optimal_plan_refuses_a_crawl_that_would_take_unbounded_poses`).

**Lange Pläne.** Auch ein Plan innerhalb der Achsgrenzen, wie ihn ein Programm mit Vorschub bekommt, von mehr als zehn Millionen Lagen (2,8 Stunden bei einem Profiltakt von 1 ms) wird abgelehnt (`error-path-long`; `programs_beyond_any_plan_are_refused_in_bounded_time` in sim-machines): Ein Vorschub von 0,000001 mm/min würde sonst geplant, bis der Speicher voll ist.

**Zyklen** (`profile.cycle_timing = "time_optimal"`). Jeder Zyklusabschnitt wird so geplant, von Ruhe zu Ruhe, ab dem Ende des vorigen Abschnitts: der gerade Weg als eine Gerade, ein Abschnitt mit Zwischenpunkten längs seiner Bahn. Eine Konfiguration, deren Abschnitt sich vom vorigen aus nicht so planen lässt, wird abgelehnt (`profile.cycle_timing`); der erste Abschnitt, von der Startlage aus, fällt auf die Zeitplanung innerhalb der Achsgrenzen zurück, wo er abgelehnt wird. Der Abschnitt 0,1 → 0,9 m der Einzelachse dauert 0,8 / v + v / a + a / j = 0,71970 s mit 0,8 · 0,5 N m und v = 1,2434 m/s (vor dem 15. November 0,71404 s bei 1,256 m/s) (`a_time_optimal_cycle_segment_takes_the_hand_calculated_time`).

Jede geplante Lage hält also das Moment jedes Motors aus dem starren Modell innerhalb seiner Kennlinie abzüglich dessen, was die Reserve zurückhält, die Drehzahl jedes Motors innerhalb seiner Höchstdrehzahl, jedes bemessene Getriebe, jede Riemenscheibe und Führung innerhalb der Bemessung und den Ruck jeder Achse innerhalb ihrer Grenze. Die Tests prüfen das an den geplanten Lagen durch Differenzen über einen Takt, mit einer Marge von 0,1 %. Eine Bahn zu planen dauert 2 bis 21 ms (Release-Build; siehe die Tabelle in docs/development/PROGRESS.md), gegen 0,2 bis 1 ms mit einer Grenze je Stück.

Wo an einer Stelle der Bahn schon das Haltemoment über der Reserve liegt, wird die Bahn abgelehnt (`error-path-torque`).

**Die Riemenkraft als Grenze.** Wo die Konfiguration den Riemen bemisst (`ratings.belt_max_tension_n`, `belt_min_tension_n`), gibt das starre Modell an jeder Stelle auch die Kraft jedes Riemenabschnitts an (`Machine::rigid_tensions`). Sie ist linear in der Beschleunigung, T = c + g · Beschleunigung: Der Riemen zieht die bewegten Massen (nicht Scheiben und Rotoren) und behält seine Länge, Σ (T_i − P) L_i = 0 über die geometrischen Abschnittslängen (das elastische Gesetz in erster Ordnung in T / EA). T-Portal, mit F_x = (m_X + Umlenkrollen + Kette) a_x und F_z = (m_Z + Umlenkrolle) a_z + m_Z g:

```text
d1 = −((F_x + F_z) L2 / 2 + F_x L3) / (L1 + L2 + L3)      d3 = d1 + F_x      d2 = d1 + (F_x + F_z) / 2      T_i = P + d_i
```

Einzelachse, F = (m + Kette)(a + g sin Steigung): T1 = P − F L2 / (L1 + L2), T2 = P + F L1 / (L1 + L2). Jeder Abschnitt ist an jeder Stelle eine weitere Zeile der Grenzen, mit demselben Raum auf beiden Seiten (die Schwingung des Riemens nach einer Kraftänderung schlägt ebenso weit in die andere Richtung aus, unten):

```text
| g · (a p′ + v² p″) |  ≤  profile.tension_reserve · min( T_max − m − c,  c − T_min − m ),   m = profile.tension_margin_n
```

Die Marge m und der Anteil sind für das, was das starre Modell weglässt. Die Marge ist die Führungsreibung, die der Riemen zieht, ungefähr ein fester Betrag (Coulomb plus viskos bei Höchstgeschwindigkeit: 31 N am Standard-T-Portal). Der Anteil (0,5) ist für die Schwingung des Riemens: Eine Änderung der Beschleunigung Δa in einer Rampe der Zeit T_r lässt an einer schwach gedämpften Eigenform der Kreisfrequenz ω einen Ausschlag von g Δa |sin(ω T_r / 2) / (ω T_r / 2)| zurück, bis zu g Δa selbst, wenn die Rampe schnell gegen die Periode ist, die dynamische Kraft des vollständigen Modells ist also bis zum Doppelten der starren. Ein Anteil von 0,8 ohne Marge (bis zum 13. November 2026) ließ das vollständige Modell die Bemessung überschreiten: 331,4 N bei einer Bemessung von 330 N mit den voreingestellten 100 m/s³, 405,5 N bei 400 N mit 2000 m/s³, und die schlaffe Seite erreichte 0 N (−117 N mit ausgeschaltetem `belt_slack`: Der Riemen schwingt nach einer Ecke mit etwa 18 Hz). Mit 0,5 und der Marge hielt das vollständige Modell beide Bemessungen auf jeder am Standard-T-Portal, 40 m/s² und 2 m/s, probierten Bahn, Bemessung (330 bis 1500 N) und Ruckgrenze (100 bis 5000 m/s³) ein (`the_full_model_keeps_the_belt_ratings_on_a_time_optimal_plan_at_high_jerk`; `the_time_optimal_plan_keeps_the_belt_within_its_tension_limit`: 6,355 m/s² am fernen Ende der Geraden von Hand, 7,05 m/s², wo sie beschleunigt (6,328 und 7,02, bevor die senkrechten Trume des Riemens Z belasteten), jede dort genommen, wo sie ist, 358 N am vollständigen Modell; ohne die Grenze 19,3 m/s² und 423 N). Das ist ein durch diese Läufe gestütztes Urteil, kein Beweis: Mehrere schnelle Rampen nacheinander können ihre Ausschläge addieren. Eine Bahn, auf der schon die Haltekraft über einer Bemessung abzüglich der Marge liegt, wird abgelehnt (`error-path-tension`). Die mitgelieferten Beispiele sind bei ihren Achsgrenzen nicht vom Riemen begrenzt; die Ecke des Benutzerhandbuchs bei 2000 m/s³ ist es (0,78 s → 0,80 s plus Ruhe mit einer Grenze je Stück, 0,79 s Punkt für Punkt; vorher wurde der Riemen schlaff).

Annahmen und Grenzen: das starre Modell, also weder Reibung noch Elastizität (dafür sind Marge und Anteil da); die Geschwindigkeits- und Beschleunigungsgrenzen der Achsen spielen keine Rolle; der Plan ist nicht als der schnellstmögliche bewiesen: Die beiden Läufe eines Stücks treffen sich in einer Konstantfahrt ohne Beschleunigung, wo sie sich treffen, während die Geschwindigkeitskurve noch steigt oder fällt, liegt die Höchstgeschwindigkeit also ein wenig unter ihrem Treffpunkt; die Geschwindigkeitskurve behält 0,1 der Beschleunigung und die Hälfte des Rucks, damit der Lauf sie einholt, und ihre Durchgänge enden bei einer Änderung von 1e-7 davon (höchstens 300); die Beschleunigungsgrenze eines Laufs wird bei der ungünstigsten Geschwindigkeit bis zu seiner Geschwindigkeitsstufe genommen (32 Stufen); auf einer Kurve bekommen die Rampen den Anteil des Rucks, den ihre Biegungen bei den eigenen Obergrenzen des Stücks für Geschwindigkeit und Beschleunigung lassen, mindestens 0,4 (eine schwache Kurve behält fast alles), und die drei Glieder des Rucks werden jedes nach seiner Größe begrenzt; die Grenzen werden an Stellen im Abstand von 2 mm gelesen und dazwischen als gerade genommen, mit 0,02 % zurückgehalten; ohne Bahntoleranz kriecht er in einen Bogen wie der Plan innerhalb der Achsgrenzen; was über einen ganzen Zyklus beurteilt wird, steht nur mit `profile.time_optimal_cycle_limits` im Plan (die Riemenkraft, der Strom des Antriebs, Moment und Antriebsdrehzahl des Getriebes und Moment der Riemenscheibe, die Last der Führungen, die Bremsleistung, die Reibung der Gelenke und die eigenen Teile der Maschine stehen darin, oben); die Nutzlast ist, wie die Maschine sie beim Planen hat. Bis zum 14. November 2026 fuhr ein Stück mit einer Geschwindigkeit zwischen zwei Rampen konstant (wo seine Geschwindigkeitsgrenze dazwischen stieg und fiel, mit der niedrigsten), durchlief eine Stelle, die langsamer als seine Höchstgeschwindigkeit war, mit höchstens 0,9 der Geschwindigkeit dieser Stelle, nahm die schnellste von 16 + 16 Höchstgeschwindigkeiten, las die Grenzen jeder Rampe bei deren ungünstigster Geschwindigkeit bis zur höchsten und nahm die niedrigste von drei benachbarten Stellen; der Strom des Antriebs, das Getriebe, die Riemenscheibe und die Führungen wurden erst nach dem Planen beurteilt. Das Splinebeispiel des Benutzerhandbuchs dauerte damals 1,380 s (1,340 s am 17. November 2026, 1,349 s am 16. November), die Gerade des T-Portals bei 300 m/s³ und einem Riemen von 400 N 0,851693 s (0,851565 s am 14. November, 0,857 s seit der eigenen Masse des Riemens), die Gerade des Deltas quer über seinen Bereich 0,411 s, wobei die 0,8 · 15 N m seiner Motoren über die Übersetzung 20 bis zu 240 N m an Getrieben zuließen, die auf 192 N m M2max bemessen sind (0,434 s bei dieser Bemessung; 0,412 s mit den 278 N m, auf die das mitgelieferte SP+ 100 damals bemessen war; beide ohne die Grenzen über den Zyklus). Bis zum 13. November 2026 hatte der Plan je Stück eine Geschwindigkeits- und eine Beschleunigungsgrenze aus neun Lagen, auf Bögen 3 : 4 : 5 aufgeteilt: Gerade, Bogen, Gerade des Benutzerhandbuchs dauerten 1,429 s (nun 1,397 s), sein Splinebeispiel 1,674 s (nun 1,381 s), eine Gerade quer über den Bereich des Deltas 0,429 s (nun 0,415 s). Bis zum 12. November 2026 war dies die klassische zeitoptimale Parametrierung auf einem Gitter von Punkten, ohne Ruckgrenze und durch einen gleitenden Mittelwert geglättet (`profile.path_smoothing_s`, das es nicht mehr gibt). Sie war schneller (0,69 s gegen 1,43 s bei Gerade, Bogen, Gerade des Benutzerhandbuchs) und überschritt auf Bögen die Grenzen der Motoren, auf kurzen um ein Vielfaches.

## Input Shaper

Quelle: `shape` in [`control.rs`](../../crates/sim-components/src/control.rs).

Quelle: die Impulse in [`shaper.rs`](../../crates/sim-components/src/shaper.rs).

`effects.input_shaping`: ein Shaper auf den Lage-, Geschwindigkeits- und Beschleunigungssollwerten. Der geformte Sollwert ist eine gewichtete Summe von Kopien des Plans bei Vielfachen einer halben gedämpften Periode (`profile.shaper_type`, als Vorgabe ZVD: drei Kopien, jetzt, vor einer halben und vor einer ganzen Periode). Mit `profile.shaper2_frequency_hz` über 0 wird ein zweiter Shaper derselben Art (seine Dämpfung `shaper2_damping`) mit dem ersten gefaltet: Kopien bei den Summen der Verzögerungen beider Shaper mit den Produkten ihrer Gewichte; jeder Eintrag in `profile.shaper_modes` fügt einen weiteren hinzu. Der erste und der zweite wirken auf die Achsen in `profile.shaper_axes` (alle, wo sie leer ist), ein Eintrag in `shaper_modes` auf seine eigenen `axes` (alle, wo er keine hat): Jede Achse faltet die Eigenformen, die auf sie wirken, Achsen können also Shaper eigener Frequenz und Dämpfung haben. Bei einer ungedämpften Eigenform bei f a lässt ein ZVD-Shaper bei f_s ohne Dämpfung |H| = cos²(π f / (2 f_s)) der Schwingung übrig, zwei gefaltete das Produkt ihrer Werte.

| Art | Ungedämpfte Gewichte bei 0, T/2, T, 3T/2 | Rest bei der Auslegungsfrequenz, bei ±20 % |
|---|---|---|
| `zv` | 1 : 1 | 0, cos(0,4 π) = 0,309 |
| `zvd` | 1 : 2 : 1 | 0, 0,095 |
| `zvdd` | 1 : 3 : 3 : 1 | 0, 0,030 |
| `ei` | (1+V)/4 : (1−V)/2 : (1+V)/4 | V, \|0,475 + 0,525 cos(0,8 π)\| = 0,0503 bei V = 5 % |
| `ei2` (EI mit zwei Höckern) | A : 1/2 − A : 1/2 − A : A, A = (3X² + 2X + 3V²)/(16X), X = (V² (sqrt(1 − V²) + 1))^(1/3) | 0, Höcker von V zu beiden Seiten |

V ist `profile.shaper_ei_tolerance`. Gedämpft wird das Gewicht i von ZV, ZVD und ZVDD mit K^i multipliziert (und alle durch ihre Summe geteilt): Das hebt das Abklingen zwischen den Kopien auf, der gedämpfte Shaper des Lehrbuchs, der bei der Auslegungsfrequenz nichts übrig lässt. Die gedämpften EI-Shaper werden gelöst, nicht gewichtet (das Gewichten ließ bei der Auslegungsfrequenz V K^n / Σ a_i K^i übrig, 0,0424 bei V = 0,05 und ζ = 0,05): Mit r der Frequenz der Eigenform durch die Auslegungsfrequenz und g = ζ / sqrt(1 − ζ²) ist die verbleibende Schwingung |G(r)|, G(r) = Σ A_i exp(π r (t_i − t_n) g) exp(i π r t_i), t_i in halben gedämpften Perioden. Die Unbekannten des EI sind A_1, A_2, t_2, t_3 und seine beiden Nullstellen r_1, r_2 an den Flanken, seine sechs Gleichungen G(r_1) = G(r_2) = 0, |G(1)| = V und d|G|/dr = 0 bei 1; die des EI mit zwei Höckern sind A_1..A_3, t_2..t_4, seine äußeren Nullstellen r_l, r_h und die Höcker r_a, r_b, seine zehn Gleichungen G = 0 bei 1, r_l und r_h und |G| = V mit Steigung null an jedem Höcker. Das Newton-Verfahren löst sie ab der ungedämpften geschlossenen Form, in Schritten von höchstens 0,01 zur Dämpfung geführt, auf 1e-12 bei der Auslegungsfrequenz; gedämpft ist der EI mit zwei Höckern der von Singhose (dessen Kurvenanpassung für V = 5 % die gelösten Amplituden auf 6e-4 und die Zeiten auf 2 % bis ζ = 0,2 trifft). Wo die Iteration nicht konvergiert (Dämpfung nahe 1), springt der gewichtete Shaper ein. Die Restschwingung eines Shapers ist gegen das e^(−ζωt_n) sqrt(C² + S²) von Singer und Seering geprüft, C und S die Summen von A_i e^(ζωt_i) cos und sin(ω_d t_i).

```text
K       = exp( −ζ · π / sqrt(1 − ζ²) )
T_half  = 1 / ( 2 · f · sqrt(1 − ζ²) )
shaped(t) = ( plan(t) + 2K · plan(t − T_half) + K² · plan(t − 2 T_half) ) / (1 + K)²
```

f `shaper_frequency_hz`, ζ `shaper_damping` (der ZVD; die anderen Arten ebenso mit ihren Gewichten). Eine Kopie zwischen zwei Profiltakten ist der Plan selbst in diesem Augenblick, nicht eine Interpolation der Takte darum herum: Der Shaper behält die Bewegung, die jeden gespeicherten Takt gemacht hat (eine Bewegung mit ihrem überschliffenen Ausläufer, eine Bahn, eine Kurvenscheibe, einen Förderbanddurchgang, eine Stopprampe, einen Sollwert von außen), und rechnet sie dort aus, wie es der Profilgenerator zu einem Takt tut; wo der Plan stand (Leerlauf, Verweilen, Warten auf ein Teil), ist er, wo ihn der Takt davor gelassen hat. Die Kopien tragen also keinen Interpolationsfehler, und bei konstanter Periode springt der geformte Sollwert je Takt um nicht mehr, als es der Plan tut (ein kubisches Stück durch die Takte überschwang die Geschwindigkeitsgrenze um 2,6e-9 davon, wo die Beschleunigung endete, Geraden knickten die geformte Beschleunigung). Die Gewichte ergeben zusammen eins, sobald der Plan einen ganzen Shaper lang stillgestanden hat, ist der Sollwert also genau der Plan. Wo ein Zyklusabschnitt eine Verweilzeit hat oder die Nutzlast schaltet, warten beide, bis der geformte Sollwert angekommen ist, die aufgerundete Länge des Shapers der längsten Achse in Profiltakten nach dem Plan (ZVD ceil(2 · T_half / Takt), mit einem zweiten ZVD ceil(2 · (T_half + T_half,2) / Takt)); die Prozesskraft beginnt mit dem Verweilen. Abschnitte ohne Verweilzeit und ohne Greiferaktion laufen mit dem Plan weiter. Eine einfache Bewegung (`Move`) ist nicht mehr beschäftigt, wenn ihr Plan angekommen ist.

Mit `effects.shaper_follows_pose` ist die halbe Periode des ersten Shapers die der Resonanz, die die Maschine für die geplante Lage meldet, und die eines zweiten Shapers (`shaper2_frequency_hz` über 0) die der zweiten Eigenform der Maschine dort unter denen, auf die ein Shaper wirkt (`Machine::sway_modes`: als Vorgabe `modes`; der Kran gibt allein sein Pendeln, das der Last und mit der Unterflasche das obere des Doppelpendels, nicht das Springen der Last an ihrem Seil, das ohne die Unterflasche als zweite in seiner Liste steht: 8,30 Hz in der Startlage); eine, die die Maschine nicht meldet, bleibt bei ihrer Frequenz. Das T-Portal meldet zwei Eigenformen, die Einzelachse eine. `sim-cli modes` und das Einstellfeld der App zeigen sie über den Hub einer Achse. Ihre Resonanz hängt auch von der Nutzlast ab: Schließt der Greifer zu Beginn eines Verweilens, fällt sie (am Delta D3 von 41,5 auf 27,2 Hz, am Palettierer von 10,63 auf 8,29 Hz). Die Periode springt nicht mit: Ein Sprung der Verzögerungen liest die Kopien auf einmal an anderen Punkten des Plans ab, ein Sprung des Sollwerts, wo immer der Plan nicht den ganzen Shaper lang stillgestanden hat (der Plan des Palettierers steht beim Aufnehmen 3 ms; die Periode festzuhalten, solange der Plan stand, und die neue zu nehmen, wenn er sich bewegte, ließ den Sollwert um 16 µm gegen seine Geschwindigkeit springen, und sofort genommen reichte die längere Periode in das Heben des D3 zurück und nahm einen angekommenen Sollwert um 0,1 mm weg). Eine Änderung der Maschine wird von einer der Lage unterschieden, indem die Maschine noch einmal bei der Lage des letzten Takts gefragt wird. Ab diesem Takt gehen die halben Perioden über den quintischen Übergang 10u³ − 15u⁴ + 6u⁵ von der alten zur neuen, über 1,875 · Δτ_max / 0,1 (Δτ_max die Änderung der längsten Verzögerung), so dass sich keine Verzögerung schneller ändert als ein Zehntel der verstreichenden Zeit (`SHAPER_RAMP_RATE`; jede Kopie läuft mit dem 0,9- bis 1,1-Fachen des Tempos des Plans). Die Verzögerungen behalten eine stetige erste und zweite Ableitung, und die Geschwindigkeits- und Beschleunigungssollwerte sind die eigenen Raten der geformten Lage, mit dem (1 − τ̇_i) und τ̈_i jeder Kopie (x_s' = Σ A_i v (1 − τ̇_i), x_s'' = Σ A_i (a (1 − τ̇_i)² − v τ̈_i), v und a die des Plans vor τ_i). Da sich jede Verzögerung langsamer ändert, als die Zeit vergeht, geht der Augenblick, den jede Kopie liest, nur vorwärts: Ein angekommener Sollwert bleibt auf seinem Ziel, während die Periode in Ruhe übergeht. Während der Rampe liegt der Shaper zwischen der alten und der neuen Resonanz, und ein Verweilen oder Greifen wartet auf die längere der beiden Spannen. Ohne eine Änderung der Maschine läuft keine Rampe: Eine konstante Periode und eine, die allein der Lage folgt, formen wie zuvor.

Eine in einer laufenden Simulation geänderte Shapereinstellung (der Schalter, die Frequenz, die Dämpfung, das Folgen der Lage) wird zurückgehalten, bis der Plan stillsteht und der Speicher des Shapers nichts als diese Lage enthält. Dann ist der Sollwert mit dem alten wie mit dem neuen Shaper der Plan und springt nicht. In Fahrt übernommen wurden die drei Kopien des Plans plötzlich bei anderen Verzögerungen gelesen oder zwei von ihnen weggelassen, und der Sollwert sprang an der X-Achse des T-Portals bei 0,8 m/s um bis zu 16 mm.

Wird `profile.cycle_s` in einer laufenden Simulation geändert, wird der gespeicherte Plan des Shapers im neuen Abstand neu abgelesen und jede gespeicherte Taktzahl der laufenden Bewegung umgerechnet, der Sollwert springt also nicht. Die Warteschlange des Feldbusses behält ihre Zahl von Takten.

Das Folgen der Lage gilt für den ersten und den zweiten Shaper; die Eigenformen in `shaper_modes` behalten ihre Frequenz. Der Optimierer (`sim-cli optimise`) schaltet den ersten und den zweiten Shaper wie zuvor; er wählt keine Frequenzen je Achse.

## Größen der Analyse

Quelle: [`analysis.rs`](../../crates/sim-components/src/analysis.rs) und `analysis/`.

**Was gemessen wird.** Bei einem Zyklus: Die Simulation startet den Zyklus und misst seinen zweiten Durchlauf, von dem Augenblick, in dem der erste Abschnitt zum zweiten Mal beginnt, bis zu dem, in dem er zum dritten Mal beginnt. Schaltet ein Antrieb vorher wegen Überspannung im Zwischenkreis ab, sind die Antriebe aus, und der Zyklus kommt nie dorthin: Die Zahlen sind dann die des Laufs von seinem Start bis zum Abschalten, `duration` ist diese Zeit, und die Last ist als abgeschaltet gekennzeichnet. Bei einer Bahn oder Trajektorie: von ihrem Start bis 0,3 s nach ihrem geplanten Ende.

Je Motor, über jeden Grundschritt des gemessenen Durchlaufs summiert (N Schritte):

| Größe | Definition |
| --- | --- |
| Spitzenmoment | max \|τ\|. τ ist das Moment des Antriebs aus dem Wicklungsstrom, vor Welligkeit und Wellenreibung |
| Effektives Moment | sqrt( Σ τ² / N ) |
| Kubisch gemitteltes Moment | cbrt( Σ \|τ\|³ · \|ω\| / Σ \|ω\| ): mit der Drehzahl gewichtet, so dass eine Umdrehung unter Last zählt und Stillstand nicht |
| Spitzendrehzahl | max \|ω\| der Motorwelle |
| Auslastung | max von \|τ_demand\| / (das Moment, das die [Drehmoment-Drehzahl-Kennlinie](#drehmoment-drehzahl-kennlinie) bei dieser Drehzahl in Richtung von τ_demand lässt). τ_demand ist der Ausgang des Drehzahlreglers nach seinen Filtern und vor der Momentengrenze. Das gelieferte Moment ist auf die Kennlinie begrenzt und könnte sie nie überschreiten |
| Thermische Auslastung | effektives Moment / `drive.rated_torque_nm`. Nicht beurteilt; `motor-thermal` beurteilt die Übertemperatur der Wicklung |
| Effektiver Strom | sqrt( Σ i² / N ) |
| Spitzenstrom | max \|i\| |
| Übertemperatur der Wicklung (eingeschwungen) | Mit q = ϑ_rated / (1 + 0,0039 ϑ_rated) · (I_rms / I_ref)²: ϑ = (q + h) / (1 − 0,0039 q) (`DriveParams::settled_rise`). Der Kupferverlust mit dem Widerstand bei dieser Temperatur, gegen den Verlust bei I_ref: dem Bemessungsstrom `motor.rated_current_a` oder mit `effects.iron_loss` dem Stillstandsstrom `motor.stall_current_a` (der Bemessungsstrom trägt dann auch Eisenverlust; das I_ref eines Asynchronmotors nimmt den Kupferverlust seines Läufers mit). h = ϑ_rated · P_iron / (R(ϑ_rated) I_ref²) ist der Anteil des mittleren Eisenverlusts (0 ohne den Effekt; mit `effects.motor_thermal_nodes` der Anteil 1 − s des Gehäuses davon). Unendlich, wenn 0,0039 q ≥ 1 |
| Aufgenommene Energie | Σ P · dt über die Schritte mit P ≥ 0 |
| Zurückgespeiste Energie | −Σ P · dt über die Schritte mit P < 0 |
| Spitze der zurückgespeisten Leistung | max(−P) |
| Größte Rückspeisung | Die meiste Energie, die in einem ununterbrochenen Stück negativer Leistung zurückgespeist wird |
| Energie, Spitzenleistung des Widerstands | Σ und max der Leistung des simulierten Bremswiderstands (0 ohne `effects.dc_link`) |
| Spitzenspannung des Zwischenkreises | max der Zwischenkreisspannung |
| Ins Netz zurückgespeiste Energie | Mit `effects.regenerative_supply`: Σ der ins Netz zurückgespeisten Leistung, nach dem Wirkungsgrad der Einspeisung (Spalte `mains_energy_j` von `analyze`) |
| Energie, Spitzenleistung der Einspeisung | Mit `effects.regenerative_supply`: Σ und max der Leistung durch die Einspeisung in beiden Richtungen, aus dem Netz bezogen plus zurückgespeist (vor ihrem Wirkungsgrad) |
| Mittlere Drehzahl | Σ \|ω\| / N, für die Lebensdauern in Stunden |
| Lebensdauermoment des Getriebes | Wo die Maschine `gearbox.<motor>.output_torque` meldet: ( Σ \|τ_out\|^(10/3) · \|ω\| / Σ \|ω\| )^0,3, das äquivalente Moment M2eq von Siemens für die Lebensdauer der Planetenlager |
| Abtriebsmoment je Drehzahlband | Wo die Maschine das Abtriebsmoment meldet: seine Spitze in jedem Band von 5 rad/s von \|ω\| (`SPEED_BAND`), für die Zahnlast des Riemens |
| Radiallast, äquivalent | Wo die Maschine `pulley.<motor>.radial_load` meldet: cbrt( Σ F³ · \|ω\| / Σ \|ω\| ), einmal je Millisekunde abgetastet: die äquivalente Last P eines Lagers mit wechselnder Last und Drehzahl (ISO 281) |

Mit einem gemeinsamen Zwischenkreis meldet jeder Motor dessen Widerstand, Gleichrichter und Einspeisung, wie oben.

Für die Maschine, einmal je Millisekunde abgetastet:

| Größe | Definition |
| --- | --- |
| Riemenkraft, kleinste und größte | Über alle Signale `belt.<n>.tension` |
| Zeit mit schlaffem Riemen | Zunahme von `belt.slack_time` über den Durchlauf. In jedem Integrationsschritt gezählt, erfasst also auch, was zwischen die Abtastungen fällt |
| Spitze der Radiallast | max über alle Signale `pulley.<id>.radial_load` |
| Führungslast | Je Führung die Spitze und das kubische Mittel über den Weg, cbrt(Σ Last³ \|v\| / Σ \|v\|) mit v der Achsgeschwindigkeit der Führung (wie bei der Radiallast der Riemenscheibe). Die Spitze ist die höchste aller Führungen; Mittel und Lebensdauer sind die der Führung, die zuerst verschleißt |
| Lebensdauer der Führung | L10 = (C / P)³ · 50 km mit C = `ratings.guide_dynamic_load_rating_n` und P diesem kubischen Mittel; auf Rollen (`ratings.guide_rollers`) (C / P)^(10/3) · 100 km mit P als Mittel mit dem Exponenten 10/3 (ISO 14728-1) |
| Geschwindigkeit der Führung, Lebensdauer in Stunden | Die mittlere \|Geschwindigkeit\| der Achse dieser Führung (die des Werkzeugs längs ihr, einmal je Millisekunde); L10 · 1000 / (v · 3600) h |
| Bahnfehler | Abstand der Werkzeugposition vom Streckenzug der Sollwerte der letzten 0,5 s (der nächsten seiner Strecken). Spitze und Effektivwert. Die Werkzeugposition ist der Werkzeugzustand der Maschine: am T-Portal die Werkzeugspitze über dem Boden, Gestellverformung eingeschlossen |
| Schleppfehler | Der [Lagefehler des Werkzeugs](#lagefehler-des-werkzeugs): Abstand des Werkzeugs vom Plan desselben Augenblicks. Spitze |
| Fehler im Verweilen | In der zweiten Hälfte eines Verweilens: Abstand des Werkzeugs vom geplanten Ziel. Spitze. Mit Input Shaping beginnt das Verweilen, wenn der geformte Sollwert angekommen ist |

Hinweise:

- Der Bahnfehler betrachtet nur die Sollwerte der letzten halben Sekunde: das Stück der Bahn, in dessen Nähe das Werkzeug sein kann.
- Benutzt werden die Sollwerte der Steuerung (nach dem Shaper, vor der Feldbusverzögerung), eine Feldbusverzögerung zeigt sich also im Schleppfehler.
- Die Lebensdauern (`pulley_bearing_life_h`, `gearbox_life_h`, `gearbox_gearing_life_h`, `motor_bearing_life_h`, `guide_life_h` in `analysis/life.rs`):

  | Lebensdauer | Formel | Quelle |
  | --- | --- | --- |
  | Lager der Scheibenwelle | L10h = (C / P)³ · 10⁶ / (60 n): C = `ratings.pulley_bearing_load_rating_n`, P die äquivalente Radiallast oben, n die mittlere Drehzahl der Riemenscheibe in 1/min (die des Motors durch sein eigenes `gearbox.ratio`: eine Tabelle `[gearbox.<id>]` über der gemeinsamen, `own_ratio`, an einer Maschine, deren Motoren verschiedene Übersetzungen haben, hat also jedes Getriebe seine eigene Abtriebsdrehzahl; das n2 der Planetenlager, die Umdrehungen der Verzahnung und die Prüfung der Motorlager auf eine Übersetzung von 1 nehmen dieselbe) | nominelle Lebensdauer eines Kugellagers nach ISO 281 (wie SKF und Schaeffler sie drucken); Siemens benutzt dieselbe Form für die Abtriebslager seiner Getriebe, L10h = 30000 h · (F_R,eq zulässig / F_R,eq)³ |
  | Lager der Scheibenwelle, a_ISO | L_nm = a1 · a_ISO · L10. a_ISO = 0,1 · [1 − x · (e_C · C_u / P)^(1/3)]^−9,3, höchstens 50, x = (2,5671 − 2,2649 / κ^0,054381)^0,83 für 0,1 ≤ κ < 0,4, (2,5671 − 1,9987 / κ^0,19087)^0,83 für 0,4 ≤ κ < 1, (2,5671 − 1,9987 / κ^0,071739)^0,83 für 1 ≤ κ ≤ 4 (κ über 4 wie 4, unter 0,1 wie 0,1: eine Abkürzung, die Norm gibt dort keine Werte). κ = ν / ν1, ν1 = 45000 · n^−0,83 · D_pw^−0,5 unter 1000 1/min und 4500 · n^−0,5 · D_pw^−0,5 ab 1000 1/min (mm²/s, n in 1/min, D_pw in mm). ν = `ratings.bearing_lubricant_viscosity_mm2_s`, e_C = `bearing_contamination_factor`, C_u = `pulley_bearing_fatigue_limit_n`, D_pw = `pulley_bearing_mean_diameter_mm`; κ bei der mittleren Drehzahl der Riemenscheibe. Fehlt einer der vier Werte, ist a_ISO = 1 | ISO 281:2007, Abschnitte 6.3.3.2 und 6.3.3.3 (Radialkugellager), Tabelle 13 für e_C; C_u ≈ C0 / 22 für Kugellager unter 100 mm (dort Anhang B), wo der Hersteller keine angibt |
  | Planetenlager des Getriebes | L10h = 20000 h · (n2B / n2) · (M2N / M2eq)^(10/3): n2B = `ratings.gearbox_reference_speed_rpm`, M2N das Moment, bei dem sie angegeben ist (`ratings.gearbox_life_reference_torque_nm`, aus dem Blatt mit n2B; sonst `ratings.gearbox_rated_torque_nm`), n2 die mittlere Drehzahl des Abtriebs, M2eq das Lebensdauermoment des Getriebes oben | Siemens, Projektierungshandbuch „Planetary gearboxes for S-1FK2 and S-1FT2 servomotors“, 01/2023, Abschnitt 6.3.3 |
  | Verzahnung des Getriebes | Palmgren–Miner: Lebensdauer = 1 / Σ (n_i / N_i) h über das Momentenspektrum des Zyklus oberhalb M2N, n_i die Abtriebsumdrehungen je Stunde im Momentenband i (1 % breit ab 0,1 N m, jedes bei seinem oberen Moment; `MotorLoad::gearbox_torque_spectrum`, jeder Schritt), N_i = 30000 · (M2max / M_i)^k; bei M2N und darunter kein Schaden, und keine Zahl, wo der Zyklus es nie überschreitet. M2max = `ratings.gearbox_max_torque_nm`, k = `ratings.gearbox_gearing_wohler_exponent` (8,7, eine Schätzung: die Neigung der Wöhlerlinie des Zahnfußes einsatzgehärteter Zahnräder in ISO 6336-3, ln(3000) / ln(2,5)) | Die zwei Angaben von Siemens: M2N dauernd, M2max für höchstens 30000 Abtriebsumdrehungen (Gerätehandbuch 04/2025, Kapitel 6). Die Schadenssumme von Siemens selbst steht in dessen Projektierungshandbuch, nicht im Repository: Dies ist das Lehrbuchverfahren mit seinen Zahlen, eine Schätzung |
  | Lager des Motors | L10h = (C / P)³ · 10⁶ / (60 n) · a1 mit C = `ratings.motor_bearing_load_rating_n`, P der äquivalenten Radiallast der Scheibenwelle, n der mittleren Drehzahl des Motors; nur, wo die Riemenscheibe auf der Motorwelle sitzt (der Schlüssel gesetzt und `gearbox.ratio` 1). Hinter einem Getriebe nimmt dessen Abtriebslager den Riemenzug auf, und die Lager des Motors tragen keinen. C aus der zulässigen Radialkraft F von Siemens für 25000 h bei einer mittleren Drehzahl n: C = F · (25000 · 60 · n / 10⁶)^(1/3), z. B. aus den 1000 N des 1FK2205 bei 1500 1/min und 20 mm von der Wellenschulter 13104 N (`catalog/siemens/motor_bearings_1fk2.csv`) | Siemens, Betriebsanleitung S210 09/2022, Abschnitte 11.1.1 (etwa 25000 h bei mittlerer Belastung) und 12.1.12 (die Diagramme) |
  | Führung | L10 in km durch die mittlere Geschwindigkeit ihrer Achse | Die Katalogformel oben |

  Ein Lager je Scheibenwelle nimmt die ganze Radiallast auf (eine Konfiguration kann ein Paar in ein C zusammenfassen, wie es die der EXCT-30 tut); keine Axiallast. Die Lagerlebensdauern werden mit dem Lebensdauerbeiwert a1 der ISO 281 für `ratings.bearing_reliability_percent` R multipliziert: a1 = 0,95 · (ln(100 / R) / ln(100 / 90))^(2/3) + 0,05, die Weibull-Form hinter der Tabelle der Norm (1 bei 90 %, 0,64 bei 95 %, 0,25 bei 99 %); R von 90 bis 99,95 %, andere lehnt `verdicts` ab. Die Lebensdauer der Führung nicht, ihre Hersteller benutzen eigene Faktoren. a_ISO steht nur am Lager der Scheibenwelle: Die Angaben von Siemens für die Planetenlager (20000 h) und die Motorlager (25000 h) gelten schon für deren eigene Schmierung. Die eigenen Lager der Motoren haben in keiner mitgelieferten Konfiguration eine Zahl: Dort zieht der Riemen nicht an einer Motorwelle (ein Getriebe oder der Antriebskopf von Festo mit einer Kupplung ist dazwischen). Die Zahl der Verzahnung erscheint nur am ersten Arm des Deltas (etwa 11600 h: sein NRB080 fährt bis 134 N m gegen 120 N m Bemessung); die Zyklen der Riemenmaschinen bleiben unter M2N.
- Die Zähne des Riemens (`belt_tooth_utilisation`): Kein Riemenhersteller veröffentlicht für Polyurethanriemen mit Stahlcord eine Lebensdauer in Stunden oder Lastspielen oder eine Wöhlerlinie (gelesen wurden Megadynes MEGALINEAR-Handbuch, der Polyurethanriemenkatalog von Gates und die Datenblätter von BRECO; die von Optibelt waren nicht erreichbar). Sie bemessen nach der Zahnlast und der Seilkraft mit einem Betriebsfaktor, dies ist also eine Bemessung, keine Lebensdauer: je Motor der höchste Wert über den Zyklus von τ_out / r · c_s / (F_spec(n) · b / 10 · min(z_m, 12)), mit r = `geometry.pulley_radius_m`, c_s = `ratings.belt_service_factor`, F_spec der zulässigen spezifischen Zahnlast bei der Drehzahl n der Riemenscheibe (`ratings.belt_tooth_load_n_cm` über `belt_tooth_load_rpm`, interpoliert, jenseits der Enden gehalten; jedes Drehzahlband bei seiner oberen Drehzahl genommen), b = `ratings.belt_width_mm`, z_m = `ratings.belt_teeth_in_mesh`. Verfahren von Megadyne (Handbuch 02.2026, Seite 9). Die Zugstränge beurteilt `belt-tension`.
- Die Lebensdauer der Führung ist die Katalogformel und nichts weiter: keine Lastfaktoren für Stoß, Temperatur oder Härte, keine Momente an einzelnen Wagen (außer am [Arm auf einer Fahrachse](#arm-auf-einer-fahrachse), der seinen am höchsten belasteten Wagen angibt) und eine Führungslast, die selbst eine Schätzung aus dem starren Modell ist. Sie ist nicht validiert.

## Prüfurteile

Quelle: `verdicts` in [`analysis/judge.rs`](../../crates/sim-components/src/analysis/judge.rs). Jedes Prüfurteil ist ein Wert gegen eine Grenze; es besteht, wenn Wert ≤ Grenze, außer wo anders angegeben. Eine Bemessung, die die Konfiguration weglässt, gibt kein Prüfurteil.

Je Motor:

| Prüfung | Wert | Grenze |
| --- | --- | --- |
| `motor-peak` | Auslastung | 1 |
| `motor-thermal` | eingeschwungene Übertemperatur der Wicklung | `motor.rated_temperature_rise_k` |
| `motor-s1` | effektives Moment, nur Servomotoren, wo die Konfiguration `motor.stall_current_a` hat (siehe [S1-Prüfung](#drehmoment-drehzahl-kennlinie)) | das S1-Moment bei der mittleren Drehzahl (`s1_torque`) |
| `stepper-synchronism` | der höchste Lastwinkel eines Schrittmotors über den Durchlauf, elektrisch in rad (über π hat er Schritte verloren); nur bei `motor.kind = "stepper"` an einem gesteuerten Antrieb (siehe [Schrittmotor](#schrittmotor)) | π/2, der Kippwinkel |
| `stepper-torque-reserve` | der kleinste Anteil seiner Drehmoment-Drehzahl-Kennlinie, der einem geregelten Schrittmotor über den Durchlauf bleibt, 1 − der Wert von `motor-peak`; nur mit `drive.stepper_control = "closed_loop"` (siehe [geregelter Schrittmotor](#geregelter-schrittmotor)) | mindestens `ratings.stepper_torque_reserve` |
| `motor-speed` | Spitzendrehzahl des Motors in rad/s, wo die Konfiguration eine Höchstdrehzahl angibt (ein Katalogmotor tut es) | `drive.max_speed_rad_s` |
| `drive-current` | effektiver Strom | `ratings.drive_rated_current_a`: der Bemessungsausgangsstrom des Antriebs (ein mit Namen gewählter Antrieb setzt ihn). Der Effektivwert des Zyklus gegen den Bemessungsstrom: Das Leistungsteil erwärmt sich in Sekunden bis Minuten, etwa so lange, wie ein Zyklus dauert |
| `drive-peak-current` | Spitzenstrom; mit `effects.drive_current_limit` der vom Drehzahlregler verlangte Strom, wo er höher ist (siehe [Stromgrenze des Antriebs](#stromgrenze-des-antriebs)) | `ratings.drive_max_current_a`: der maximale Ausgangsstrom des Antriebs. Mit dem Effekt bleibt der simulierte Strom darin, und ein Zyklus, der mehr braucht, läuft nach und fällt hier durch; ohne ihn bleibt der Maximalstrom des Motors die Grenze des Laufs |
| `drive-overload` | mit `effects.drive_overload`: die Spitze des thermischen Abbilds des Antriebs, wenn sich der Zyklus lange wiederholt (1 bei dauernd gehaltenem Bemessungsstrom) | die Auslöseschwelle des Abbilds |
| `pulley-torque` | Spitzenmoment am Getriebeabtrieb | `ratings.pulley_max_torque_nm` |
| `gearbox-continuous` | kubisches Mittel des Moments am Getriebeabtrieb, mit der Drehzahl gewichtet | `ratings.gearbox_rated_torque_nm` |
| `gearbox-input-speed` | Spitzendrehzahl in 1/min | `ratings.gearbox_max_input_speed_rpm` |
| `gearbox-peak` | Spitzenmoment am Getriebeabtrieb | `ratings.gearbox_max_torque_nm` |
| `dc-link-energy` | siehe unten | Raum = ½ C (U_th² − U_bus²). Eine Schwelle bei U_bus oder darunter wird als außerhalb des Bereichs abgelehnt |
| `braking-resistor-continuous` | siehe unten | `ratings.braking_resistor_continuous_w` |
| `braking-resistor-peak` | siehe unten | `ratings.braking_resistor_peak_w` |
| `dc-link-overvoltage` | Spitzenspannung des Zwischenkreises; nur mit `effects.dc_link` | `ratings.dc_link_overvoltage_v` |
| `drive-trip` | Ein Antrieb hat durch seine Überwachung abgeschaltet (`effects.drive_monitoring`); die Zeile gibt es nur nach einem Abschalten, das nicht die Überspannung des Zwischenkreises war, und sie fällt durch | keine |
| `line-module-continuous` | Energie der Einspeisung / Zykluszeit: ihre mittlere Leistung in beiden Richtungen; nur mit `effects.regenerative_supply` | `ratings.line_module_rated_power_w` |
| `line-module-peak` | Spitzenleistung der Einspeisung in beiden Richtungen; nur mit `effects.regenerative_supply` | `ratings.line_module_max_power_w` |
| `supply-power` | die Energie aus der Einspeisung durch die Zykluszeit: ihre mittlere Leistung, mit dem Verlust des Line Modules und dem der Antriebselektronik (`electrics::drive_losses`, derselbe wie im Schaltschrank: der gedruckte Verlust bei Bemessungsstrom, sonst 25 W + 10 W/A · I_eff); ohne das 24-V-Netzteil und andere Verbraucher | `ratings.max_mean_power_w` |
| `press-force` | mit dem `press` eines Abschnitts: wie weit die Kraft am Ende des Haltens von ihrem Sollwert liegt, der schlechteste Wert des Zyklus, N | `force_control.tolerance_n` |
| `press-overshoot` | das Meiste, um das die Kraft über ihren Sollwert ging, als Anteil davon | `ratings.press_max_overshoot` |
| `press-travel` | wie weit der Sollwert für die Kraft weiterging oder das Werkzeug bis zu seinem Anschlag, m. Fällt durch, wo immer Kraft oder Anschlag nicht gefunden wurden | `max_travel_m` des Abschnitts oder sein Weg |
| `press-margin` | die Phasenreserve des Kraftregelkreises, Grad. Besteht bei der Grenze oder **darüber** | `ratings.press_min_phase_margin_deg` |
| `liquid-spill` | mit `[payload.liquid]`: die höchste Welle am Rand, solange das Werkzeug das Gefäß hielt, m | `payload.liquid.freeboard_m` und höchstens ein Zehntel der Breite des Gefäßes |
| `pulley-bearing-life` | nominelle Lebensdauer des Lagers der Scheibenwelle, h. Besteht bei der Grenze oder **darüber** | `ratings.required_life_h` |
| `gearbox-life` | Lebensdauer der Planetenlager des Getriebes, h; braucht `gearbox_reference_speed_rpm` und das Moment, bei dem sie angegeben ist, `gearbox_life_reference_torque_nm` oder sonst `gearbox_rated_torque_nm`. Besteht bei der Grenze oder **darüber** | `ratings.required_life_h` |
| `gearbox-gearing-life` | Lebensdauer der Verzahnung des Getriebes, h (siehe die Lebensdauern oben); keine Zeile, wo der Zyklus M2N nie überschreitet. Besteht bei der Grenze oder **darüber** | `ratings.required_life_h` |
| `motor-bearing-life` | Lebensdauer der eigenen Lager des Motors, h, wo die Riemenscheibe auf der Motorwelle sitzt. Besteht bei der Grenze oder **darüber** | `ratings.required_life_h` |
| `belt-tooth-load` | die Zahnlast des Riemens durch seine Bemessung (siehe [Größen der Analyse](#größen-der-analyse)) | 1 |

Die Bremsprüfungen brauchen `dc_link_capacitance_uf` und `braking_threshold_v`. Es gibt sie in zwei Formen:

| | Ohne `effects.dc_link` (geschätzt) | Mit ihm (simuliert) |
| --- | --- | --- |
| Wert von `dc-link-energy` | das Meiste, was der Zwischenkreis enthielte (die Füllung unten, vor dem Widerstand) | ½ C (U_peak² − U_bus²) |
| Widerstand nötig | diese Füllung > Raum | Der Widerstand hat Energie verheizt |
| Wert von `braking-resistor-continuous` | was je Zyklus über den Raum hinausgeht / Zykluszeit | Energie des Widerstands / Zykluszeit |
| Wert von `braking-resistor-peak` | Spitze der zurückgespeisten Leistung | Spitzenleistung des Widerstands |

`dc-link-energy` besteht, wenn der Widerstand nicht nötig ist oder wenn die Konfiguration eine Dauerleistung des Widerstands hat, auf die sie zurückfallen kann. Die beiden Prüfungen des Widerstands erscheinen nur, wenn er nötig ist. Die Schätzung führt das Energiekonto des Zwischenkreises über die Stücke gleichen Vorzeichens des Zyklus (`MotorLoad::regeneration_events`): Was ein Bremsen zurückspeist, füllt die Kondensatoren, was über deren Raum hinausgeht, geht in den Widerstand, und was der Motor zwischen den Bremsungen bezieht, leert sie zuerst (bis auf den Zwischenkreis, nicht tiefer). Bremsungen mit zu wenig Bezug dazwischen addieren sich, und der Zyklus zählt als wiederholt (der Zwischenkreis tritt ein, wie ihn der Zyklus davor verlassen hat). Ein Lauf führt dieses Konto laufend mit (`analysis::LinkAccount`, der Raum des Motors aus seinen Bemessungen beim Lauf): Er behält die Stücke nur, bis der Zwischenkreis geleert oder gefüllt ist, was immer er enthielt (ab da steht eine Füllung für jeden Anfangszustand), die Liste wächst also nicht mehr um eins je Vorzeichenwechsel der Leistung (etwa 90 je Zyklus, unbegrenzt in Ruhe mit verrauschter Leistung); eine von Hand gebaute Last gibt die Liste. Sie lässt die eigenen Verluste des Zwischenkreises weg, liegt also zu hoch; am Motor b des T-Portals gibt sie die 0,958 W des simulierten Zwischenkreises, wo alles Zurückgespeiste 2,61 W wäre (`the_estimated_braking_resistor_power_is_not_below_the_simulated_one`; Einzelachse mit 47 µF: 2 (2,983 − 0,620) J / 2,202 s = 2,146 W, `verdicts_match_the_hand_calculation_and_fail_where_a_part_is_too_small`).

Für die Maschine:

| Prüfung | Wert | Grenze |
| --- | --- | --- |
| `settling` | Spitze des Fehlers im Verweilen | `ratings.settling_tolerance_m` |
| `settling-angle` | dasselbe für die Drehachsen für sich (die Orientierung eines Arms, ein drehendes Werkzeug oder ein Tisch), rad: Meter und Radiant werden nicht addiert | `ratings.settling_tolerance_rad` |
| `tracking`, `tracking-angle` | der größte Abstand des Werkzeugs von dort, wo sein Sollwert im selben Augenblick war, während es sich bewegt (`tracking_error_peak`, das Nachlaufen längs der Bahn eingeschlossen), für die Achsen in m und in rad je für sich; nur beurteilt, wo die Konfiguration die Grenze setzt, was keine mitgelieferte tut. Das Schleppfehlerfenster der Antriebe (`drive.following_error_window_rad`, p2546) schaltet einen Antrieb an seinem Motor ab; dies beurteilt das Werkzeug | `ratings.tracking_tolerance_m`, `ratings.tracking_tolerance_rad` |
| `belt-tension` | größte Riemenkraft | `ratings.belt_max_tension_n` |
| `belt-least-tension` | kleinste Riemenkraft | Besteht, wenn sie **über** `ratings.belt_min_tension_n` liegt und kein Abschnitt je schlaff war |
| `gearbox-radial-load` | Spitze der Radiallast | `ratings.shaft_max_radial_load_n` |
| `guide-load` | Spitzenlast der gemeldeten Führung | `ratings.guide_max_load_n` |
| `guide-life` | Lebensdauer der Führung in Stunden. Besteht bei der Grenze oder **darüber** | `ratings.required_life_h` |
| `belt-tooth-jump` | mit `effects.belt_tooth_jump`: wie oft die Zähne des Riemens im Zyklus über eine angetriebene Scheibe sprangen (siehe [Zahnsprung des Riemens](#zahnsprung-des-riemens)) | 0 |
| `belt-span-resonance` | mit `effects.belt_span_vibration`: der kleinste Abstand der ersten Querschwingung eines Trums von einer Erregung bei gleichbleibender Geschwindigkeit, als Anteil der Eigenform (siehe [Riementrume](#querschwingung-der-riementrume)). Besteht bei der Grenze oder **darüber** | `ratings.belt_span_resonance_band` |
| `gearbox-thermal` | mit `effects.part_heating`: wo sich das heißeste Getriebe im Zyklus einschwingt, R_th × seinem mittleren Verlust (`CycleLoad::part_rises`, siehe [Wärmemodell](#wärmemodell-und-wärmeansicht)); an einem Direktantrieb, der kein Getriebe hat, nicht beurteilt | `thermal.gearbox_max_rise_k` |
| `guide-thermal` | mit `effects.part_heating`: wo sich die heißeste Führung im Zyklus einschwingt | `thermal.guide_max_rise_k` |
| `thermal-warm-start` | mit `effects.thermal_warm_start`, wo etwas, das warm wird, auf den Lauf zurückwirkt: der größte Abstand einer Übertemperatur, mit der der gemessene Durchlauf begann, von der, bei der sie sich einschwingt, K (siehe [thermischer Warmstart](#thermischer-warmstart)). Keine Zeile: Der Durchlauf begann kalt, oder die Änderung hat keinen Wert (ein Lauf, der anhielt, eine Wicklung, die sich nicht einschwingt), dessen Ursache in ihrer eigenen Zeile durchfällt (der des Abschaltens, `collision`, `motor-thermal`) | 0,1 K (`WARM_START_TOLERANCE_K`) |
| `thermal-cycle-repeat` | nur, wo kein Durchlauf sich dort einschwang, wo er begann, auch nicht über eine Periode (die Zeile darüber ist dann die verbliebene Änderung oder, an einem Sprung der eingeschwungenen Übertemperatur, was vom Gleichgewicht zwischen seinen Seiten übrig ist): wie weit sich zwei Durchläufe, die mit denselben Übertemperaturen begannen, auseinander einschwingen, K. Jenseits der Toleranz wiederholt sich die Bewegung des Zyklus nicht (Bewegung, die von einem Durchlauf übrig ist, eine noch schwingende Last, geht in den nächsten über), was keine Starttemperatur beruhigt | 0,1 K (`WARM_START_TOLERANCE_K`) |
| `collision` | wo die Konfiguration Hindernisse hat: der kleinste Abstand zu ihnen über den Lauf, m (siehe [Hindernisse und Kollision](#hindernisse-und-kollision)). Besteht bei der Grenze oder **darüber**, nie bei einer Berührung (Abstand 0 oder weniger). Ohne Hindernisse wird sie nicht beurteilt, kann also nicht durchfallen | `profile.min_clearance_m` |
| `fits-space` | wo die Konfiguration [`[space]`](../config-reference.md#space) hat: wie weit die Teile der Maschine über den Lauf innerhalb des Raums bleiben, m. Besteht bei der Grenze oder **darüber** | 0 (1 mm durch eine Wand zählt als Berührung) |
| `self-collision` | wo die Maschine zwei nicht verbundene Teile hat: der kleinste Abstand zwischen solchen Teilen über den Lauf, m (die eigenen Teile der Maschine, unter [Hindernisse und Kollision](#hindernisse-und-kollision)). Besteht bei der Grenze oder **darüber**, nie bei einer Berührung. Keine Zeile, wo die Maschine nach ihrer Bauart nicht mit sich selbst zusammenstoßen kann (`Machine::own_parts_apart`: Die Liste der nicht bewerteten Prüfungen sagt stattdessen, warum) | `profile.min_own_clearance_m`, ohne ihn `profile.min_clearance_m` |

Ohne `effects.part_heating` (oder `effects.thermal_feedback`, das die Teile ebenfalls erwärmt) werden die beiden thermischen Prüfungen nicht beurteilt, so wenig wie eine weggelassene Bemessung.

Die Momente von Getriebe und Riemenscheibe sind die am Getriebeabtrieb, die Signale `gearbox.<motor>.output_torque`, in jedem Simulationsschritt betrachtet: Spitze und das kubische Mittel cbrt( Σ |τ_out|³ · |ω| / Σ |ω| ). Das eigene Beschleunigungsmoment des Rotors ist nicht darin (es geht nie durch das Getriebe), der Wirkungsgrad schon: Treibend trägt der Abtrieb das η-Fache dessen, was die Feder des Getriebes überträgt, zurückgetrieben das 1/η-Fache. Das Motormoment mal der Übersetzung, das diese Prüfungen früher benutzten, liest sich zu hoch, während der Motor seinen eigenen Rotor beschleunigt, und zu niedrig, während die Last das Getriebe zurücktreibt. An einer Maschine, die das Signal nicht meldet, werden die drei Prüfungen nicht gemacht. Im elastischen Modell enthält die Spitze das Schwingen der Getriebefeder und die Schläge ihres Spiels.

## Hindernisse und Kollision

Quelle: [`collision.rs`](../../crates/sim-components/src/collision.rs), `Sim::check_obstacles` und `Sim::pushes` in [`sim.rs`](../../crates/sim-components/src/sim.rs), die Überwachung der Antriebe und die Störreaktionen in [`fault.rs`](../../crates/sim-components/src/fault.rs) und `Controller::react` in [`control.rs`](../../crates/sim-components/src/control.rs). Die `obstacles` der Konfiguration sind Quader mit Kanten längs der Achsen der 3D-Ansicht. Was einen treffen kann, ist `Machine::collision_bodies`, Quader aus der Szene der Maschine in ihrem Zustand, und `Machine::collision_capsules`, ihre schrägen Teile als Kapseln (jeder Punkt innerhalb eines Radius um eine Strecke). Als Vorgabe das Werkzeug allein, als Punkt, wo die Szene es zeichnet; das T-Portal gibt seine Z-Achse, den Flansch und die Nutzlast, die Einzelachse Schlitten und Nutzlast, der D3 Plattform und Nutzlast als Quader und seine sechs Unterarmstangen (Radius 6 mm, die Hälfte der gezeichneten 12 mm) und drei Oberarme (20 mm) als Kapseln längs der Strecken, die er zeichnet, der D4 die des D3 und Rohr (15 mm) und Innenwelle (8 mm) seines Teleskops als Kapseln. Die Nutzlast zählt nur, solange sie gegriffen ist.

- **Abstand** zwischen zwei Quadern: der Abstand ihrer nächsten Punkte; wo sie sich überlappen, minus die Tiefe der Überlappung: wie weit der eine sich bewegen müsste, um sich vom anderen zu lösen, längs der Achse, wo das am wenigsten ist. Zwischen einer Kapsel und einem Quader: der kleinste vorzeichenbehaftete Abstand der Strecke der Kapsel vom Quader, abzüglich des Radius. Der vorzeichenbehaftete Abstand eines Punkts von einem Quader ist längs einer Geraden konvex, sein kleinster Wert längs der Strecke wird also durch eine Suche nach dem Goldenen Schnitt bis zum letzten Bit des Streckenparameters gefunden: exakt, kein Quader um das schräge Teil (der bis zum 14. November die Stangen des D3 bis zu 95 mm und seine Arme 40 mm breiter machte, als sie sind). Eine Berührung ist ein Abstand von 0 oder weniger. Der Abstand der Maschine ist der kleinste über ihre Teile und die Hindernisse.
- **Vor einem Lauf** (`check_path`, `check_cycle`): Der Bahn wird gerade von Lage zu Lage gefolgt, mindestens alle Millimeter, mit der Maschine in jeder Lage in Ruhe (`Machine::equilibrium`). Der Zyklus geht mit gegriffener Nutzlast von der Startlage zu seinem ersten Ziel, dann von Ziel zu Ziel mit der Nutzlast, wie der Abschnitt davor sie gelassen hat, und vom letzten Ziel zurück zum ersten; ein Abschnitt mit Zwischenpunkten folgt der Bahn, die der Planer durch sie plant. Dem Überschleifen wird nicht gefolgt: Es schneidet die Ecken ab, und der Lauf wird ohnehin geprüft. Gemeldet werden der kleinste Abstand und die erste Lage mit Berührung.
- **Die eigenen Teile der Maschine** (`PlanCheck::own`, eine von der der Hindernisse getrennte Zahl): In jeder Lage, die `check_path` abtastet, der kleinste Abstand zwischen zwei beliebigen eigenen Teilen der Maschine, die nicht verbunden sind, über `Machine::own_parts`: Quader, dann Kapseln. Die Zeichnung der Maschine gibt sie (`OwnParts::drawn`, mit den Maßen, mit denen die Teile gezeichnet sind, ohne das mit `seen` markierte Beiwerk): Eine Strecke ist eine Kapsel, ein Quader ein Quader, wie er gedreht steht, ein Prisma der Quader um seinen Umriss, ein Zylinder ein Quader, der dem anderen Teil eine Seite zudreht (nie kleiner als der Zylinder, sein Abstand ist also nie zu groß; höchstens um das 0,41-Fache des Radius zu klein, wo das andere Teil schräg vor der Kante einer Stirnseite steht). Als Vorgabe sind die Teile `collision_bodies` und die Kapseln von `Machine::self_collision_capsules` (als Vorgabe `collision_capsules`). Quader mit Quader: `Aabb::gap`, gedrehte über die trennenden Achsen und, wo sie getrennt sind, die nächsten Kanten; Kapsel mit Quader: `Capsule::gap` im eigenen System des Quaders; Kapsel mit Kapsel: der Abstand der beiden Strecken (nächste Punkte nach Ericsons *Real-Time Collision Detection* 5.1.9) abzüglich beider Radien, negativ bei einer Überlappung (bis zur Summe der Radien, wo sich die Strecken kreuzen: Die Tiefe ist nicht exakt). Verbundene Paare: Die gezeichneten Teile gehören zu nummerierten Körpern, und die Maschine nennt die Paare von Körpern, die sich absichtlich berühren (`Mechanism::own_bodies`, `Machine::own_parts`); Teile eines Körpers sind ebenso verbunden. Die Körper einer Maschinendatei folgen aus ihren Achsen: Teile, die dieselben Achsen bewegen, sind ein Körper, Körper, die eine Achse trennt, treffen sich an deren Führung oder Lager; ihre Nutzlast hat eine Masse und keine Größe und ist keiner davon. Sonst die, die `Machine::connected_bodies` nennt; als Vorgabe (`None`) die, die sich in der Startlage der Maschine mit und ohne Nutzlast berühren (auf 1 nm, `TOUCHING`: am selben Ort gezeichnete Flächen verfehlen sich durch Rundung), überlappen oder näher als `profile.min_clearance_m` liegen (`PlanCheck::at_start`; ein Schlitten auf seiner Schiene, eine Nutzlast auf ihrem Schlitten, ein Glied an seinem Gelenk), in welcher Lage eine Bahn auch beginnt; eine Zahl von Quadern und Kapseln, die die Startlage nicht zeigte, wird in der ersten Lage verbunden, die sie hat. Die Vorgaberegel kann keine Kollision zwischen Teilen sehen, die sich in der Startlage schon berühren oder näher als der Abstand liegen: Die Stangen benachbarter Arme des Deltas mit vier Armen (delta-h4), die Kapseln 6 und 8, beginnen innerhalb seines Abstands von 25 mm und gelten also als verbunden, obwohl sie sich in einer Lage des mitgelieferten Zyklus auf 14,3 mm nahe kommen. Die Kettenmaschinen mit Gliedern (`Mechanism::collision_links`: die URDF-Arme, der SCARA und der Palettierer; ihre gezeichneten Stäbe „link“, Radius die halbe Breite) geben die genaue Nachbarschaft an: Glied i mit i + 1, über ein Glied ohne Länge (zusammenfallende Koordinatensysteme eines sphärischen Handgelenks) hinweg mit dem nächsten, das eine hat, und mit den Gliedern ohne Länge an dessen Ende (der Punkt am Flansch eines SCARA, in jeder Lage eine Pinolenlänge vom Arm davor); die Quader des Werkzeugs mit den letzten beiden Gliedern mit Länge und denen danach (der Flanschquader reicht über das vorletzte Glied zurück). Basis und Motoren gehören nicht zu den Teilen. Die Plattform eines Deltas, die lose an dem hängt, was von ihren Stäben übrig ist (`rod_break`, `arm_break`), zählt so gekippt, wie sie hängt: ihre Platte als Stäbe entlang der Kanten und Diagonalen (Kapseln, `loose::Loose::plate`), ihre Nutzlast mit dem aufrechten Quader um den gekippten (`scene_boxes`); vor dem 23. Dezember ein waagerechter Quader. Der Aufwand ist linear in den Abtastungen (n (n - 1) / 2 Paare je Abtastung, die meisten durch den Abstand der Ausdehnungen der Teile gespart; keine Speicheranforderung je Paar, die Tabelle der verbundenen Paare einmal je Zahl von Teilen erstellt); mit weniger als zwei Teilen, oder wenn alle verbunden sind, wird nichts geprüft, und `own` ist `None`: „nicht geprüft“, nicht „frei“. Beurteilt wird er gegen `profile.min_clearance_m` (`PlanCheck::own_fails`: darunter oder eine Berührung) und von `run` und `verdicts` vor dem Lauf gemeldet; eine zeitoptimale Bahn, die daran scheitert, wird abgelehnt (`error-path-self-collision`). Der Lauf (`Sim::own_parts`) betrachtet dieselben Paare im simulierten Zustand nach dem ersten Grundschritt und danach alle 1 ms (`OWN_PARTS_EVERY_S`: Ein Blick zeichnet die Maschine, was an einem Arm etwa einen Schritt kostet), auch wo der Sollwert steht (eine schwingende Last, eine auslaufende Achse); sein kleinster Wert ist `CycleLoad::own_clearance` und das Prüfurteil `self-collision`. Die Schritte der Maschinen bleiben unberührt: Teile drücken einander in der Simulation nicht.
- **Während des Laufs**: nach jedem Grundschritt. Die Simulation führt den jetzigen und den bisher kleinsten Abstand (`Sim::clearance`, `least_clearance`), kennzeichnet die berührten Hindernisse und hält die erste Berührung fest: die Zeit am Ende des Schritts, der sie fand, die Lage des Werkzeugs und seine Geschwindigkeit (die Länge seines Geschwindigkeitsvektors) dabei und das Hindernis; mit dem Zusammenstoß auch die größte Kontaktkraft seither und die Aufprallenergie (unten).
- **Die Prüfung** `collision` beurteilt den kleinsten Abstand des Laufs (den Weg zum Zyklus und dessen ersten Durchlauf eingeschlossen) gegen `profile.min_clearance_m`. Dieser Schlüssel war der Abstand des Optimierers über Aufnahme und Ablage; er ist nun der eine Abstand, den die Maschine einhält, auch von den Hindernissen. Eine zeitoptimale Bahn, die einem Hindernis näher kommt oder es berührt, wird abgelehnt (`error-path-collision`); eine innerhalb der Achsgrenzen geplante Bahn wird trotzdem geplant und gemeldet. Der Zyklusoptimierer beurteilt jeden Kandidaten nach den Prüfurteilen, er nimmt also keinen niedrigeren Hub, der zu nahe kommt, und senkt jeden Hub nicht weiter, als dessen Querfahrt den Abstand hält (siehe Optimierer unten).
- **Der Zusammenstoß** (`effects.crash`): Ein Hindernis drückt auf ein Teil zurück, das in es hineinfährt, mit seiner Kontaktsteifigkeit k und Dämpfung c (`stiffness_n_m`, `damping_n_s_m` in seinem Eintrag; `[estimate]` 1e7 N/m, eine Stahlvorrichtung auf einem Maschinenbett, und 1e4 N s/m, bei wenigen Kilogramm nahe dem aperiodischen Grenzfall; `[bounds]` 1e6 bis 1e8 N/m), F = k d + c ḋ bei einer Tiefe d, nur drückend. Die berührenden Achsen werden davon blockiert; die anderen fahren weiter, bis die Überwachung der Antriebe sie abschaltet (unten) und jede mit ihrer Störreaktion anhält. Der Druck ist eine Feder auf den Winkeln θ der Motoren: Vor jedem Grundschritt werden für jedes Hindernis, dem ein Teil auf 10 mm nahe gekommen ist, die Tiefe d₀ der starren Kinematik bei den Winkeln der Motoren (`forward`, dann `equilibrium`, dann der Abstand mit umgekehrtem Vorzeichen) und ihre Steigung g = ∂Abstand/∂θ durch zentrale Differenzen von 1 µrad genommen, und über den Schritt gilt in jeder Stufe der Integration d = d₀ − g · (θ − θ₀) und ḋ = −g · θ̇, wobei die Momente τ = F g zu denen der Motoren hinzukommen; die Arbeit −∫ τ · θ̇ dt, die er der Maschine entnimmt, wird mit der Bewegung integriert und als Zeile `crash` der Bilanz gebucht (`Sim::crash_energy`: was die Dämpfung verloren hat und die Feder enthält), und die Bilanz der Fahrt in einen Quader schließt wie die anderen. In Ruhe an einem Quader drückt ein Antrieb an seiner Stromgrenze T_max mit der Übersetzung i und dem Scheibenradius r mit F = T_max i / r (die Einzelachse: 3,8 · 5 / 0,02 = 950 N). Gemeldet werden: die jetzige Kraft (`Sim::contact_force`) und bei der ersten Berührung die größte Kraft seither (`peak_force`) und die Aufprallenergie (`impact_energy`: die meiste Arbeit, die die Drücke der Maschine seither zu irgendeiner Zeit entnommen hatten, am tiefsten Punkt eines Aufpralls die kinetische Energie, die er aufnahm). Die Einzelachse mit 1 m/s in einen Quader: 9,8 kN beim Aufprall, 3,1 J, mit dem Druck am Schlitten (7,2 kN und 1,3 J, als er am Motor angriff); dort gehalten drückt sie mit 958 N, die Momentenwelligkeit (2 %) bei dem Winkel, in dem ihr Motor dann steht (ohne die Welligkeit 950 N). Die Geschwindigkeit der Berührung ist die des Werkzeugs am Anfang des Schritts, der sie fand, bevor der Druck es bremste. An einer Maschine, die eine Kraft an ihrem Werkzeug aufnimmt (`Machine::set_tool_force`: das `ConfigMachine` der Maschinendateien, die Gelenkmaschinen aus `chain::JointMachine` (Spindel-, Zahnstangen- und Linearmotorachse, Rundtisch, URDF-Arm, SCARA, Palettierer, Arm auf einer Fahrachse, Moverstrecke, Hexapoden, Tripod, die Kurbel- und Kurvenmechanismen) und die Crates von Einzelachse, T-Portal, Lineardelta, H4, Seilrobotern, Parallel-SCARA und Waferroboter; der Koppelmechanismus, das räumliche Delta und der Scherenhubtisch der Dateien, `sim_netlist::linkage`, `spatial` und `scissor`, J^T F auf die Arme in ihren Bewegungsgleichungen, nicht in ihrer Vorsteuerung (mit biegenden Armen P^T F auf die Ellbogen und deren Bewegungen jenseits der Rohre; h' F auf den Winkel der Schere), und mit ihnen der D2, der D3 und der D4, dessen Drehung die c-Komponente des Drucks aufnimmt), greift der Druck statt dessen dort an: d₀ ist der Abstand der Teile, wo sie sind (nach dem letzten Schritt: die Teile an der sich neigenden Z-Achse des T-Portals stehen um die Neigung hinter seinem Werkzeugpunkt zurück), g wird längs der Koordinaten x des Werkzeugs aus der starren Kinematik genommen, die verallgemeinerten Kräfte der Kraft gehen wie die der Prozesskraft in die Gleichungen der Maschine hinter ihren Übertragungen, F · ∂v_tool/∂q̇ⱼ auf die Rate jeder Koordinate (`sim_core::tool_force_on_rates`, exakt, da die Geschwindigkeit des Werkzeugs linear in den Raten ist; die Gelenkmaschinen nehmen die Jacobi-Matrix der Gelenke und das `flex_shift` der Biegeformen der Glieder; am T-Portal nehmen Neigung, Schwanken und Träger ihren Anteil, am H4 mit biegenden Armen die Ellbogen und ihre Bewegungen, mit der Nachgiebigkeit des Verstärkers die Drehung des Werkzeugs; die zusätzlichen Achsen des Parallel-SCARA und der Hub des Waferroboters ihre eigenen), in jeder Stufe ausgerechnet, und die Arbeit −∫ F g · ẋ dt ist wie zuvor die Zeile `crash` (die Bilanz der Datei der Einzelachse in eine Wand schließt auf 3e-7 der Einspeisung, die geneigte Spitze der Fünfachsdatei auf eine Platte auf 1,1e-7 (8e-8, bevor ihre X- und Y-Riemen Schleifen um ihre fernen Umlenkrollen waren, 1e-8, solange die Tiefe die der starren Kinematik war); mit der unmittelbar auf die Gelenke gelegten Kraft lag diese um 17 % daneben; die Fahrten der Crates in eine Platte schließen zwischen 3e-9 (Tripod) und 2,3e-5 (T-Portal, 1,9e-5 der Hexapod) der Einspeisung und der Änderung der potentiellen Energie, `collision.rs`). Die Feder des Kontakts wirkt dann auf die eigenen Koordinaten der Last, die höchste Frequenz der Maschine: Über einen Grundschritt mit einem Druck am Werkzeug sind die Teilschritte viermal feiner (`PUSH_SUBSTEPS`; mit `sim.substeps` allein ließen die Schritte vierter Ordnung 3,5e-4 der Bilanz des T-Portals und 2,8e-4 der des Hexapods übrig, fallend mit der dritten und zweiten Potenz des Teilschritts) und noch feiner, wo eine Maschine es verlangt (`Machine::push_substeps`: das T-Portal mit der Neigung noch viermal mehr, wobei die Feder des Kontakts seine Neigung über ihren Hebel hält, eine schnellere Eigenform als die der Last am Riemen; seine Fahrt in eine Platte ließ bei vierfacher Feinheit 6,3e-5 der Einspeisung übrig, bei sechzehnfacher 2,3e-5). Die Gelenkmaschinen nehmen die Jacobi-Matrix des Drucks nur dort neu, wo sich die Gelenke um 1e-5 von dort bewegt haben, wo sie genommen wurde (die Fahrt des Hexapods in eine Platte: 39 s gegen 63 s). Nach jedem Schritt bekommt die Maschine den Druck am Ende des Schritts, den die dann abgetasteten Verluste sehen. Wo sich die Teile, die berühren können, nicht allein mit dem Werkzeug bewegen, wirkt der Druck auf eigene Kontaktkoordinaten (`Machine::contact_state`, `contact_placed`, die Steigungen durch deren Bewegen genommen, die Arbeit über deren Raten gebucht): das T-Portal mit seiner sich neigenden Z-Achse (mit `effects.tool_flex`: die eigenen Koordinaten x, z des elastischen Modells, das Schwanken q des Gestells, die Neigung u und die Auslenkung des Trägers, so dass die Steigungen längs ihnen die des jeweils berührenden Teils sind, der Nutzlast oder des Fußes der Z-Achse, deren Geschwindigkeiten sich um die Rate der Neigung mal ihrem Abstand unterscheiden; allein am Punkt der Nutzlast gedrückt, ging der Fuß, der sich weiterneigte, während die Nutzlast an der Platte stand, ungehalten in sie hinein, und die Bewegung federte von ihr zurück; `a_leaning_z_axis_is_pushed_on_its_coordinates_at_whichever_part_touches`), die Last des Krans (der Punkt des Hakens mit der Nutzlast darunter, mit `effects.hook_block` die Punkte von Unterflasche und Nutzlast; fährt die Brücke in eine Platte, steht die Nutzlast um F / k an deren Fläche, und die Bilanz schließt auf 7e-8), der Tänzer des Wicklers (sein Weg, im Gleichgewicht des Tänzers; er steht bei 141 N um F / k an einer Platte) und seine Wickel (ihre Winkel: Ein Wickel wächst je Umdrehung um die Dicke der Bahn, der Aufwickler wächst also in eine Wand neben ihm, F h / 2π an seiner Welle; `the_rewind_roll_grows_into_a_wall_beside_it`). Seit dem 23. Dezember auch jede Gelenkmaschine aus `chain::JointMachine` (ihre Gelenke, angetriebene und passive, und die Biegeformen ihrer Glieder, auch einseitige: eine Nutzlast an einem biegenden Arm), das vierarmige Delta (die Winkel seiner Ellbogen, mit biegenden Armen deren Bewegungen aus den Ebenen der Arme heraus, und die eigene Drehung des Werkzeugs: Seine Stäbe gehen mit dem Schieber, nicht mit der Drehung des Werkzeugs, solange der Verstärker verdreht ist) und der Waferroboter (die Koordinaten seines Arms, darunter die Dehnung der Bänder, und der Hub). An den anderen Maschinen geht jedes Teil, das berühren kann, allein mit den Koordinaten des Werkzeugs. `every_part_is_pushed_at_its_own_speed` prüft es an jeder Maschine, die aus der Ruhe gestoßen wird: Die Steigungen jedes Kollisionskörpers längs der Kontaktkoordinaten mal deren Raten sind die eigene Geschwindigkeit dieses Teils. Eine Fläche, die flach an einem Hindernis anliegt, berührt es mit allen Ecken: Sie teilen sich den Druck, d = Σ dⱼ³ / Σ dⱼ² über die Ecken darin, dⱼ die Tiefe jeder einzelnen (`collision::shared_depth`): d für eine flache Fläche und für eine Ecke allein, dazwischen stetig, und Kraft und Steigung kommen aus der einen Energie ½ k d², die die Fläche wieder flach dreht. Nach der tiefsten Ecke allein sprang der Druck von einer zur anderen, und die Platte des Hexapods ratterte auf einem Quader, 2,4e-3 der Einspeisung fehlten in der Bilanz (`a_plate_pushed_flat_onto_a_slab_stays_level`). Ein Hindernis reibt nicht an dem, was es berührt. Eine Last an einem weichen Riemen hält dann an der Fläche des Hindernisses an (0,096 mm darin bei 961 N, F / k; im Crate der Einzelachse 0,0943 mm bei 943 N, ihr Aufprall höchstens 0,38 mm tief), wo sie, an den Motoren gedrückt, um das Nachgeben ihrer Übertragung weiter hineinschwingt (2,6 mm am Riemen der Einzelachse bei 1 m/s, 2,8 mm in der Bewegung des Tests) und zurückfedert. Seit dem 22. November behält das keine Maschine. Die Leistungsidentität wird für jede Maschine geprüft, die den Druck aufnimmt: grad E · (ṡ mit F − ṡ ohne) = F · v auf 1e-5, v die Raten der Kontaktkoordinaten (`a_push_at_the_tool_works_on_the_machine_at_the_tools_speed`). Mit `effects.base_compliance` sind die Auslenkungen des Grunds eigene Kontaktkoordinaten nach denen der Maschine (`base::Based::contact_state`): Die Steigungen längs ihnen werden durch Auslenken des Grunds genommen (die Teile mit ihm bewegt), und die verallgemeinerten Kräfte des Drucks darauf wirken unmittelbar auf den Grund (`Based::pushed`); vorher erreichte der Druck den Grund über die Bewegung des Werkzeugs durch die Auslenkung des Grunds, die nur dort die des berührenden Teils ist, wo es am Werkzeug sitzt (das T-Portal mit seiner Neigung federte auf seinem Grund von einer Platte zurück). Er wirkt nicht über die äußere Kraft der Maschine (`FrameMomentum::external` lässt ihn weg: Dort und in der Zeile `crash` gebucht, wurde er doppelt gezählt, 9e-4 der Einspeisung an der Einzelachse); beidseitig (`effects.base_reaction`) schließt seine Bilanz auf 6,5e-7. Wo ein Hindernis drücken kann, ist der Grund immer beidseitig, was immer `effects.base_reaction` sagt ([Nachgiebiger Grund](#nachgiebiger-grund)): Einseitig war seine Verschiebung durch den Druck Arbeit, die nichts gab, und das T-Portal mit seiner Neigung federte von einer Platte zurück. Auch die äußere Kraft der Maschinendateien (`FrameMomentum::external`) lässt den Druck weg (`ConfigMachine`, der Koppelmechanismus und das räumliche Delta): Dort drückte er den Grund ein zweites Mal, 2 F / k_base zurück (0,78 gegen 0,39 mm an der Datei der Einzelachse, 0,129 gegen 0,064 mm an der des ebenen Deltas). Ausgeschaltet werden Berührungen weiterhin gefunden und gemeldet, und die Maschine fährt durch das Hindernis.
- **Bewegte Hindernisse** (`motion`, `sim_core::scene::Motion`): Der Quader ist allein eine Funktion der Zeit, nach jedem Grundschritt dorthin gesetzt, wo er ist (`Obstacle::move_to`). Der Abstand d ändert sich mit der Maschine und mit dem Quader: Bei Berührung ist F = k δ + c δ̇ mit δ̇ = −∂d/∂φ · φ̇ − ḋ_box, wobei ḋ_box die Rate des Abstands durch die eigene Bewegung des Quaders ist (eine zentrale Differenz über `SLOPE_STEP` seines Wegs), und die Tiefe läuft innerhalb des Schritts um −ḋ_box t weiter. Bei gleicher Geschwindigkeit nimmt der Dämpfer nichts. Der Quader arbeitet mit P = −F ḋ_box, mit der Bewegung integriert (`Sim::obstacle_energy`): Die Maschine bekommt F mal ihre eigene Geschwindigkeit, der Kontakt behält die Differenz, die Bilanz schließt also mit den Zeilen `obstacles` und `crash`. Die Geschwindigkeit der ersten Berührung ist dann die Rate, mit der sich der Abstand schloss. Ein Plan mit Zeiten wird gegen die Quader zu diesen Zeiten geprüft, mindestens alle Millimeter des Werkzeugs oder des schnellsten Quaders (`check_timed`); einer ohne gegen den Quader um jeden Weg von Ort zu Ort (`Obstacle::swept`), größer als der Raum, den ein schräger Weg wirklich einnimmt. Mit `wait` wird eine Bewegung des Zyklus in Ruhe gehalten bis zum frühesten Start (alle 10 ms innerhalb von 60 s), ab dem die in jeder Lage der Bewegung und ihres Verweilens ruhende Maschine den Abstand hält (`Controller::ticks_until_free`); in eine Bewegung, die warten muss, wird nicht überschliffen. Die Steuerung kennt die Bewegung des Hindernisses im Voraus, wie von einem Sensor am Band.
- **Überwachung der Antriebe** (`effects.drive_monitoring`): Jeder Antrieb überwacht in jedem Grundschritt nach seinen Regelkreisen (`fault::Watch`) in dieser Reihenfolge: seinen Schleppfehler gegen `drive.following_error_window_rad` (S120 p2546); sobald sein Sollwert `standstill_time_s` lang stillgestanden hat, den Schleppfehler gegen das engere `standstill_window_rad` (p2542, p2543); ob sein Drehzahlregler `blocked_time_s` lang mehr als die Momentengrenze verlangt hat, während der Motor langsamer als `blocked_speed_rad_s` drehte („Motor blockiert“, F07900 mit p2175 und p2177); und, wo `torque_band` über 0 liegt, sein Moment gegen das vom Modell erwartete (seine Momentenvorsteuerung, vor deren Gewichtung), wenn es um mehr als diesen Anteil des Spitzenmoments abweicht, wie eine Robotersteuerung eine Kollision erkennt (mit `drive.torque_feedforward_model = "inertia"` enthält diese Vorsteuerung keine Schwerkraft, zum erwarteten Moment kommt also hinzu, was das starre Modell zum Halten der geplanten Lage braucht, sein Moment in dieser Lage in Ruhe, das die Steuerung mit den Sollwerten ausrechnet: Eine gehaltene Last wird erwartet, eine dauernde Zusatzlast nicht; und die Reibung, die das eigene Modell der Maschine in deren Zustand vom Motormoment nimmt, ihr Signal `motor.<id>.torque_friction`, so dass die Borsten der Führungen, das Losbrechen der Welle und die Eingriffsreibung des Getriebes zählen, wie sie bei einem Anfahren oder Umkehren wirken, wo die stationäre Reibung bei der geplanten Drehzahl, die die Überwachung vor dem 17. November 2026 nahm, um neun Zehntel der Reibung danebenlag, wenn die Achse hinter dem Plan losbrach (`the_torque_band_expects_the_model_s_friction_through_a_reversal`: auf 0,038 N m gegen 0,089 bei einer Reibung von 0,098 N m, der Rest das Aufholen der Achse zum Plan; eine Maschine, die das Signal nicht meldet, bekommt weiterhin die Reibung bei der geplanten Drehzahl, die Kennlinie des Antriebs, wo er eine hat, sonst `steady_friction`), ein Band von der Größe der Reibung schaltet also an der hängenden Einzelachse mit eingeschalteter Reibung nichts ab, `the_torque_band_expects_the_friction_at_the_planned_speed`). Die erste Überwachung, die anspricht, hält jeden Antrieb mit dessen Störreaktion an und verwirft die Bewegung oder den Zyklus; `Controller::fault` hält fest, welche Überwachung welches Antriebs, wann, die Werkzeuglage dabei, wie weit jede Werkzeugachse seither gefahren ist (den Anhalteweg) und wann die Maschine stand. Eine blockierte Achse schaltet auf ihren Schleppfehler ab, wenn dieser das Fenster überschreitet: Der Sollwert läuft mit seiner Drehzahl ω weiter, während der Motor steht, also etwa Fenster / ω nach der Berührung (die Einzelachse bei 1 m/s: 1 rad / 250 rad/s = 4 ms, im nächsten Takt des Lagereglers gesehen). Die Freigabe der Antriebe quittiert das Abschalten. Die Fenster sind Einstellungen, keine physikalischen Werte: `[estimate]` 1 rad (5 mm an einem Linearmotor), 0,1 rad nach 1 s, 3 s unter 12,57 rad/s (120 1/min, die Vorgaben des S120), kein Momentenband; kein mitgelieferter Zyklus schaltet damit ab.
- **Störreaktionen** (`drive.fault_reaction`, je Motor als `[drive.<id>]`): `off1` führt den Drehzahlsollwert ab der Drehzahl beim Abschalten über eine Rampe hinunter, die Bemessungsdrehzahl über `off1_ramp_s` (p1121), `off3` über `off3_ramp_s` (p1135; am Antrieb zählen beide Rampenzeiten von seiner Höchstdrehzahl p1082, nicht von der Bemessungsdrehzahl des Motors, was `sim-cli parameters` umrechnet: p1121 = `off1_ramp_s` · p1082 / Bemessungsdrehzahl), wobei Drehzahl- und Stromregler ihr folgen und der Lageregler offen ist; `current_limit` setzt den Sollwert sofort auf null, der Drehzahlregler bremst also an der Momentengrenze; `sto` löscht die Impulse sofort, und der Motor läuft aus. Ein rampender Antrieb löscht seine Impulse, sobald seine Rampe unten und sein Motor unter `pulse_off_speed_rad_s` ist (p1226). Ein Antrieb mit gelöschten Impulsen gibt kein Moment, und seine Wicklung wird aus der Integration herausgenommen, während die anderen noch rampen dürfen. Ist der letzte aus, werden die Antriebe gesperrt, und die Haltebremsen fallen ein (`effects.holding_brake`; die Bremse ist die der Maschine, für alle Achsen zugleich). Eine Achse ohne Berührung hält auf AUS3 mit der Rampenzeit t und der Bemessungsdrehzahl n innerhalb von v² / (2a) an, a = n / t · r / i am Schlitten, plus das Nachlaufen des Drehzahlreglers hinter der Rampe (etwa eine Millisekunde): die X-Achse des XYZ-Portals aus 0,8 m/s in 26,3 mm gegen 25,5 mm von Hand, auf AUS1 in 254,9 mm gegen 254,8 mm, auf STO ohne Bremse läuft sie an ihrer Reibung 148 mm aus. Die Haltebremse ist die der Maschine (`Controller::brake_engaged`, eine für alle Achsen), eingefallen, wenn alle Antriebe aus sind, nicht je Achse, wenn diese anhält.

Ein Quader, der die ruhende Achse mit 0,5 m/s kreuzt, trifft sie nach 0,86 s und verlässt sie nach 1,26 s; ein Wagen, der den Schlitten mitschiebt, verliert im Kontakt nichts; eine Bewegung wartet 0,80 s auf ein Tor, das sich öffnet (`a_move_of_the_cycle_waits_until_the_obstacle_is_out_of_its_way`).

Handrechnungen in [`sim-machines/tests/collision.rs`](../../crates/sim-machines/tests/collision.rs), [`sim-core/src/scene.rs`](../../crates/sim-core/src/scene.rs), [`fault.rs`](../../crates/sim-components/src/fault.rs) und [`machine-delta-d3/src/tests.rs`](../../crates/machine-delta-d3/src/tests.rs): Ein Quader neben einer geraden Bewegung der Einzelachse hält 0,13 m, geplant und gefahren; eine Bewegung mit 1 m/s in einen Quader wird an dessen Fläche bei x = 0,47 mit einer Aufprallgeschwindigkeit von 1 m/s blockiert und schaltet 4 bis 6 ms nach der Berührung auf den Schleppfehler ab; nicht überwacht drückt sie an ihrer Stromgrenze mit 950 N auf den Quader; die X-Achse des XYZ-Portals hält auf AUS3 und AUS1 innerhalb von v² / (2a) an, während seine Z-Achse an einer Platte blockiert ist; eine um 45 Grad geneigte Kapsel hält (0,2 − 0,1) / √2 − 0,006 = 64,711 mm von einem Würfel; eine Stange des D3 ist nicht breiter als ihr Radius von 6 mm plus 0,1 mm; ein Punkt in einem Würfel ist so tief wie sein Weg hinaus; jede Überwachung spricht in dem von Hand gezählten Schritt an; ein Quader unter der Querfahrt des T-Portals hält 0,048 m, was bei den voreingestellten 0,3 m durchfällt und bei 0,04 m besteht.

## Flüssigkeiten

Quelle: [`liquid.rs`](../../crates/sim-components/src/liquid.rs)

`[payload.liquid]`: die Welle am Rand eines offenen Gefäßes und ihr Druck auf die Maschine, aus der linearen Theorie. Die seitlichen Eigenformen in jeder Richtung sind Pendel der Länge lₙ mit dem Anteil mₙ der Flüssigkeitsmasse; der Winkel eines Pendels ist die Neigung seines Teils der Welle.

| | lₙ | mₙ/m | Teil cₙ einer stetigen Neigung |
| --- | --- | --- | --- |
| Rund, Radius R, ξₙ die Nullstellen von J₁': 1,8412, 5,3314, 8,5363, ... | R / (ξ tanh(ξh/R)) | 2 tanh(ξh/R) / ((ξh/R)(ξ² − 1)) | 2/(ξ² − 1) = 0,837, 0,073, 0,028, ... |
| Rechteckig, Seite a, j = 2n − 1 | a / (jπ tanh(jπh/a)) | 8 tanh(jπh/a) / (j³π³h/a) | 8/(jπ)² = 0,811, 0,090, 0,032, ... |

Die Kreisfrequenz ist √(g/l), g mit der Beschleunigung des Gefäßes längs seiner eigenen Achse. Die Höhe an der Wand ist die halbe Breite × Σ cₙθₙ über die ersten 40 Eigenformen, alle mit dem einen Dämpfungsgrad. Was übrig bleibt, 0,5 % einer stetigen Neigung, wird mit dem Doppelten der bisher steilsten Neigung hinzugefügt, das es nicht überschreiten kann: Die Welle wird nie zu niedrig angegeben und höchstens 1 % zu hoch. Die beiden Richtungen addieren sich in einem runden Gefäß als Vektor und in einem rechteckigen in der Ecke. Das Pendel läuft längs der simulierten Bewegung, mit dem Werkzeug gedreht, jede Millisekunde, exakt für die darüber gehaltene Beschleunigung; der Durchlauf wird zweimal gerechnet, so dass ein von Durchlauf zu Durchlauf weitergetragenes Gefäß noch schwingt.

**Grenzen.** Lineare Theorie. Jenseits eines Zehntels der Breite spritzt die Flüssigkeit und beginnt umzulaufen (F. T. Dodge, *The New "Dynamic Behavior of Liquids in Moving Containers"*, SwRI 2000, die Neufassung von NASA SP-106, Abschnitt 5.1), darüber besteht also keine Welle, wie groß der Freibord auch ist; ihre Zahl ist dann keine Höhe, auf die man sich verlassen kann. Nahe der eigenen Frequenz der ersten Eigenform läuft die Welle eines runden Gefäßes auch bei geringerer Höhe um. Kein Deckel, kein Schaum, kein Spritzen.

**Was die Maschine spürt.** Die Masse der Nutzlast ist die der darin ruhenden Flüssigkeit. Jede der ersten fünf Eigenformen fügt mₙ g (θₙ − θ in Ruhe) hinzu, in der Höhe ihres Drehpunkts, h + (2 − cosh kh)/(k sinh kh) über dem Boden mit k = ξ/R oder jπ/a: eine Kraft und ein Moment am Werkzeug an einer Maschine, die dort eine Kraft aufnimmt, sonst über die Kinematik an den Motoren. Eine Eigenform läuft einem plötzlichen Anfahren nach, so dass die Achse zuerst m − Σmₙ bewegt und eine halbe Schwingung später m + m₁. Die Eigenformen darüber haben zusammen unter 0,2 % der Masse. Die Kraft wird über einen Schritt der Simulation gehalten; ihre Arbeit steht in der Zeile der Nutzlast der Bilanz. Mit ausgeschaltetem `effects.payload` drückt nichts, und nur die Welle wird ausgerechnet.

## Lineares Modell

Quelle: [`linear.rs`](../../crates/sim-components/src/linear.rs), `linearised` in [`shapes.rs`](../../crates/sim-components/src/shapes.rs)

A, B und C sind zentrale Differenzen der eigenen Gleichungen der Simulation in Ruhe (`Machine::equilibrium`) mit anliegenden Haltemomenten; D = 0.
Ohne Reibung sind die Schalter aus, die auf `friction` enden, und mit ihnen Rastmoment, Zahneingriff, Haftreibung und der lastabhängige
Wirkungsgrad des Getriebes. Das Spiel (`gearbox_backlash`, `gearbox_lost_motion`, `amplifier_backlash`) ist in beiden Fällen aus: In Ruhe ohne Last steht der
Motor in dessen Mitte, mit nichts verbunden. Zustände ohne Verbindung zu einem anderen werden weggelassen. An der Riemenachse gibt das Modell die
von Hand ausgerechnete Zweimassenformel von 5 bis 500 Hz auf 3 % und den simulierten Gleitsinus (`sweep`) auf 2 %.

## Alle Regelkreise zusammen

Quelle: [`mimo.rs`](../../crates/sim-components/src/mimo.rs)

`margins` öffnet einen Regelkreis und lässt die anderen geschlossen. Änderungen, die in alle Kreise zugleich kommen, können mehr bewirken. Mit allen geschlossenen Kreisen wird
an einem Motor nach dem anderen ein kleines Sinusmoment hinzugefügt und das Moment hinter diesem Punkt an allen gemessen: die Spalten von
S = (I + L)⁻¹ und mit T = I − S alles Weitere, über dieselben Frequenzen und in denselben Lagen wie `margins`; Drehzahl- und Lageregler
stecken beide darin, da beide geschlossen sind. Das braucht eine Simulation je Motor und Lage und sieht die Antriebe, wie sie abgetastet und
verzögert sind, was das lineare Zustandsraummodell nicht hat.

- Empfindlichkeitsspitzen: der größte Singulärwert von S und von T.
- Stabilität der nominellen Maschine: Der Lauf schwingt sich ein, und jeder Eigenwert λ von L (aus denen von S, über die Frequenz verfolgt) hält Abstand von
  −1: das verallgemeinerte Nyquist-Kriterium an den Ortskurven. Deren kleinste Reserven gelten, wo sich **alle** Verstärkungen oder **alle** Phasen gleich ändern.
- Kreisreserve (disk margin) α: die kleinste Größe einer komplexen Änderung f = (1 + δ/2) / (1 − δ/2), |δ| ≤ α, in jedem Kreis für sich, die die Maschine
  instabil macht: 1 / max µ(S − I/2) über die Frequenz. In jedem Kreis zugleich und unabhängig garantiert: Verstärkung hinauf und hinab um
  (1 + α/2) / (1 − α/2), Phase um 2 atan(α/2). µ wird durch Skalieren (Osborne) von oben beschränkt, die Reserve wird durch diesen
  Schritt also nie zu groß angegeben; bis zu drei Kreisen ist die Schranke exakt.
- `ratings.min_disk_margin` ist die Grenze; ohne sie wird nur stabil oder nicht beurteilt. α = 0,67 sind 6 dB und 37°.
- Literatur: Seiler, Packard, Gahinet, *An Introduction to Disk Margins*, IEEE Control Systems Magazine 40(5), 2020.

## Volle Physik

Quelle: [`full_physics.rs`](../../crates/sim-components/src/full_physics.rs), die Liste der Schalter [`effects.toml`](../../crates/sim-components/src/effects.toml)

Jeder Schalter aus `[effects]` steht in einer von zwei Listen: Physik, die an der Maschine geschieht, ob sie simuliert wird oder nicht, oder eine Wahl
dessen, der sie baut und in Betrieb nimmt (Input Shaping, Kerbfilter, ein lastseitiges Messsystem, rückspeisefähige Einspeisung, Überwachung …). Die Studie schaltet
die ausgeschaltete Physik ein, einen Schalter nach dem anderen in der Reihenfolge der Liste, und behält jeden, den die Maschine noch annimmt. Von zweien, die einander
ausschließen, bleibt der erste, und der andere wird mit dem Grund genannt; ebenso einer, dessen Werte der Konfiguration fehlen. Für ihn wird nichts eingesetzt.
Der eigene Anteil eines Effekts ist die Änderung, die er allein an der nominellen Maschine bewirkt: die des Prüfurteils, dessen Auslastung sich am meisten bewegt. Die Anteile
müssen sich nicht zur ganzen Änderung addieren. Worauf ein Ergebnis beruht, wird genannt: die Werte der neuen Effekte und ihre Kennzeichnungen.

## Fehlerbudget

Quelle: [`error_budget.rs`](../../crates/sim-components/src/error_budget.rs)

Der Fehler e = geplantes Werkzeug − Werkzeug eines wiederholten Durchlaufs, an dem Halt mit dem größten Mittel über die zweite Hälfte seines Verweilens und beim größten
Fehler einer Bewegung. Er ist ein Vektor über die Achsen der Maschine in m; wo auch Achsen drehen, der Weg des Werkzeugpunkts; an einer einzelnen Drehachse
in rad. Jeder Balken wird längs der eigenen Richtung n des Fehlers genommen, Balken addieren sich also mit ihren Vorzeichen: |e| = Nachlauf + Σ Ursachen + Rest.

- Eine Ursache mit Schalter: e·n abzüglich dessen des Durchlaufs ohne den Effekt. Eine Steifigkeit hat keinen: Mit verdoppeltem k halbiert sich eine Durchbiegung F/k, der Balken
  ist also das Doppelte dessen, was das Verdoppeln wegnimmt.
- Nachlauf: um was die Motoren in einem Durchlauf nachlaufen, in dem jede schaltbare Ursache aus ist. Wärme und Steigungsfehler bewegen eine Achse gegen ihren Geber, ohne
  die Dynamik zu berühren, und werden exakt addiert.
- Ohne Vorzeichen, über den Durchlauf: Geberschritte, Rauschen und das Schwingen um das Mittel am Halt; quadratisch addiert. Das Schwingen kommt aus einem Durchlauf mit tausendmal feineren Schritten und ohne Rauschen, sonst steckten beide noch einmal darin.
- Eine Spindel sind drei Federn in Reihe, ihre Welle, Mutter und ihr Lager; der Balken und sein Hebel ändern alle drei.
- Mit `[tolerances]` ein eigener Balken: eine Standardabweichung dessen, was [die Toleranzen](#fertigungs--und-montagetoleranzen) dort längs der Richtung des Fehlers ergeben. Er steht in keiner der beiden Summen: Die simulierte Maschine ist genau ihre Zeichnung.
- Der zweite Weg: das halbe Spiel mal dem Weg des Werkzeugs je Motorumdrehung; die Streuung q/√12 eines Geberschritts ebenso; bei Nachgiebigkeiten die
  Verformung unter Gewicht (`Machine::equilibrium`) und unter Trägheit, aus dem linearen Modell zwischen 1 und 3 Hz je Beschleunigung; bei einer Spindel die Kraft an ihrer Mutter, aus dem starren Modell, durch die Steifigkeit von Welle, Mutter und Lager, wo die Mutter steht. Er lässt
  Reibung und Prozesskräfte weg.

An der Riemenachse bei 10 m/s²: Riemen a/ω², Getriebeverdrehung M r/K und Spiel φ r/2 von Hand auf 6, 8 und 1 %
([`error_budget.rs`](../../crates/sim-machines/tests/error_budget.rs)).

**Grenzen.** Eine Ursache nach der anderen gegen die vollständige Maschine: Ein stark nichtlineares Paar (Reibung und Spiel an einem Halt) lässt einen großen Rest.

## Lernende Regelung

Quelle: [`learn.rs`](../../crates/sim-components/src/learn.rs), die Korrektur in `Sim::step` abgespielt

u₊ = Q (u + g J⁻¹ e), über den Durchlauf als eine Periode, Linie für Linie seiner Fourierreihe. J(ω) ist der geschlossene Kreis von den Sollwerten zu dem, was die Quelle
liest, eine Matrix über die Achsen, da der Sprung einer Achse die anderen bewegt, gemessen durch einen kleinen Sprung des Sollwerts jeder Achse an Stellen des
Durchlaufs; J⁻¹ ist die ihres Mittels. Q ist ein Tiefpass ohne Phase. Bei jeder Frequenz lässt ein Durchlauf höchstens σ_max(Q (1 − g J' J⁻¹)) des
Fehlers übrig, J' der Kreis an der ungünstigsten der Stellen; die Eckfrequenz wird gesenkt, bis das überall höchstens 0,9 ist, und eine Verstärkung, bei der keine
Eckfrequenz das erreicht, wird abgelehnt. Ein rad einer Drehachse zählt wie 0,1 m neben einer in m, dort und bei der Wahl des besten Durchlaufs.

Was gemessen wird, ist linear; der Lauf ist es nicht. Ein Durchlauf, der schlechter ausfällt als der beste (ein Antrieb an seiner Momentengrenze, klopfendes Spiel),
senkt die Eckfrequenz auf 0,6 davon und macht vom besten aus weiter; der zweite hintereinander beendet das Lernen. Die Untergrenze ist der Effektivwert zwischen zwei Durchläufen ohne
Korrektur. Von Hand: der Faktor eines Kreises erster Ordnung je Oberschwingung und zwei Achsen, die einander mitziehen (0,5); in
[`sim-machines/tests/learn.rs`](../../crates/sim-machines/tests/learn.rs) die Riemenachse (Geberfehler 15 → 1,1 µm, das Werkzeug unverändert bei 38 →
43 µm; vom Werkzeug aus 38 → 0,3 µm) und ein Arm.

**Grenzen.** Die Korrektur gilt für diesen Zyklus und diese Last. Störungen, die von Durchlauf zu Durchlauf verschieden sind, bleiben. Ob ein wirklicher Antrieb eine
Tabelle additiver Sollwerte annimmt, ist Sache seiner Steuerung.

## Sicherheitsabstand

T ist der längste Anhaltevorgang über den Zyklus plus die drei Ansprechzeiten, d das Detektionsvermögen, H die Höhe des Schutzfelds (mm und s). Der längste
Anhaltevorgang ist der ungünstigste innerhalb der Grenzen gefundene (`stop::worst_case`): die Nutzlast von 0 bis zu ihrer höchsten, alles mit `[bounds]`, das Moment einer Haltebremse ab 80 %;
jedes für sich an beiden Enden, angehalten, wo die Konfiguration am längsten und am weitesten anhält, dann alles zugleich, was es verschlechterte, in jedem Augenblick angehalten. Eine
Suche, kein Beweis. Eine Achse steht, sobald sie 0,1 s lang unter 10 mm/s oder 0,01 rad/s bleibt oder innerhalb des Stillstandsfensters schwingt.

ISO 13855:2010. Lichtvorhang, d ≤ 40 mm: S = 2000 T + 8 (d - 14), mindestens 100; über 500 mm S = 1600 T + 8 (d - 14), mindestens 500. 40 < d ≤ 70 mm:
S = 1600 T + 850. Hinüberreichen über die Oberkante: dasselbe mit C_RO aus Tabelle 1 der Norm als Zuschlag, der nächstniedrigeren Kante und der ungünstigeren der beiden
benachbarten Höhen des Gefahrenbereichs; das größere S zählt. Scanner: S = 1600 T + max(1200 - 0,4 H, 850) mit H ≥ 15 (d - 50). Zweihandschaltung: S = 1600 T + 250. Schutzeinrichtung: S = 1600 T + ihre Reichweite. Ein
Anhaltevorgang, der nicht endet oder an einem Endanschlag endet, gibt keinen Abstand.

ISO 13855:2024, nach DGUV FBHM-072 und dswerk.de: Lichtvorhang 12 (d - 40) + 208 für 40 < d ≤ 55 mm, 850 bis 120 mm; Scanner 1200 in jeder Höhe; Zweihandschaltung 550; dazu der Zuschlag
des Herstellers. Wie diese Ausgabe zwischen 1600 und 2000 mm/s wählt, war in keiner öffentlichen Quelle zu finden: Es ist wie in der von 2010 genommen.

## Reserve der Haltebremse

`brake-reserve`, je Motor mit einer Haltebremse, an dem die Schwerkraft zieht: das Moment in Ruhe ohne Reibung, das höchste über Enden und Mitten der
Hübe und dann längs jeder Achse von der ungünstigsten Stelle aus, höchstens M_low / 1,3. M_low ist das untere Ende der `[bounds]` des Bremsmoments, sonst 0,8 M. Beide Zahlen sind Einstellungen
(`[safety]`).

## Performance Level

Je Teil MTTFd = 1 / (Σ 0,1 n / B10d + Σ 1 / MTTFd_i), n die Schaltspiele im Jahr; höchstens 100 Jahre, in Kategorie 4 2500. Seine gefahrbringenden Ausfälle je Stunde sind die Zeile beim Wert oder darunter
in ISO 13849-1 Tabelle K.1 (wie Omron sie aus der Ausgabe 2015 nachdruckt), für einen Diagnosedeckungsgrad von 60, 90 oder 99 %; in den Kategorien B und 1 sind sie 1 / (MTTFd · 8760 h). Ein Teil, dessen Kategorie Forderungen an
MTTFd, Deckungsgrad oder gemeinsame Ursache stellt, die nicht erfüllt sind, hat keinen Level. In einer Reihe addieren sich die Ausfälle; der Level ist der der Summe, höchstens der des schwächsten Teils. Verschleißteile sind
nach B10d / n fällig, höchstens nach 20 Jahren. In Kategorie 2 gelten die Ausfälle nur, wenn das Teil 100-mal je Anforderung getestet wird, oder bei der Anforderung vor der Gefährdung, durch einen Kanal, der mehr
als halb so lange hält wie der getestete; ab 25 Tests zählen sie 1,1-fach, darunter gibt es keinen Level. Ein Teil, dessen gefahrbringende Fehler alle ausgeschlossen sind, zählt ohne Ausfälle, und die
Funktion erreicht höchstens PL d. Nicht betrachtet: Software, systematische Ausfälle.

Die Ausgabe ist ISO 13849-1:2023. Was sie geändert hat, stammt von ihren Autoren am IFA
([Fourth edition of EN ISO 13849-1](https://publikationen.dguv.de/widgets/pdf/download/article/4894)), nicht aus dem Text der Norm: Das vereinfachte Verfahren und Anhang K sind geblieben,
bis auf die beiden Bedingungen oben (die Tests der Kategorie 2 gelten jetzt überall, kein PL e allein auf Fehlerausschlüssen), und PFHd heißt PFH. Nicht umgesetzt: die Stufe
nach unten im Risikographen für eine unwahrscheinliche Gefährdung und das Verfahren ohne MTTFd; beides wegzulassen liegt auf der sicheren Seite.

## Leitungen und Schaltschrank

Der Querschnitt einer Leitung ist der kleinste, dessen Strom für ihre Verlegeart (IEC 60204-1), mal den Faktoren für die Lufttemperatur und die Häufung,
mindestens der Bemessungsstrom des Motors ist, oder der Effektivwert des Zyklus, wo dieser höher ist. Eine Ader hat 0,02063 Ω mm²/m (Kupfer bei 70 °C) mal Länge durch Querschnitt; das Dreifache davon kommt zum
Wicklungswiderstand des Modells, dessen Verlust R i² mit dem Effektivwert des Strangstroms ist, und der Zyklus wird noch einmal gefahren. Der Netzstrom ist
P / (√Phasen · U · Leistungsfaktor) in jeder Millisekunde, P die Leistung der Antriebe, ihre Verluste und der Rest. Die Leistung der Antriebe ist, was die simulierten Gleichrichter beziehen, abzüglich dessen, was eine Einspeisung
zurückspeist (`effects.dc_link`); ohne den Zwischenkreis ist sie Σ max(P_k, 0), da ein Gleichrichter nichts zurückgibt. Ein Antrieb ohne gedruckten Verlust wird mit 25 W + 10 W/A · I_RMS angesetzt.

Der Leitungsschutzschalter ist der kleinste der Charakteristik C, dessen Bemessungsstrom I_n über dem effektiven Strom liegt, dessen Sofortauslösung 5 I_n über der Spitze und dem Einschaltstrom liegt und dessen Bimetall
hält: ein Körper mit x' = (i² - x) / 4,574 s, über den Durchlauf wiederholt, unter (1,13 I_n)². In einem warmen Schrank trägt er weniger als I_n: I_n · (1 - 0,006/K · (ϑ_Schrank - 30 °C))
(`cabinet.breaker_derating_1_k`, ABB S 200 S), gegen den effektiven Strom und das Bimetall; was Nachbarn in einer Reihe einander nehmen, zählt nicht. Die Zeitkonstante ist die schnellste, die IEC 60898-1 erlaubt (2,55 I_n, 1 s lang aus dem Kalten gehalten). Einschaltstrom: √2 U / R
des Vorladewiderstands, einer je Gleichrichter. Kurzschluss: das Netz als Reaktanz, die Leitung kalt für den höchsten Strom; Außenleiter gegen Erde, warm, für den niedrigsten, ohne den
Spannungsfaktor c der Norm. Ab 10 I_n schaltet der Schalter innerhalb von 0,1 s ab; zulässig sind bis 32 A 0,4 s bei 230 V gegen Erde (0,8 s bis 120 V, 0,2 s bis 400 V, 0,1 s darüber) und bei größeren Schaltern 5 s (IEC 60364-4-41, Tabelle 41.1). Die Leitung übersteht es
mit √(I²t) / 115 mm². Die Zuleitung ist die kleinste, die den Schalter trägt, den Spannungsfall einhält, rechtzeitig abgeschaltet wird und es übersteht. Verzerrung: √((0,98 / λ)² - 1), λ der
Leistungsfaktor. Ein Motor behält nach Luft und Aufstellhöhe k = 0,67 bis 1 seines Dauermoments (die Tabelle von Siemens für 1FK7 und 1FT7, für jeden Motor genommen; was sie über 1 angibt, wird nicht benutzt): Sein Effektivmoment wird gegen k mal das S1-Moment bei seiner mittleren Drehzahl gehalten (wie `motor-s1`; ohne S1-Daten nicht beurteilt), die Erwärmung seiner Wicklung gegen k² der Bemessungserwärmung, die Kupferverluste beim k-fachen Moment. Sein Spitzenmoment behält er ganz.

Der Schaltschrank stellt sich auf die Temperatur seiner Umgebungsluft plus Wärme durch k A ein, mit A nach IEC 60890:
frei stehend 1,8 h (w + d) + 1,4 w d, an einer Wand 1,4 w (h + d) + 1,8 d h. Wo das zu warm ist: 3,1 P / ΔT m³/h Luft oder ein Kühlgerät für das, was die
Wände nicht abführen.

## Versorgungsnetze

Quelle: [`networks.rs`](../../crates/sim-components/src/networks.rs)

**Netz.** Die Zwischenkreise hängen an einer Spannung U₀ hinter R = 2 R_Leitung + (3/π) X (einphasig: 2/π), X die Reaktanz aus dem Kurzschlussstrom; 3/π X geht verloren, während der Strom von
einer Diode zur nächsten wechselt. In jedem Schritt laden die Kreise unter dem Knoten daraus: Σ (U₀ - U)/R = Σ C_k dU/dt, implizit gelöst. Kreise über dem Knoten nehmen nichts, ein Gleichrichter gibt nichts zurück.
Eine Dauerleistung P lässt U = (U₀ + √(U₀² - 4 R P))/2. „Alle Achsen zugleich“ ist das mit der Summe der höchsten Leistungen aller Antriebe (Mittel einer Millisekunde).

Ein Einbruch lässt für seine Dauer einen Anteil von U₀, ein Ausfall nichts. Beides wird von den schlimmsten Augenblicken des Zyklus aus gerechnet: jede Achse am schnellsten, größte Energie, höchste Leistung. Weg: wie
weit das Werkzeug von seinem Ort beim Ausfall wegkommt; Abweichung beim Einbruch: gegen denselben Augenblick ohne Einbruch. Geführter Halt: ein Halt der Kategorie 1 nach `mains.outage_detection_s`.
Ein Antrieb, dessen Zwischenkreis unter `ratings.dc_link_undervoltage_v` fällt, nimmt seine Pulse weg.

**24 V.** Das Netzteil hält t_N I_N / I (t_N beim Nennstrom I_N), 3 ms danach verlieren die Antriebe ihre Elektronik und die Bremsen fallen ein. Spannung am Ende einer Schleife R:
Spule U / (1 + R I/24 V), Elektronik (feste Leistung) (U + √(U² - 4 R · 24 V · I))/2. Spule einer Bremse: Ihr Kupfer hat das 1 + 0,0039/K · (ϑ - 20 °C)-Fache
seines kalten Widerstands, `supply_24v.brake_coil_c` das ϑ ihrer Daten; bei 120 °C zieht sie also 1/1,39 ihres kalten Stroms. Der Spannungsfall zählt mit der kalten Spule, das Öffnen mit der
warmen. (Das Moment, mit dem eine Permanentmagnetbremse hält, hängt nicht von der Spule ab, die dann stromlos ist.) i ~ 1 - e^(-t/τ), offen, sobald i den Wert hat, auf den `brake_pull_in_v` führt, τ so, dass
`brake.release_delay_s` bei `brake_least_v` stimmt:

```text
t_open = release_delay * ln(1 - U_in / U) / ln(1 - U_in / U_least)     never at U <= U_in
```

Späte Bremsen: Die Maschine wird mit ihnen eingeschaltet und gestartet, angegeben ist das höchste Motormoment, bevor sie offen sind. Sicherungen: die kleinste, die den Dauerstrom und für weniger als eine Sekunde
die Spitze hält. Ein elektronisches Modul begrenzt einen Kurzschluss auf das 1,5-Fache seines Einstellwerts und schaltet nach 0,1 s ab; ein Leitungsschutzschalter löst ab 1,5 × 5 (B) oder 1,5 × 10 (C) mal
Nennstrom sofort aus, wenn das Netzteil ihn 15 ms lang liefert, sonst über sein Bimetall nach einer Minute oder Stunde. Was das Netzteil nicht liefert, nimmt die Spannung für alle Zweige herunter.

Mittelwerte über Millisekunden: keine Schaltspitzen, keine EMV, kein Prellen der Schütze. Die Regelung des Netzteils gilt bis an seine Grenzen als ideal.

## Geometrische Kalibrierung

Kleinste Quadrate über gemessene abzüglich berechneter Werkzeuglage, nach Gauß-Newton mit Differenzenquotienten des eigenen `forward` der Maschine, über die Maße der Konfiguration, einen Nullversatz je Motor und das Koordinatensystem des
Messgeräts (alle sechs Werte, oder zwei Verschiebungen und eine Drehung bei einer Maschine in einer Ebene). Winkel zählen auf dem kurzen Weg. Meter und Radiant werden danach gewichtet, wie weit jede Art nach der Anpassung danebenliegt, neu angepasst, bis das Verhältnis steht: Ein schlechter Winkel verdirbt keinen guten Ort, und die Standardfehler sind die aus der eigenen Streuung jeder Art. Der Nullpunkt eines Motors ist, was zum Winkel des Gebers hinzukommt, um den wahren zu ergeben. An einer Maschine, deren Motoren jeder ein eigenes Bein treiben, hat jedes Bein seine eigenen Maße, und die Lage ist die, auf die sich alle Beine einigen.
Jede fünfte Lage wird zurückgehalten und nur geprüft. Werte, die die Lagen nicht trennen können, bleiben bei denen der Konfiguration und werden genannt.

## Fertigungs- und Montagetoleranzen

Quelle: [`tolerances.rs`](../../crates/sim-components/src/tolerances.rs)

Die Steuerung schickt die Motoren auf die Winkel, die die Zeichnung für eine Lage angibt; die gebaute Maschine ist eine andere, und ihr Werkzeug steht woanders. `[tolerances]` sagt, um wie viel jede
Ursache danebenliegen darf, wobei eine Standardabweichung ein Drittel der Toleranz ist (bei gleichmäßiger Verteilung 1/√3 davon):

| Ursache | Verschiebt das Werkzeug um |
| --- | --- |
| Maße, die `calibrate` findet; an einer Maschine, deren Motoren jeder ein eigenes Bein treiben, eines je Bein | das eigene `forward` der Maschine, mit ihnen neu aufgebaut |
| Nullpunkt jedes Motors, am Schlitten oder hinter dem Getriebe | dasselbe `forward` beim anderen Winkel |
| Teilung von Spindel, Zahnstange, Riemen oder Maßstab, je Motor | den Winkel mal dem relativen Fehler. Ein Maß, das nur die Ablesung eines Motors skaliert (Scheibe, Steigung), ist keine Länge, sondern dies; eines, das sie nur verschiebt (der Hub einer Schiene), ist der Nullpunkt. Unter 0,5 mm (einer Folie) geben die Klassen keinen Wert: weggelassen und genannt |
| Zwei nicht rechtwinklige Linearachsen | Winkel × Weg der schief stehenden Achse, ab ihrem Nullpunkt |
| Eine nicht gerade Linearachse | (T/2)(A sin + B cos)(2πs) über den Weg, T von Spitze zu Spitze: überall dieselbe Streuung |
| Eine Gelenkachse eines Roboters neben ihrer Richtung | die Drehung um den dem Werkzeug nächsten Punkt des Gelenks: Winkel × Abstand |
| Ein Gelenk eines Roboters neben seinem Ort, wo eine URDF-Datei die Längen hat | die Verschiebung selbst, in jeder Lage |

- **Monte Carlo**: 2000 Maschinen, jede Ursache neu gezogen; die Zahl ist die Länge des Werkzeugfehlers (und seiner Drehung) am Anfang des Zyklus und in 20 Lagen über den Arbeitsbereich: das Mittel und was 95 % und 99,7 % der Maschinen einhalten.
- **Lineare Summe**: σ² = Σ (∂x/∂pᵢ σᵢ)², aus Differenzenquotienten mit der Weite einer Abweichung. Sie gibt den Anteil jeder Ursache und prüft den ersten Weg; ab 5 % zwischen den beiden (bei wenigen Maschinen über drei Standardfehlern des ersten) sagt es das Ergebnis.

Die voreingestellten Toleranzen sind Schätzungen: Längen nach ISO 2768-1 Klasse m, deren Tabelle bei 4 m endet (darüber 2 mm · Länge / 4 m, eine Schätzung, die das Ergebnis nennt; Klasse f endet bei 2 m, Klasse v beginnt über 3 mm) ([amesweb.info](https://amesweb.info/fits-tolerances/iso-2768-linear-dimensions-tolerances.aspx) führt sie auf), eine gerollte Spindel der Klasse C7 ([THK](https://www.thk.com/eu/en/products/ball_screw/selection/0002/)) und eine Schiene der Klasse Normal ([THK](https://tech.thk.com/en/products/pdf/en_a01_076.pdf)); die
übrigen sind unsere eigenen. Jede, die eine Konfiguration nicht setzt, wird im Ergebnis genannt.

**Grenzen.** Gegen das eigene Gestell der Maschine, ohne Last, Wärme, Spiel und Regelung. Was in jeder Lage gleich ist, wird in der Praxis weggeteacht, die Zahl ist also die absolute Genauigkeit einer nicht vermessenen Maschine. Schief stehende Gelenke an den Beinen einer
Parallelmaschine werden nicht gezählt, aber genannt. Die Ursachen sind voneinander unabhängig; bei der Montage sortierte oder eingestellte Teile bekommen ihr eigenes `[[tolerances.of]]`.

## Messläufe und Abgleich

Die Lagesollwerte der Aufzeichnung werden nachgefahren (`trace::replay`), und die Momentendifferenz wird gesenkt, indem Coulomb- und viskose Reibung, die Massen, die die Motoren spüren, und die Trägheit der
Rotoren geändert werden, in höchstens sechs Runden. Die Steigungen kommen aus dem starren Modell bei den aufgezeichneten Sollwerten; ein Wert, der aus den anderen folgt, wird
weggelassen. Die Nutzlast ist bei allem abgehängt. Der Fehler ist der Effektivwert der Momentendifferenz durch das Spitzenmoment der Aufzeichnung. Ein konstanter Zug, den keiner davon erklärt (ein Kabel, eine Feder, der Versatz eines Sensors), ist ein eigener Wert je Motor: Er kommt zum nachgefahrenen Moment hinzu, sonst verdeckte er kleinere Fehler, und wird mit seinem Standardfehler gemeldet. Eine Aufzeichnung, die feiner ist als der eigene Takt der Sollwerte, wird zuerst
auf eine Zeile je Sollwert ausgedünnt: Ihre Treppe würde sonst als Beschleunigung gelesen.

## Pressen und Festanschläge

Quelle: [`press.rs`](../../crates/sim-components/src/press.rs), `Controller::press_on`, `at_stop` und `press_margin` in [`control.rs`](../../crates/sim-components/src/control.rs), `Sim::pushes` in [`sim.rs`](../../crates/sim-components/src/sim.rs)

- **Das Werkstück** (`[contact]`) ist eine Fläche auf einer Achse in m. Ist das Werkzeug um δ darin, drückt es mit F = k δ + c δ̇ zurück (oder mit seiner Kraft-Weg-Kennlinie statt k δ), nie ziehend. Der Druck wirkt, wo der eines Hindernisses wirkt: am Werkzeug an einer Maschine, die dort eine Kraft aufnimmt, sonst über die Kinematik an den Motoren. Seine Arbeit ist die Zeile „contact“ der Bilanz. Das Signal `contact.force` ist die Kraft der Hindernisse und die des Werkstücks, immer vorhanden, 0 ohne sie.
- **Festanschlag**: Die Antriebe fahren zum Ziel, ihr Moment dabei auf Haltemoment ± `torque_limit` · Spitzenmoment begrenzt. Der Anschlag ist, wo eine Achse ihrem Sollwert um mehr als `contact_error_m` nachläuft und sich das Werkzeug 10 ms lang um weniger als ein Zehntel davon bewegt hat. Am Anschlag drückt die Achse mit F = `torque_limit` · M_peak · i / r abzüglich ihrer Reibung.
- **Kraftregelung**: v = K_f (F_set − F), höchstens `approach_m_s` und um höchstens die Beschleunigung der Achse geändert, zum Lagesollwert integriert. Die Regelkreise der Antriebe bleiben, wie sie sind, der Wechsel von Lage auf Kraft hat also keinen Sprung: Das Pressen beginnt mit der Geschwindigkeit 0 der Ankunft. An einem Werkstück, das viel weicher als der Servoantrieb ist, ist die Kraft eine Verzögerung erster Ordnung, T = 1/(K_f k).
- **Phasenreserve**: L(jω) = K_f e^(−jωT_d) / (jω C(jω)), mit C allem, was hintereinander nachgibt: 1/k beim steifsten Wert in `[bounds]`, den Antriebssträngen und je Motor (∂x/∂θ)² / ((K_p + K_i/jω)(K_v + jω) − J ω²), dem Servoantrieb selbst. T_d ist die Verzögerung des Sensors, eineinhalb Profiltakte, die Takte des Feldbusses, (1 − Drehzahlvorsteuerung)/K_v und die mittlere Verzögerung des Input Shapers. An der Riemenachse bei 1e6 N/m ist der Servoantrieb nicht steifer als das Werkstück: 90° − ω T_d allein verspräche 85°, wo die Kraft schon schwingt.
- **Grenzen**: eine Achse in m, eine Kraft zur gleichen Zeit; das Werkstück ist elastisch; die Totzeiten innerhalb des Drehzahlreglers stehen nicht in der Reserve; die erste Berührung ist ein Aufprall auf k und c wie jeder andere, ein Anfahren an ein steifes Werkstück ohne Dämpfung prellt also. Die zeitoptimale Planung beurteilt die Bewegungen des Zyklus ohne das Pressen.

Handrechnungen in [`sim-machines/tests/press.rs`](../../crates/sim-machines/tests/press.rs): die Zeitkonstante, die Kraft an einem Anschlag, die Verstärkung, bei der das Schwingen zu wachsen beginnt, gegen die, die die Reserve nennt.

## Fehlereinspeisung

Quelle: [`inject.rs`](../../crates/sim-components/src/inject.rs) (der Zeitplan), `Sim::apply_faults` und `Sim::mirror_model` in
[`sim.rs`](../../crates/sim-components/src/sim.rs), `Machine::fault_parts` und `Machine::set_fault` in
[`machine.rs`](../../crates/sim-core/src/machine.rs); Plan und Liste der Fehler in
[development/fault-implementation-plan.md](https://github.com/Sparkz400/KinematicsSimulation/blob/main/docs/development/fault-implementation-plan.md) und
[fault-catalogue.md](https://github.com/Sparkz400/KinematicsSimulation/blob/main/docs/development/fault-catalogue.md). Konfigurationsschlüssel: [`[[fault]]`](../config-reference.md#fault-fault_options-and-fault_law).

- **Schwere über der Zeit.** Die Schwere eines Fehlers zur Zeit t ist vor `start_s` 0, dann `severity * min((t - start_s) / ramp_s, 1)`
  (ein Sprung, wo `ramp_s` 0 ist), und mit `pattern = "intermittent"` ab dem Start diesen Wert für `duty` jeder `period_s`,
  für den Rest 0. `Sim::step` rechnet sie am Anfang des Schritts für jeden Fehler aus und gibt der Maschine die Schwere nur,
  wo sie sich geändert hat (`Machine::set_fault`; exakter Vergleich, der Zeitplan ist eine reine Funktion der Zeit).
- **Die Maschine arbeitet mit dem, woraus sie gebaut wurde.** `set_fault(part, kind, severity)` ist eine Einstellung, kein Zuwachs: Eine
  Maschine behält ihre gebauten Werte und gibt die fehlerhaften als Funktion der Schwere, dieselbe Schwere ist also dieselbe
  Maschine, was auch vorher war. Nach `Sim::restore` und `Sim::reconfigure` setzt die Simulation jeden Fehler neu (eine neu gebaute
  Maschine ist gesund); die Momentaufnahme trägt die Schweren, und der serialisierte Zustand der FMU hat das Format 12 (er trägt die Fehler selbst, ein auf einer anderen Instanz gesetzter Zustand hat also die eingespeisten).
- **Die Steuerung weiß es nicht.** Mit Fehlern in der Konfiguration und ausgeschaltetem `fault_options.controller_knows` behält die Simulation
  eine zweite, ohne sie gebaute Maschine (`model`), und die Steuerung liest diese (`Controller::update`: die Vorsteuerung, die
  erwartete Reibung, das Moment, mit dem die Überwachung vergleicht). Sie wird nie gerechnet; vor jedem Schritt bekommt sie, was die Maschine
  außerhalb ihres Zustands behält (`Machine::memory`, Nutzlast, Verweilen, Bremse, Ventile, Temperaturen der Teile), so dass sie ohne wirksamen
  Fehler Bit für Bit die Maschine ist (Test `a_fault_at_severity_zero_leaves_the_run_bit_for_bit_as_it_was`). Auch die Pläne der
  Steuerung lesen sie (`Sim::planner`: `command`, `set_drive_mode`, `plan_path`, `plan_program`, `path_deviation`,
  `program_deviations`); die Prüfungen von Hindernissen und eigenen Teilen, die Energiebilanz, die Signale und die Szene lesen die fehlerhafte
  Maschine, die es ist, die sich bewegt.
- **Energie.** Was `set_fault` an der Energie der Maschine in ihrem Zustand ändert (eine gespeicherte Riemenenergie, die mit dem Riemen verschwindet, ein
  weicheres Teil), wird bei jeder Änderung in `Sim::fault_energy` gebucht, wie bei der Nutzlast, und ist die Zeile `fault`
  (`budget-fault`) der Bilanz, wo die Konfiguration Fehler hat: verlorene Energie positiv, wie in der Zeile des Zusammenstoßes.
- **Ablehnungen.** Ein Teil oder eine Art, die die Maschine nicht aufführt, eine Schwere außerhalb von 0 bis 1, ein negativer Start oder eine negative Rampe, ein
  aussetzender Fehler ohne positive Periode und eine Art, deren Modell einen ausgeschalteten Effekt braucht, werden abgelehnt, wenn die
  Simulation gebaut oder umkonfiguriert wird, bevor sich etwas ändert.
- **Der Fehlerbericht.** `Sim::fault_report` gibt je Fehler eine `FaultLine`: Teil, Art, die Schwere, die die Maschine jetzt hat, den
  Start, ob der Lauf dorthin kam (`begun`), und das erste Abschalten der Antriebe, wenn es beim Start oder danach kam, mit der Zeit vom
  Start bis dahin (der Zeit bis zur Erkennung) und den eigenen Angaben des Abschaltens (Überwachung, Antrieb, Anhalteweg, wann sie stand,
  `fault::Fault`). Die Zyklusanalysen tragen ihn als `CycleLoad::faults`; die Befehlszeile gibt ihn aus (`run`, `analyze`, `verdicts`). Ein
  Abschalten wird jedem Fehler zugerechnet, der vorher begann. Eine verschlissene Führung an der Einzelachse löst das Momentenband 62,5 µs (einen
  Grundschritt) nach ihrem Beginn aus, wo die Steuerung die gesunde Reibung erwartet; ein abgescherter Antriebsstrang des D3 löst nichts aus, da die
  Antriebe ihren Motoren folgen. Test `the_fault_report_says_what_the_monitoring_made_of_each_fault`. Noch nicht in den Ergebnissen von Python und
  MCP.
- **Signale.** `fault.active_count`, `fault.severity_max`, `fault.tripped` (ein Antrieb hat abgeschaltet), `fault.energy` (J), `fault.part_slid` (m, wie weit das Teil auf seinem Werkzeug gerutscht ist), am
  Ende der Signalliste, 0 ohne Fehler: Eine Signalliste, die von der Konfiguration abhängt, taugte nicht für eine FMU.
- **Was sich löst: Rutschen** (`sim_core::Loose`, `Machine::loose`; `mech::Gearbox::slide`, `Belt::pay_out`, das `slide_web` des Wicklers). Eine
  Verbindung eines Antriebsstrangs hält eine Grenze M_max: Vollwert × das Spitzenmoment des Motors / Schwere, am
  Abtrieb mal der Übersetzung. Was ihre Federn, die Hysterese und der Maxwell-Zweig zusammen tragen, wird dort innerhalb des Schritts gekappt, und am Ende des Schritts ist die Verdrehung x jenseits des x_h, das
  M_max hält, gerutscht (elastisch-plastische Rückführung): Der Rutschweg wächst um x - x_h, ihre Reibung hat M_max |x - x_h| aufgenommen, gebucht in
  der Zeile `fault` der Bilanz. Der Motor dreht also weiter, die Last bekommt M_max und nicht mehr, und die Federn entspannen sich bei einer
  Umkehr zuerst. Wo M_max während einer Rampe der Schwere fällt, ist, was jenseits der alten Grenze stand, bei der neuen gerutscht, und nur der
  Rest geht mit dem Speicher der Federn (`Loose::fell_from`). Eine Hysterese, die allein mehr als M_max hielte, hält M_max. Spiel, Steifigkeitskennlinie, Hysterese und Maxwell-Zweig des Antriebs bleiben auf der Seite der Feder, wie sie sind. Von Hand
  (`faults_loose.rs`): An der nackten Einzelachse bewegen 0,05 × 3,8 N m × 5 / 0,02 m = 47,5 N 6,25 kg mit 7,60 m/s², wo die Bewegung
  10 verlangt. Die Klemmung eines Riemens lässt oberhalb von F_max = Vollwert × Vorspannung / Schwere Riemen aus ihrem Abschnitt, nur in eine Richtung (ein Riemen
  kann sich nicht zurückschieben): Bei einem Zehntel von 300 N bekommt der Schlitten von 6 kg 30 N, 5 m/s². Die Bahn auf der Walze des Wicklers
  rutscht, wo sich die Kräfte ihrer beiden freien Längen um mehr als das Verhältnis exp(π μ / s) der Seilreibung unterscheiden; mit 100 N und μ / s 0,01 bekommt die Walze
  3,1 N der 5,5 N, die sie braucht. Der Dämpfer der Bahn nimmt dann die Dehnungsrate einer rutschenden Bahn. Das Rutschen steht weder im Zustand noch im `memory` der Maschine, das gesunde Modell der Steuerung
  weiß also nichts davon; eine Momentaufnahme und ein Neubau (`reconfigure`, `sync_plant`) tragen es.
- **Was sich löst: Spiel.** Fügt dem eigenen Spiel des Antriebs Schwere × Vollwert an totem Gang hinzu, in derselben Totzone mit
  demselben Kontakt (die Flanken drücken, ziehen nie; `Gearbox::beyond`): eine ausgeschlagene Scheibenbohrung in rad an der Riemenscheibe, eine lose Mutter und ein
  axial loses Festlager in m am Schlitten der Spindel, ein Spiel c in den Bolzen einer Parallelmaschine als c / l an einem
  Antrieb mit der Armlänge l (die ganze Trägheit des Arms steht dann auf der Plattformseite des Spiels). Von Hand: Der tote
  Gang einer langsamen Hin- und Rückbewegung ist das Spiel, 0,2 mm bei einer Bohrung mit 0,01 rad an 20 mm. Bei der Schwere 0 ist die Grenze
  unendlich und das Spiel 0, und gerechnet wird bis auf das Bit wie gesund. Die Teleskopwelle eines Deltas und ihre Kreuzgelenke haben
  ihr Spiel in rad um die Welle; das Werkzeug des T-Portals an seinem Flansch eine Totzone in der Neigung der Z-Achse (`tool`/`loose_on_flange`).
- **Der Reibungsfehler der Führung** (Einzelachse `guide`, T-Portal `guide.x` und `guide.z`, `friction`): Coulomb-, Haft- und viskose Reibung der Führung mal
  1 + severity (A - 1), A das Gesetz `guide_friction_at_full` (`faults.toml`, `[estimate]` 5, eine Führung, die ihre
  Schmierung verloren hat oder im Schmutz läuft, hat das Drei- bis Zehnfache ihrer Reibung). Von Hand: Schwere 0,5 und A = 5 geben 3; eine Rampe von
  0,1 s ab 0,01 s erreicht bei 0,06 s 0,25 der Schwere 0,5, also das 1 + 0,25 * 4 = 2-Fache der Reibung (Test
  `the_severity_follows_the_start_and_the_ramp`).
- **Die Fehler der Nutzlast, des Prozesses und der Luft** (jede Maschine): Die Werte der Konfiguration, die die Strecke, und nur
  die Strecke, anders hat (`Sim::plant_edits`: `mass.payload_kg` oder das ihrer Tabelle, `process.force*`, `thermal_feedback.ambient_c`),
  werden aus den Schweren der Fehler ausgerechnet, in Stufen von 0,05, so dass eine Rampe die Maschine höchstens 20-mal neu baut; ändern sie
  sich, baut `Sim::sync_plant` die Strecke mit ihnen neu aus der Konfiguration, überträgt den Zustand (`adopt_state`), sagt der
  Maschine noch einmal, was ihr gesagt war (Nutzlast, Verweilen, Bremse, Speicher, Temperaturen, ihre eigenen Fehler), und bucht die Änderung ihrer
  Energie in der Zeile `fault`. Das gesunde Modell behält die konfigurierten Werte, Vorsteuerung und Reibungserwartung der
  Steuerung sind also die alten. Ein `drop` braucht keinen Neubau: Das Nutzlastkennzeichen der Strecke ist das der Steuerung und nicht fallen gelassen
  (`Sim::step`, `apply_faults`). Von Hand, Tests in `faults_payload.rs`: 7 / 6 des Haltemoments bei einer um 0,5 schwereren Nutzlast an einer
  Last von 6 kg, 2 / 3 nach dem Fallenlassen von 2 der 6 kg mit 1,962 J in der Zeile `fault`, 0,08 gegen 0,24 N m Moment im Verweilen bei 20 gegen
  60 N und die Viskosität des Führungsöls bei 45 °C (0,3422 der Bezugsviskosität) im Moment des Antriebs in Fahrt. Der
  Schwerpunkt (`cog_shift`) skaliert `mass.payload_offset_m`, eine Liste; die Haltemomente des Tripods ändern sich proportional zur Verschiebung
  (bei Schwere 1 doppelt so viel wie bei 0,5). Ein Wiederherstellen legt die Fehler der Momentaufnahme sofort an die Strecke an (`restore` ruft
  `sync_plant` auf). An jeder Maschine mit einer Nutzlast gemessen, Profil `quick`: Ein Neubau kostet 0,1 bis 9 ms (der Bau der Maschine
  und `adopt_state`; 23 ms am delta-h4), eine Rampe von 0,2 s mit 20 davon an den meisten Maschinen 0,05 s und am delta-h4 0,46 s.
- **Der Strang eines Schrittmotors** (`motor.<id>`, `phase_open`): In `Stepper::control` ist der A-Teil des Stromsollwerts 0, der Chopper
  bringt den Strom der Wicklung darauf, wie er ihn auf jeden Sollwert bringt (die Energie bleibt also gebucht), und `current_limit` skaliert die
  Amplitude. Von Hand (Modultests in `stepper.rs`): Beim Befehl 0 liegt der Zeiger des Antriebs längs A, und ein offenes A gibt überhaupt kein
  Moment (eine Last von 0,2 N m lässt den Rotor davonlaufen), bei 90 Grad elektrisch steht der ganze Strom in B, und das Haltemoment ist das ganze
  1 N m (0,6 N m lenken ihn um asin 0,6 / 50 in jede Richtung aus); beim halben Strom werden 0,4 N m bei asin 0,8 / 50 gehalten und 0,6 N m
  nicht.
- **Wiederkehrende Störungen** (`crates/sim-components/src/disturb.rs`, `disturb.toml`; jede Maschine): zwei Elemente. Ein `Turn` ist ein
  Moment an der Welle eines Motors über deren eigenem Winkel θ, n-mal je Umdrehung: A sin nθ, ein Schleifen A (1 + cos nθ) / 2 gegen die Bewegung (ihr
  Vorzeichen über 1 rad/s) oder ein Stoß, eine Sinusschwingung über ein Zehntel jeder Periode. n folgt aus der Geometrie: Überrollung n_b/2 (1 ∓ d/D),
  Kugeldrehung D/d - d/D, Käfig 1/2 (1 - d/D), Zahneingriff z_s (1 - 1/i) einer Planetenstufe mit festgehaltenem Hohlrad. Ein `Spot` wirkt längs einer
  Achse x: eine Reibung F sin²(πu) oder ein Ruck F sin(2πu) als Kraft auf den Schlitten, oder ein Fehler e(x) der Übertragung als
  Kräftepaar +K e auf den Schlitten und -Jᵀ K e auf die Motoren, K die dortige Steifigkeit der Antriebsstränge (`Machine::trains`, oder die eigene
  Matrix der Maschine, wo ein Riemen um zwei Motoren läuft, `Machine::axis_drive`), aus der Energie
  K (x - Jθ - e)² / 2 der Feder: In Ruhe steht der Schlitten um e daneben, was K auch ist, abzüglich dessen, was trockene Reibung zurückhält, und bis auf das Spiel des Getriebes. Die Kraft wirkt auf die eigene
  Koordinate der Achse (`Machine::set_axis_force`), also weder auf ein nachgebendes Gestell noch auf das, was sich auf den Schlitten stützt. Eine Ordnung,
  die bei der Höchstdrehzahl des Motors schneller als zweimal je Grundschritt wiederkommt, wird abgelehnt (`error-fault-too-fast`): Es gäbe Alias-Effekte. Weggelassen: der Zug F e′ der
  übertragenen Kraft an der Steigung des Fehlers, der wechselnde Radius von Scheibe und Rolle (nur ihr Moment) und die Resonanz eines gerissenen Laufrings
  (seine Welligkeit ist ein Sinus bei der Überrollfrequenz, kein Aufprall). Die Elemente werden in jeder Stufe der Integration ausgewertet, ihre Arbeit
  wird mit dem Zustand integriert und in der Zeile `fault` der Bilanz gebucht; bei der Schwere 0 gibt es keine, und der Schritt ist der gesunde.
- **Riemen, die verlaufen, an einer Stelle rutschen oder an einer losen Platte hängen** (`disturb.toml`, `inject::LOOSE_KINDS`). Die Reibung der Bordscheibe ist
  0,03 P r / i am Motor (P die Vorspannung, r der Radius der Scheibe, i die Übersetzung). Ein Riemen, der nach dem Weg s ab der Stelle, an der er gerade läuft, zur Seite wandert, bremst mit
  2 P clamp(Schwere × s / 0,2 m − 1, 0, 1). Eine Umlenkrolle mit dem Schlag e verlängert den Riemen um 2 e sin(s / r_Rolle); die beiden Federn EA / L geben dem Schlitten davon den Anteil
  L_Seite / L, L die Schlaufe und L_Seite das Stück zwischen Schlitten und Motorscheibe ohne die Rolle. Ein kahles Stück ist das Rutschen von oben, dessen Grenze nur
  gilt, solange der Winkel des Motors das Stück auf der Scheibe hat (`disturb::Element::Gate`, in jedem Schritt nachgesehen). Eine lose Klemmplatte ist ein Spiel im Weg des Riemens
  am Schlitten, durch r ein Winkel an der Scheibe. Eine Seitenlast F_a auf das Lager einer Scheibe zählt nach ISO 281 für ein Rillenkugellager: P = 0,56 F_r + 1,99 F_a, wo
  F_a / F_r über 0,22 liegt, darunter F_r (die Zeile der leichten Axiallasten, wie in den technischen Unterlagen von New Hampshire Ball Bearings).
- **Ein Wellgetriebe, das überspringt** (`gearbox`/`ratcheting`, `mech::Gearbox::slide`): Der Flexspline hat zwei Zähne weniger als der Circular Spline, 2 i Stück, ein
  Zahn ist also π / i am Abtrieb. Über der Grenze M gehen die Zähne auseinander, übertragen 0,2 M, solange sie aufreiten, und greifen beim nächsten Vielfachen von π / i wieder; die Energie dafür,
  (M² − (0,2 M)²) / (2 K₁) aus der Feder und 0,2 M über den Rest des Wegs, ist die Zeile `fault`. Der Geber des Motors sieht es nicht. Ein Gelenk, das
  stehen bleibt, während die Zähne aufreiten, bleibt zwischen zwei Eingriffen, bis es weiterbewegt wird.
- **Eine krumme Spindel** (`screw`/`bent`): m y'' + c y' + k (y − e exp(iωt)) = 0 der ersten Biegeform der Welle, die Masse die halbe der Welle und die kritische Drehzahl
  die ihrer Bemessung, (λ / l)² √(E / ρ) d / 4: y = e / √((1 − ρ²)² + (2 ζ ρ)²). Der Dämpfer nimmt dem Antrieb c ω² y², ein Moment c ω y² an der Welle. Das Schleppen ist das stationäre zur
  augenblicklichen Drehzahl (die Zeit zum Aufschaukeln, 1 / (ζ ω_c), fehlt); die Seitenkraft der Welle auf Mutter und Lager ist nicht modelliert.
- **Führungen** (`guide`/`play`, `rail_bowed`, `rail_sag`): Was eine Führung quer zu ihrem Weg tut, zeigt sich an den anderen Linearachsen der Maschine als Fehler ihrer
  Übertragung: e = 0,2 mm sin(π u) über die Länge der Schiene, oder bei einem Spiel e = die eigene Verformung des Antriebsstrangs innerhalb von ± 50 µm, so dass dort nichts
  den Schlitten hält. Eine Schiene über die doppelte Stützweite hat ein Achtel ihrer Biegesteifigkeit (F L³ / 48 E I). Das Kippen um die eigenen Achsen der Führung fehlt: Auf
  Führungen dreht sich nur die Brücke, die auf ihren zwei Schienen giert (`effects.gantry_yaw`, Maschinendateien).
- **Der Luftspalt des Linearmotors**: Die Anziehung geht mit B², die Kraftkonstante mit B; ein Spalt, der die Anziehung auf das a-Fache bringt, ändert Kraftkonstante und Gegenspannung
  also auf das √a-Fache (`DriveFaults::gap`).
- **Eine Rolle neben ihrer Achse und eine Bahn in Falten** (Wickler): Bahngeschwindigkeit und Hebel sind beide r + e cos φ, die Leistung ist also auf beiden Seiten dieselbe; in Falten trägt die halbe Breite,
  mit dem halben E.
- **Diagnose** (`diagnose.rs`, `pattern.rs`): der Zyklus mit und ohne die Fehler, ab dem Start über zwei Durchläufe, in Mitteln über 0,25 ms.
  Die Signale werden nach RMS(fehlerhaft - gesund) / (max - min des gesunden) geordnet. Der Ort wird in dem gesucht, was jeden Motor belastet, und nicht im
  Signal, das nachschwingt: ΔLast = ΔMoment - J Δω̇, J die starre Trägheit, solange die Achsen der beiden Maschinen auf 2 % ihres
  Fahrwegs beieinanderbleiben. Was eine lineare Anpassung an die Drehzahl aller Motoren, deren Vorzeichen und deren Beschleunigung erklärt, wird herausgenommen (eine Reibung, eine Masse: „kein
  Muster und kein Ort“, wo davon nichts bleibt). Was bleibt, wird bei jeder Ordnung bis 40, die mindestens
  4-mal wiederkommt, über den Winkel des Motors gefaltet, das Muster an den geraden Perioden angepasst und an den ungeraden beurteilt, so dass eine zufällige Form nichts zählt; oder über den Weg jeder Achse, wo 80 %
  davon in höchstens 16 % des Wegs liegen müssen, bei jedem Durchgang gleich, nicht an einem Ende der Bewegung und über weniger als 0,4 einer Motorumdrehung. Ein
  Muster, das auch die gesunde Last hat, ist kein Befund. Unter diesen Schwellen heißt es „nicht eindeutig“, unter einem 4096stel des Spitzenmoments „zu klein“.
  Jede Fehlerart bei Schwere 1 an zwölf Maschinen, je ein Motor (`docs/development/PROGRESS.md`): Von den Fehlern mit einer Ordnung oder einem Ort
  (226) werden 178 benannt, 2 mit einem Vielfachen, 45 sind nicht eindeutig und 1 ist falsch (ein Zahn des Katzgetriebes des Krans, der auf dem Fahrweg einmal schlägt, sieht wie
  ein Ort aus); von den 426 anderen bekam 1 eine Ordnung (ein Grenzzyklus der Spindel des SCARA bei langsamem Feldbus, eine feste Frequenz).
  Vorher wurden 110 von 219 benannt und 38 falsch, und 120 der 419 anderen bekamen eine Ordnung oder einen Ort.
- **Verschleiß und der Wartungsregler** (`crates/sim-components/src/wear.rs`, `wear.toml`; jede Maschine): Eine Verschleißart ist eine
  Regel, die Konfigurationswerte, die sie skaliert, nach Schlüssel und das Gesetz, das deren Faktor bei Schwere 1 gibt; die Strecke wird aus der
  skalierten Konfiguration neu gebaut (`Sim::sync_plant`, wie bei der Masse der Nutzlast), jedes Feld, das eine Maschine aus einem Wert ableitet, folgt ihm also (die
  Steifigkeitskennlinie des Getriebes, die Abschnittssteifigkeit eines Riemens), wo das Skalieren eines Felds die anderen veraltet ließe. Von Hand: Die
  Reibungskennlinie der Einzelachse ist bei Schwere 0,5 das 1 + 0,5 (3 - 1) = 2-Fache der gesunden, und ein Riemen, der Vorspannung verlor,
  ist in Ruhe mit dem 0,7-Fachen seiner 300 N gespannt. Für jede Maschine der Crates und aus `machines/` und jede für sie geltende Regel hat die
  Strecke, die der Fehler macht, die Ableitungen und die Energie der Strecke, die aus der von Hand skalierten Konfiguration gebaut ist, auf
  1e-9, und jede Regel ändert die einer Maschine (das Spiel einer Zahnstange ist ein totes Band, in dem der Zustand des Tests sitzt, dort wird also nur die
  Gleichheit geprüft). Bei Schwere 1 wird an jeder Maschine eine vernachlässigte Strecke gebaut und läuft eine Viertelsekunde mit endlichem Zustand.
  Die Änderungen werden nur gesucht, wenn sich eine Schwere um eine Stufe von 0,05 bewegt (bei jedem Schritt gesucht, brauchte der Test mit überall vernachlässigter Wartung
  61 s statt 7,6 s).
- **Regelarten, Ausfälle ohne Hälfte und Auswahl** (`wear.toml`): Das Gesetz einer Regel ist ein Faktor (`scale`, die Vorgabe) oder ein Betrag, der
  hinzukommt (`mode = "add"`: Ein Spiel, das bei 0 beginnt, lässt sich nicht skalieren); Gruppen `also` geben einem Fehler mehr als ein Gesetz (ein Riemen, der
  verhärtet, wird steifer und weniger gedämpft); `discrete` gibt ab Schwere 0,5 die ganze Änderung (tausendfache Reibung hält ein Teil in Mikrosekunden an: solange der Fehler wirkt, wird der Schritt dafür feiner geteilt, bis 256-fach, und der Lauf dauert so viel länger); `slider = false` hält eine Regel aus
  dem Wartungsregler heraus, wo sie einen Wert doppelt zählte oder einer anderen widerspräche. Ein Fehlerteil `guide.x` nennt die Regel `guide` und
  die Auswahl `x`, die die Werte nimmt, deren erstes durch Punkte getrenntes Segment auf `_x` endet oder die ein Segment `x` haben; ein Teil, das die Maschine selbst
  aufführt (ein Riemenabschnitt `belt.1`), geht vor. Ein Fehler, dessen Regel keinen Wert hat, den der Faktor ändern könnte (alle null), wird abgelehnt wie einer
  ohne Wert. Der Test auf Gleichheit vergleicht nun auch die Signale der Maschine und ein Rütteln, das weit genug ist, ein totes Band zu verlassen.
- **Verschmutzte Kühlung und Verschleiß über Stunden** (`cooling`/`fouling`, `maintenance.hours`): Die Wärmewiderstände gehören zu den
  erwärmten Teilen der Simulation (`Sim::heated`), nicht zur Strecke, der Fehler multipliziert also `resistance` und
  `time_constant` jedes Teils mit der Änderung von `1 + severity × (law - 1)`, wenn sich eine Schwere bewegt (die Wärmekapazität bleibt, tau
  folgt also R); eine Momentaufnahme trägt sie. Von Hand: Am Getriebe der Einzelachse werden 1,5 K/W und 1200 s bei Schwere 0,5 und Gesetz 1,5 zu
  1,875 K/W und 1500 s, und die Erwärmung des ersten Schritts ist (1 - exp(-dt / 1500 s)) × 1,875 K/W × der Verlust des Schritts. Verschleiß über Stunden ist
  die Stellung `(hours / life)^shape` des Reglers und nichts weiter: Lebensdauer und Form sind Annahmen (siehe die Konfigurationsreferenz),
  darum ist die Stellung das Einzige, was eine gemessene Kurve zu ersetzen hätte.
- **Der Strang eines Asynchronmotors** (`motor.<id>`, `phase_open`, Strang a der Sternschaltung, kein Sternpunktleiter): i_a = 0 und damit
  i_b = -i_c, was im Ständerkoordinatensystem (alpha auf Strang a, beta quer über b und c) i_s,alpha = 0 ist. Ein neuer Zustand ist nicht nötig: Solange
  der Strang offen ist, werden die Flüsse im Ständerkoordinatensystem gehalten (`Induction::reframe`; w_k = 0 in `rates`) mit
  psi_s,alpha = (L_m / L_r) psi_r,alpha, und Moment, Leistung und Energie des Modells gelten weiter. Der Umrichter rechnet in seinem eigenen Koordinatensystem
  weiter (`Phases::frame_angle`): Die Spannung, die er stellt, wird aus diesem herausgedreht, wobei nur ihr Beta-Teil die Wicklung erreicht (beim mittleren
  Winkel des Schritts, innerhalb von U_dc / sqrt 3, u_alpha schwimmt und leistet keine Arbeit), und die Ströme, die er sieht, sind die des Ständers, in dieses hineingedreht. Das Öffnen
  nimmt die Energie des unterbrochenen Stroms aus der Wicklung (der Alpha-Ständerteil der Flüsse fällt auf das Minimum; gebucht in
  der Zeile `fault` der Bilanz; das erneute Schließen dreht die Flüsse nur zurück); eine Freigabe bei wirkendem Fehler legt ihn an den neuen
  Antrieb an. Von Hand (Modultests in `induction.rs`, U/f, Rotor festgehalten): In Ruhe ist das Moment in jedem Augenblick 0 und der Strom der
  pulsierende des festgebremsten Läufers, 22,385 A; laufend ist das mittlere Moment das der beiden gegenläufigen Drehfelder, 3/2 p R_r L_m^2 (I / 2)^2
  (s'_f / (R_r^2 + s'_f^2 L_r^2) - s'_b / (R_r^2 + s'_b^2 L_r^2)) bei I = 2 U / |Z(s'_f) + Z(s'_b)|, s'_f = w - w_r und
  s'_b = w + w_r, auf 0,5 % bei Schlupfen von 4, 20 und 60 %. Der feldorientierte Antrieb lässt sich über seine Koordinatensysteme hinaus nicht von Hand prüfen (Spannung
  und Strom um den Winkel gedreht, von Hand; die Energie beim Öffnen, 1,0494 J für einen gegebenen Zustand): Er hat keine Phasenausfallüberwachung,
  seine Regler regeln Ströme, die sie nicht stellen können, und das Moment schwingt (beobachtet bei 100 rad/s, 5 N m verlangt: -8,8 bis +5,3 N m
  um ein Mittel von -1,9 N m, der Fluss 0,63 statt 0,995 Wb). Am Hubwerk mit Asynchronmotor, der Strang nach 0,4 s einer Bewegung von 0,3 m
  geöffnet, hält der Schlitten 0,13 m zu kurz (gesund: innerhalb von 1 mm), und die Bilanz schließt auf 2e-5 J von 186 J mit 0,144 J in der Zeile
  `fault`. Nicht modelliert: das eigene Abschalten des Antriebs bei Phasenausfall, die Erwärmung des Motors durch die Unsymmetrie über seinen Kupferverlust hinaus, das
  Nullsystem (eine Sternschaltung ohne Sternpunktleiter hat keines).
- **Die Fehler der Sensoren und des Feldbusses** (jede Maschine): Die drei Arten des Gebers stehen in `DriveFaults` und wirken in
  `Drive::read_encoder` (Einfrieren: Die Abtastung wird nicht genommen; Rauschen: Schwere × Gesetz × die eigene gaußsche Folge des Antriebs; Exzentrizität:
  Amplitude × Sinus des Motorwinkels, vor der Quantisierung zur Ablesung addiert), sie erreichen also den Lageregler und den
  Drehzahlregler, wo er seine Drehzahl aus den Lagen nimmt (`speed_from_positions`). Der Versatz des lastseitigen Maßstabs wird vor dessen Quantisierung zu den
  Werkzeugachsen addiert (`Controller::bus_faults`). Ein verlorenes Telegramm (`frame_loss`, aus der Folge des Feldbusjitters
  gezogen) wird als Kopie des vorigen eingereiht und in `fieldbus_lost` gekennzeichnet, so dass es bei der Ankunft nichts
  ändert und die Uhr des Antriebs seit dem letzten Sollwert nicht neu startet; `latency` fügt dem Zeitstempel jedes Telegramms Takte hinzu. Von
  Hand, Tests in `faults_sensor.rs`: Eine eingefrorene Ablesung bewegt sich nicht, während der Motor es tut, 1 mrad Rauschen gibt eine
  Standardabweichung von 1 mrad auf 6 %, die exzentrische Ablesung liegt um die Amplitude daneben, ein um 0,5 mm verrutschter Maßstab lässt den Schlitten
  0,5 mm zu kurz, die Hälfte der Telegramme verloren halbiert die Änderungen des Sollwerts (auf 25 von 300), 4 Takte Latenz legen den Sollwert
  4 ms zurück, 1 rad bei 250 rad/s.
- **Die Fehler der Versorgung** (jede Maschine; Teile `supply`, `dc_link`, `brake`): `mains_sag` und `capacitor_ageing` und
  `resistor_open` ändern die Werte, mit denen die `DriveParams` der Steuerung gebaut wurden (Zwischenkreisspannung, Spannungsgrenze der Wicklung,
  Spitzenleistung des Bremswiderstands, Zwischenkreiskapazität; `Controller::set_supply_fault`, als `SupplyFaults` behalten und nach jedem
  `apply_config` wieder an die gebauten Werte gelegt), für die Antriebe der Strecke und die eigenen der Steuerung. `outage` sperrt
  die Antriebe in `Sim::apply_faults`, und wieder, wann immer währenddessen eine Freigabe eintrifft. Die Bremsenfehler überschreiben den
  Einfall, den die Maschine bekommt (`Sim::plant_brake`); das gesunde Modell bekommt den Befehl. Von Hand, Tests in
  `faults_supply.rs`, mit den Werten der Handrechnungen: Gealterte Kondensatoren (0,6 von 470 µF) heben den Zwischenkreis bei gleicher Bremsenergie auf 229,7 V, der Chopper
  hält 224,65 V und verheizt den Rest; mit offenem Widerstand ist die Spitze die 229,7 V; ein Einbruch auf 0,7 senkt die Drehzahl, die
  die Spannung erreicht, auf 0,7 (Eisenverlust und Sättigung bringen sie auf 0,685, auf 2 %); eine geschlossen klemmende Bremse braucht bei
  konstanter Geschwindigkeit das Bremsmoment von 1 N m, eine offen klemmende lässt eine gesperrte senkrechte Achse in 0,1 s um 3 bis 5 cm fallen.
- **Die Fehler der Antriebe** (jede Maschine, Teil `motor.<id>`, Arten `magnet_loss`, `current_limit`, `encoder_offset`,
  `amplifier_dead_band`, die letzte im Ausgang des Drehzahlreglers hinter den Grenzen): die der
  Steuerung, von `Controller::set_drive_fault` in `Drive::faults` gesetzt (das eine Momentaufnahme mit der Steuerung trägt),
  nicht von der Maschine. Die Parameter des Antriebs sind wie gebaut, die Steuerung plant, rechnet Moment in Strom um und überwacht
  das Band also mit dem gesunden Motor. `magnet_loss` multipliziert den Fluss, den die Strecke hat (`Drive::flux`, im Moment und in der
  Gegen-EMK), mit `1 - share`; von Hand hält eine senkrechte Achse bei einem Anteil von 0,2 dasselbe Moment mit dem 1 / 0,8 = 1,25-Fachen des
  Stroms (Test `a_motor_that_lost_flux_holds_the_same_torque_at_more_current`, 1,2504). `current_limit` skaliert die Momentengrenzen
  des Drehzahlreglers (`a_drive_that_derates_never_commands_more_than_what_is_left_of_its_limit`). `encoder_offset` kommt
  zur Lage hinzu, die der Geber liest: Die Achse ruht 0,2 rad / 5 x 0,02 m = 0,8 mm zu kurz (auf 2 %, Test
  `an_encoder_with_an_offset_leaves_the_carriage_short_by_the_offset_over_the_ratio`). Die Energiebilanz schließt mit einem
  Motor, der Fluss verloren hat.
- **Im Motor und in seinem Umrichter** (`motor_faults.rs`; e der elektrische Winkel p θ, null, wo die Gegenspannung der Phase a liegt). Ein kurzgeschlossener Anteil m der Windungen einer Phase ist eine eigene
  Wicklung: Gegenspannung m E, Widerstand m R, Induktivität m² L. Sie nimmt dem Läufer m E² / (R (1 + (ω m L / R)²)) und verheizt es in der Wicklung; die Phase gibt noch 1 − 2/3 m sin² e
  des Moments. Ein Transistor, der nicht einschaltet, nimmt 1 − sin² e von den Halbwellen einer Richtung. Zwei vertauschte Phasen drehen den Stromzeiger
  andersherum: Einem Servomotor bleibt −cos 2 e, ein gesteuerter Motor läuft gespiegelt. Drei Hallsensoren geben die Mitte jedes Sechstels einer Umdrehung, im Mittel 3 / π = 0,955 des Moments; klemmt
  einer, 2 / π = 0,637. Ein Fehler des Stromsensors der Phase a ist zu 2/3 ein Fehler längs der Phase a, auf der q-Achse das −sin e-Fache davon. Ein Läufer mit gebrochenem Stab hat
  längs einer mitdrehenden Achse mehr Widerstand: Bei kleinem Schlupf ist das Moment 1 − x / (1 + x) sin² des Schlupfwinkels, x der zusätzliche Widerstand. Nicht modelliert: die heiße Stelle
  in den kurzgeschlossenen Windungen, das Feld der dritten Oberwelle des Stabs, der magnetische Zug eines unwuchtigen Läufers.
- **Ein Kühlkörper ohne seinen Lüfter**: x' = (s (1 + a) (i / i_nenn)² − x) / (τ (1 + a)), x seine Erwärmung bezogen auf die, ab der der Antrieb zurücknimmt, a der zusätzliche Widerstand; die Stromgrenze
  ist 1 − (x − 1) / Band. Gerechnet wird das nur mit dem Fehler, ab einem kalten Kühlkörper zu seinem Beginn.
- **Das Netz ohne eine Phase** (`SupplyFaults::phase_lost`): Der Gleichrichter hält den Zwischenkreis auf abs(sin 2π f t) seiner Spitze; zwischen den Halbwellen speisen also nur die Kondensatoren
  die Antriebe, und die Spannung fällt mit C U dU = −P dt. Die Impedanz des Netzes ist nicht modelliert, wie beim gesunden Gleichrichter.
- **Referenzfahrt und Schalter** (`switches.rs`): Die Maschine referenziert beim Start und bei jedem Einschalten. Ein verrutschter Schalter verschiebt, was der Geber liest, solange die Antriebe ein sind;
  ein späterer Fehler zeigt sich bei der nächsten Referenzfahrt, wie an der Maschine. Nach einem Endschalter wird in jedem Schritt gesehen, an der Achse selbst und nicht an ihrem Messwert, und nur, solange sich die Achse
  nach außen bewegt.
- **Uhren, die auseinanderlaufen** (`sync_lost`, `clock_drift`): Der Sollwert des Antriebs ist x v T alt, x der Anteil eines Takts T, um den die Uhren auseinander sind, von 0 bis 1 und wieder von vorn.
- **Ein gerissener Riemen** (T-Portal `belt.1` bis `belt.3`, `cut`): Ab Schwere 0,5 sind die Kraft des Abschnitts und die auf sein
  Material 0, und seine Dehnungsenergie und sein Dämpfungsverlust fallen weg (nie `ea = 0`, durch das geteilt wird); die Masse des Riemens
  bewegt sich weiter wie zuvor. Mit einer Dehnung von T^2 L / (2 EA) ist die Energie, die er enthielt, die Zeile `fault` (ein Abschnitt bei 300 N, 1,9 m,
  EA 5e5 N: 0,171 J). Abschnitt 2 trägt die Z-Achse, die auf ihren Anschlag fällt, wenn er reißt. Mit ausgeschaltetem Schlaffgesetz hielten die anderen
  beiden Abschnitte sie durch Druck, ein Riss braucht also das Schlaffgesetz, wie ausgeliefert. Tests
  `a_carriage_whose_belt_is_torn_coasts_at_the_speed_it_had`, `tearing_the_belt_takes_its_strain_energy_out_of_the_machine`.
- **Ein abgescherter Antriebsstrang** (räumliches Delta `drive.<motor id>`, `shear`; elastisches Modell): Ab Schwere 0,5 überträgt das Getriebe
  kein Moment, weder auf den Arm noch zurück auf den Rotor: Der Arm ist unter der Schwerkraft, der Reibung seines Gelenks und seinen Anschlägen frei, und
  der Rotor beschleunigt mit T / J unter dem Moment des Motors (J seine eigene Trägheit plus die des Getriebes am Eingang; 2,6e-4 mit Bremse + 7e-5
  kg m2 am D3). Die in der Getriebefeder gespeicherte Energie verlässt die Maschine beim Bruch. Die Bremse des Motors hält den Rotor weiterhin.
  Test `a_sheared_drive_train_lets_the_rotor_run_free_and_the_arm_fall`. Die Modalanalyse (`arm_modes`) einer fehlerhaften Maschine
  zählt die Feder des abgescherten Getriebes noch mit.
- **Ein Armglied, verbogen, angerissen oder gebrochen** (Gelenkbaukasten, `link.<n>`; [`failures.rs`](../../crates/machine-joint-kit/src/arm/failures.rs)).
  *Verbogen*: Ein Knick in der Mitte des Glieds dreht und verschiebt alles dahinter, allein in der Strecke; der Flansch verfehlt um den Knick mal dem
  Hebel dahinter (SCARA, 0,02 rad: 0,02 (0,1625 + 0,275) = 8,75 mm am gestreckten Arm). *Angerissen*: Die Biegesteifigkeit des Glieds wird
  verringert, und die Nennspannung an seiner Wurzel, M D / (2 I) aus der simulierten Biegung, wird einmal je Schritt überwacht; über
  der Festigkeit durch √Schwere (die Spannungsintensität eines Risses wächst mit √ seiner Tiefe) bricht das Glied. Bei den mitgelieferten 80 MPa tut das
  keine normale Bewegung eines mitgelieferten Arms (seine Glieder tragen etwa 1 MPa): Setzen Sie das Gesetz niedriger, um es zu sehen. *Gebrochen*: Der äußere Teil des Glieds
  und jeder Körper dahinter wiegen ab da nichts, die Gelenke dahinter drehen leer, und ihre Energie geht in die Zeile `fault`.
- **Ein Delta, das eine Stange oder einen Arm verloren hat** (D3, D4, Lineardelta; [`loose.rs`](../../crates/sim-components/src/loose.rs)): Unversehrt stellen drei
  Antriebe und drei Parallelogramme die Plattform, waagerecht. Ab dem Bruch ist sie ein starrer Körper mit 13 Zuständen (Ort, Geschwindigkeit,
  Quaternion q, Winkelgeschwindigkeit ω), eine Scheibe mit der Nutzlast als Punkt in ihrer Mitte, an den übrigen Stangen aufgehängt. Eine Stange ist schlank und gleichmäßig (ein Sechstel ihrer Masse
  an jedem Ende, zwei Drittel in ihrer Mitte) und zieht längs ihrer Linie mit N = k (L − L₀) + c L'. Antriebe und Plattform ergeben ein System

  ```text
  M(s) (θ'', v', ω') = f,    M = Σ m Pᵀ P + diag(0, 0, R I Rᵀ),   f = Σ m Pᵀ (g − a₀) + Σ (P_oben − P_plattform)ᵀ N u − (0, 0, ω × R I Rᵀ ω)
  q' = (0, ω) q / 2
  ```

  mit P der Jacobi-Matrix eines Punkts und a₀ seiner Beschleunigung ohne die der Koordinaten. Die Gelenke sehen den Rest aufgelöst: die Massenmatrix
  ((M⁻¹)_θθ)⁻¹ und die Last, diese mal (M⁻¹ f)_θ. Die Dämpfer der Stangen stehen in der Verlustzeile `other`. Eine Plattform mit
  fünf Stangen hat eine Bewegung übrig, mit vieren zwei, und schwingt; nichts als die Dämpfer der Stangen und die Antriebe bremst sie. Nicht modelliert: die Reibung der Kugelgelenke und der
  Winkel, bei dem sie abspringen, und dass Stangen und Plattform einander, die Arme oder den Boden treffen.
- **Das Delta mit vier Armen und einer Stange weniger** (H4): Seine Platte kann sich auf sieben Arten bewegen (Ort, Schub, drei
  Drehungen) und hat sieben Stangen übrig. Ein unversehrtes Paar k lässt nur Drehungen rechtwinklig zu n_k = u_k × a_k zu; die n_k dreier
  Paare spannen alle Richtungen auf, die Platte kann sich also nicht drehen und läuft weiter wie zuvor, um die Masse der Stange leichter.
  Der Rang ist im ganzen Arbeitsbereich 7 (jede Stange, r bis 0,65 m), aber der Halt ist schwächer: Der kleinste Singulärwert (Drehungen mal den
  70 mm der Platte) fällt in der Mitte von 0,40 auf 0,22 und am Rand von 0,21 auf 0,04. Die Stangen des Modells sind starr; solche mit 5 MN/m ließen die Platte
  in der Mitte um 0,3 mrad je N m und am Rand um 3,4 mrad je N m kippen, was nicht simuliert wird.
- **Was abbricht** ([`fallen.rs`](../../crates/sim-components/src/fallen.rs)), fällt als starrer Körper mit der Geschwindigkeit und dem Drall, die es
  hatte, und trifft den Boden (das Tiefste, was Plattform und Nutzlast der Maschine erreichen; dort zeichnet ihn auch die 3D-Ansicht), die Hindernisse der
  Konfiguration und die Teile der Maschine. Ein Kontakt nimmt die Geschwindigkeit aufeinander zu sofort weg (kein Rückprall) und reibt mit
  Coulombscher Reibung, Beiwert 0,4 (`[estimate]`: trockener Stahl auf einem Boden oder auf Aluminium), als Stöße an den Punkten, die sich berühren; ein Stab,
  der auf einem Ende aufkommt, kippt also um und bleibt liegen. Es ruht, sobald es 0,15 s lang still war (`[estimate]`). Die Maschine spürt das Teil nicht: Der
  Gegenstoß auf sie fehlt, und keine Prüfung von Abstand oder Eigenkollision zählt es. Es steht in Momentaufnahmen und in der Szene (Teil `fallen`).
  Eine Plattform, die sich gelöst hat, zählt in der Prüfung auf Eigenkollision als die gekippte Platte mit Nutzlast, die sie ist.
- **Die verschobene Seilrolle und die falsch bewickelte Trommel eines Seilroboters** (`cable.<n>`/`anchor_shift`, `spooling`): Die verschobene Seilrolle ist Geometrie allein der
  Strecke. Eine Trommel mit dem Seil auf seinen eigenen Windungen gibt beim l der Trommel l + δ (l − l_start) ab, und das Seil zieht sie mit dem
  (1 + δ)-Fachen seiner Kraft, die Leistung ist also auf beiden Seiten dieselbe. Bei gehaltenen Trommeln geht die Plattform dorthin, wo die Federn EA / l wieder
  im Gleichgewicht sind.
- **Eine schiefe Maschine, ein warmes Gestell, ein Boden, der schwingt** (`base`/`not_level`, `frame`/`warmed`, `floor`/`vibrates`; [`base.rs`](../../crates/sim-components/src/base.rs)): Steht das Gestell um θ um x und y schief, wirkt das Gewicht mit
  w = g × θ längs des Gestells auf alles, was sich bewegt: v'' = v₀'' + M⁻¹ Aᵀ w, A der Impuls der Maschine je Koordinatengeschwindigkeit; seine Energie steht mit der des Gewichts in der Bilanz. Ein warmes Gestell trägt das Werkzeug
  um α ΔT mal seinem Platz am Gestell davon, im Raum und nicht an den Antrieben. Ein Boden bewegt die Füße der Federn unter dem Fundament: K u + C u' auf das Fundament, u = v / (2π f) sin 2π f t.
- **Anschläge und Schläuche** (`stop`, `hose`): Federn zwischen einer Achse und dem Gestell auf der eigenen Koordinate der Achse, in jeder Stufe ausgewertet. Ein nach innen gerückter Anschlag ist ein zweiter mit der
  Steifigkeit der Konfiguration; der Schlauch eines Arms ist eine Feder nach beiden Seiten seines Platzes, ein hängen gebliebener nur jenseits davon.
- **Ausgeschlagene Gelenke eines Arms** (`link.<n>`, `joint`, `bar.<n>`): In verschlissenen Lagern kippt das Glied quer zur Gelenkachse auf die Seite, auf die es die Gewichte dahinter drücken, und fällt hinüber, wo sich deren Moment
  umkehrt; der Flansch folgt. Das Kippen misst etwa 1e-3 rad und bewegt kein Gewicht, das zählt. Lose Schrauben geben ihr Spiel zu dem des Getriebes und zum Kippen. Ein Glied, das nachgibt, knickt in seiner Mitte mit
  (|M| − M_y) / d, solange sein Gelenk mehr als M_y = Gesetz / Schwere überträgt; der Knick bleibt, und d (Geschwindigkeit)² ist als Verlust gebucht. Eine lose Stange lässt den Unterarm frei wippen, um je ein halbes Spiel ihrer zwei Bolzen durch ihren Hebel c, bevor ihre Feder hält.
- **Eine Stange eines Deltas, die da ist, aber nicht wie gebaut** (`rod.<n>`; [`loose.rs`](../../crates/sim-components/src/loose.rs), [`lengths.rs`](../../crates/sim-components/src/lengths.rs)): An den Deltas, deren Plattform sich lösen kann, hängt sie
  von Anfang an als freier Körper an sechs Stangen, wie bei der gebrochenen Stange. Ein Bogen b (eine halbe Sinuswelle über die Länge L) bringt die Enden um (π b)² / (4 L) näher und gibt je Newton um b² L / (2 E I) mehr nach. Eine festsitzende Kugel hält
  das Drehen der Plattform gegen die Stange mit dem Moment M, auch als Kräftepaar M / L an den Enden der Stange. Eine verschlissene Kugel bewegt sich in ihrer Pfanne ringsum um das Spiel; eine Pfanne an schwachen Federn hebt sich über deren Zug ab und ist nach ihrer Tiefe
  herunter; eine gelöste ist es gleich. Die Stange ist dann ein eigener Körper mit ihren zwei Enden als Koordinaten (12 Zustände) und hängt am Arm, wenn die Kugel heraus ist. Am D2 und am H4, deren Plattform die anderen Stangen gerade halten, verschiebt eine falsche Länge die Mitte
  des Paars um die Hälfte. Ein zu langer Oberarm ist Geometrie allein der Strecke. Nicht modelliert: der Winkel, bei dem eine Kugel herausspringt, und Stangen, die einander oder die Arme berühren.
- **Die Seile eines Seilroboters** (`cable.<n>`; [`faults.rs`](../../crates/machine-cable-robot/src/faults.rs)): Zu viel abgewickeltes Seil und Kriechen verlängern seine freie Länge; ausgefranst hat es weniger Litzen (E A) und reißt endgültig über dem Rest seiner Bruchlast. Ein Seil neben seiner Rolle
  läuft gerade von der Trommel weg. Ein hängen gebliebenes hängt auf halbem Weg seines damaligen Laufs fest: Das Stück dahinter zieht von dort mit seinem E A durch seine eigene Länge, das Stück der Trommel folgt der Plattform nicht mehr, und wo die beiden Zugkräfte weiter auseinanderliegen, als die Stelle hält,
  rutscht das Seil hindurch.
- **Räder, Brückenträger und Haken eines Krans** (`wheel.<Achse>`, `crossbeam`, `hook`): Ein Rad auf Fett ist eine Verbindung, die bei einem Anteil des Spitzenmoments rutscht (oben); nur auf einer Seite, mit `bridge_skew`, stellt sich die Brücke schief, um den Unterschied der Zugkräfte beider
  Seiten mal der halben Spurweite durch die Steifigkeit gegen das Schiefstellen. Ein hängen gebliebener Haken hängt an einer Feder an seinem damaligen Platz.
- **Hülsen, Bremsen und Tänzer eines Wicklers** (`roll.<id>`/`core_slip`, `brake.<id>`, `dancer`): Die Welle der Rolle hat einen eigenen Winkel und eine eigene Drehzahl; eine steife Drehfeder verbindet sie mit der Rolle und rutscht bei dem Moment, das ihre Reibung hält. Der Tänzer ohne Luft behält sein Gewicht.
- **Verschlissene Bolzen und Kurven** (`rod`, `toggle`, `cam`; [`pin.rs`](../../crates/machine-crank-cam/src/pin.rs)): Der Schieber hat eine eigene Koordinate g jenseits des Platzes, den ihm die Glieder geben, F(g) = 0, solange |g| < c / 2, und darüber eine steife Feder mit Dämpfer; der Antrieb spürt F x'. Das Spiel liegt längs der
  Führung des Schiebers. Eine verschlissene Kurve hebt um h (1 − w / h_max).
- **Was ein Greifer nicht mehr hält** (`gripper`, `payload`; [`letting_go.rs`](../../crates/sim-components/src/letting_go.rs)): Ein Leck Q_l (beim Endvakuum p_v) gegen den Volumenstrom Q des Erzeugers lässt p_v / (1 + Q_l / Q) übrig, erreicht mit V p_v / (Q + Q_l). Backen halten 2 μ N quer
  und N längs x. Was das Teil verlangt, ist das, was `gripper-hold` ausrechnet; darüber ist es bis zum nächsten Greifen verloren. Ein Teil, das auf seinem Werkzeug steht, rutscht, wo das Werkzeug mehr als μ (g + a_z) verlangt: Die Maschine trägt dann keine Nutzlast, sondern deren Gewicht und Reibung,
  das Teil folgt mit der Beschleunigung der Reibung, und jenseits von `part_lost_at_m` ist es herunter. Die Energie der Teile bei diesen Wechseln ist die Zeile `fault`. Mit `effects.gripper_dynamics` wirken die Fehler des Greifers stattdessen in dessen Modell (Leck, Endvakuum, Reibung, Antrieb der Backen), und dieses sagt, was rutscht und was verloren geht; ein Teil, das hängen bleibt, bleibt auf der Nachgiebigkeit des Greifers.

## Aufnehmen vom Förderband

Quelle: [`conveyor.rs`](../../crates/sim-components/src/conveyor.rs), der Förderbandzyklus in [`control.rs`](../../crates/sim-components/src/control.rs). Mit einer Tabelle [`[conveyor]`](../config-reference.md#conveyor) nimmt der Zyklus Teile von einem laufenden Band auf, ein Durchgang je Teil, an jeder Maschine, deren Werkzeugachsen kartesische Positionen sind; er kennt die Maschine allein über ihre Werkzeuglage, ihre Achsgrenzen und ihren Bereich.

- **Das Band und seine Teile**: Das Band ist ab dem Start S(t) = v t gelaufen, oder v t² / (2 t_r) während einer Rampe von t_r (danach v (t − t_r / 2)); Teil k geht zu seiner Ankunftszeit am Ursprung vorbei und ist von dort S(t) − S(Ankunft) längs des Bands, seine Greiflage der Ursprung plus dies mal der Richtung des Bands.
- **Eine Bewegung eines Durchgangs** ist eine Überlagerung: eine ruckbegrenzte gerade Bewegung (`profile::Move`, wie die eines Zyklusabschnitts) von dort, wo die Phase beginnt, zu einem Punkt Q, plus ein Bandglied, dessen Geschwindigkeit von der Anfangsgeschwindigkeit va zur Endgeschwindigkeit vb als va + (vb − va) h(u) übergeht, h(u) = 3u² − 2u³, u = t / T. Der Übergang hat an keinem Ende eine Beschleunigung, die Phasen schließen also ohne Sprung der Beschleunigung aneinander an; er legt T (va + vb) / 2 zurück. Ein Ziel, das jetzt bei P ist und sich mit vb bewegt, wird bei T mit seiner Geschwindigkeit getroffen, wo Q = P + T (vb − va) / 2 ist.
- **Das Treffen**: Die Bewegung wird mit den Grenzen jeder Achse abzüglich dessen geplant, was das Bandglied nimmt: max(|va|, |vb|) der Geschwindigkeit, 1,5 |vb − va| / T der Beschleunigung (die Spitze des Übergangs, bei u = 1/2) und 6 |vb − va| / T² des Rucks (an seinen Enden). Da diese und Q von T abhängen, ist T die kürzeste Zeit, in der die Bewegung nach Q in T passt, durch Bisektion gefunden (60 Halbierungen aus einer durch Verdoppeln gefundenen Einschließung); bei va = vb sofort, die eigene Zeit der Bewegung. Bei einer trapezförmigen Bewegung mit Konstantfahrt ist es die Wurzel von a α T² − (α c + a β + v′) T + β c = 0 (α = 1 − v / (2 v′), β = D / v′, c = 1,5 v, v′ = v_max − v), was der Test prüft. Die Summe aus Bewegung und Bandglied hält die Achsgrenzen ein; da die Rücklagen über die ganze Bewegung gelten, darf sie weniger als diese nutzen: Ein schnelleres Band macht die Bewegungen sanfter und länger und muss das effektive Moment also nicht erhöhen (die Validierung hat einen Rückgang um 11 %).
- **Ein Durchgang**, aus der Ruhe über der Ablage (oder der Startlage): bis über das Teil (va = 0, vb = die Geschwindigkeit des Bands), hinunter darauf, das Greifen (`grip_s`) und hinauf (alles mit der Geschwindigkeit des Bands, die Bewegung nur längs des Hubs), bis über die Ablage (vb = deren Geschwindigkeit), hinunter, das Loslassen (`release_s`), hinauf und von einer bewegten Ablage in die Ruhe über ihr. Die Nutzlast wird am Ende des Greifens angehängt und am Ende des Loslassens abgegeben.
- **Während der Rampe des Bands** wird das Teil schneller: Das Treffen begegnet ihm, wo es bei T ist, P(T), mit seiner dortigen Geschwindigkeit vb(T), durch Q = P(T) − T (va + vb(T)) / 2 (dieselbe Bisektion), und das Greifen folgt der eigenen Bewegung S(t) des Bands. Die Beschleunigung des Sollwerts springt um die des Bands, v / t_r, wo das Greifen beginnt und endet.
- **Mit Input Shaping** läuft der geformte Sollwert eines Plans mit der Geschwindigkeit des Bands diesem um das Mittel der Verzögerungen des Shapers nach, Σ A_i t_i, und ist erst auf dem Plan, wenn der ganze Shaper (seine letzte Verzögerung) vorüber ist. Der Durchgang wird also auf jeder Achse für das um dieses Mittel vorauslaufende Teil geplant, und Greifen und Loslassen dauern ihre Zeit plus die Spanne des Shapers; das Greifen, wie Greifer und Schleppfehler es zählen, beginnt, sobald der geformte Sollwert auf dem Teil ist, und dauert `grip_s`. Ohne dies geplant lief das Werkzeug einem Teil auf einem Band mit v über das ganze Greifen um v Σ A_i t_i nach (10 mm bei einem ZVD mit 25 Hz und 0,5 m/s).
- **Warten und Verfehlen**: Durchgänge beginnen auch, während das Band anläuft. Genommen wird das erste Teil, für das noch nicht geplant ist; wo das Greifen vor dem Fenster begänne, beginnt der Durchgang später, zu der durch Bisektion gefundenen Zeit, bei der es am Anfang des Fensters beginnt; an einem stehenden Band nicht, bevor das Teil angekommen ist. Wo das Greifen hinter dem Fenster endete oder eine Lage des Durchgangs (alle 5 ms) den Bereich der Maschine verlässt, ist das Teil verfehlt, und das nächste wird genommen. Nach tausend Fehlschlägen hintereinander endet der Zyklus, und die Analyse sagt, dass kein Teil aufgenommen werden kann (`error-conveyor-unreachable`).
- **Ergebnisse** (`CycleLoad::conveyor`): Der gemessene Durchlauf ist eine Aufnahme, die Aufnahmen je Minute sind also 60 / seine Zeit; eine Maschine, die schneller ist als die Teile, wartet, und ihre Durchgänge kommen im Abstand einer Teilung. Der Schleppfehler ist das Meiste, das die gemessene Lage des Werkzeugs, längs des Bands genommen, während des Greifens von der des Teils entfernt war. Die verfehlten Teile je Minute sind die, die das Band über die Aufnahmen je Minute hinaus bringt, oder die im gemessenen Durchlauf verfehlten, je nachdem, was mehr ist: Ein Durchlauf kann Fehlschläge nicht sehen, die in Schüben kommen. Der Durchlauf dauert eine ganze Zahl von Schritten, ein Band, das seine Teile mit der eigenen Rate des Durchlaufs bringt, unterscheidet sich von ihm also nur durch die Rundung; ein Überschuss zählt, wie er ist, wo er mehr ist, als ein Schritt die Rate des Durchlaufs verschiebt, 60 · dt / T² je Minute (`analysis::missed_per_minute`; 1,5e-4 bei einem Durchlauf von 5 s mit 62,5 µs). Die Prüfurteile sind `pick-tracking` (gegen `conveyor.tracking_tolerance_m`) und `parts-missed` (gegen 0).
- **Wo die Teile kommen und liegen** ([`parts.rs`](../../crates/sim-components/src/parts.rs), `[conveyor.source]`): Mit `"random"` sind die Lücken g + (m − g) E, g die kleinste Lücke, m das Mittel und E = −ln(1 − U) exponentiell verteilt: ein Poisson-Strom, wo g = 0. Jede Ziehung U(seed, channel, n) ist SplitMix64 aus dem Startwert, dem, was gezogen wird, und der Nummer des Teils, ein Teil ist also dasselbe, wer auch zuerst fragt; der Logarithmus wird hier allein aus +, ×, ÷ berechnet, so dass jede Plattform dieselben Bits gibt. Ein Teil liegt gleichverteilt innerhalb von ± `spread` um die Greiflage; das Werkzeug fährt dorthin, wo die Kamera es sieht, gleichverteilt innerhalb von ± `camera_error` davon.
- **Mehrere Maschinen an einem Band** ([`line.rs`](../../crates/sim-components/src/line.rs), [`board.rs`](../../crates/sim-components/src/board.rs)): Eine Liste sagt, wem welches Teil gehört. Jede Maschine plant ihren nächsten Durchgang wie oben, wenn sie frei ist, und fragt die Liste nach einem Teil: Mit `first` lässt sie ein Teil in Ruhe, solange eine Maschine vor ihr am Band es noch nehmen könnte, mit `share` gehört Teil k der Maschine k mod n und geht an die dahinter, wenn diese es aufgibt, mit `nearest` überlässt sie es einer Maschine, deren Greifen früher begänne. Ein Teil ist verloren, sobald es jedes Fenster verlassen hat. Der schnelle Weg geht mit diesem Planer und nichts sonst vom Ende eines Durchgangs zum nächsten; die vollständige Simulation lässt die Steuerungen der Maschinen in Schritten von 1 ms mit derselben Liste laufen, beide nehmen also dieselben Teile, und die Durchgänge unterscheiden sich darin, wann eine Steuerung nachsieht (ihr Profiltakt).
- **Puffer und Ausfälle**: Eine Maschine darf aus einem Puffer nehmen oder in einen ablegen. Vor einem Durchgang wartet sie auf ein Teil (leergelaufen) und auf einen freien Platz (blockiert); der Platz ist ab da reserviert, und das Teil ist im Puffer, sobald es losgelassen ist. Die Zeit zwischen zwei Ausfällen (Mittel `mtbf_s`, nur Laufzeit) und jede Reparatur (Mittel `mttr_s`) werden exponentiell gezogen; ein laufender Durchgang wird zuerst beendet. Von der Zeit einer Maschine ergeben die Anteile beschäftigt, ausgefallen, blockiert und leergelaufen 1; ihre Verfügbarkeit ist Laufzeit durch Laufzeit und Reparatur, ihre OEE der kürzeste Durchgang mal die Aufnahmen durch die Zeit, da jedes Teil als gut zählt. Der Verlust von Läufen, die nichts verlieren, wird durch die Dreierregel begrenzt, −ln(0,05) Klumpen durch die gekommenen Teile, wobei ein Klumpen ist, was zugleich auf den Bändern liegt und während einer mittleren Reparatur kommt. Die Auslegung sieht nach 3, 6, 12, 24 und 48 Läufen nach, jedes Mal mit einem Intervall von 99 %, damit mehrmaliges Nachsehen sie nicht leichtfertig macht, und hört auf, sobald das Intervall auf einer Seite von `max_loss` liegt; sonst wird die Linie als unentschieden angegeben.
- **Eine gemeinsame Zone** wird mit dem Durchgang gebucht: aus den Abtastungen des Plans (10 ms), bei denen ein Teil der Maschine in der Zone ist, 20 ms davor bis 30 ms danach; ein Durchgang, dessen Aufenthalt den eines anderen träfe, beginnt später. Die vollständige Simulation misst alle 5 ms den Abstand zwischen den Teilen je zweier Maschinen.
- **Das Vertrauensintervall** ist Students t über die Läufe, jeder mit eigenem Startwert; innerhalb eines Laufs sind die Aufnahmen nicht unabhängig, über einen Lauf allein wird also nichts gesagt.
- **Hindernisse**: `check_cycle` plant die Durchgänge für Teile im Umfang von zwei Teilungen ab der Startlage zur Zeit 0 (ohne Input Shaping) und prüft sie alle 5 ms mit der Nutzlast, wie jeder sie trägt; die laufende Prüfung (siehe oben) beurteilt den Lauf, und `collision` fällt durch, wo ein Durchgang zu nahe kommt.
- **Der Optimierer** lässt `[[cycle.segment]]` mit einem Förderband in Ruhe (es läuft nicht): Er probiert weder Hübe noch Zwischenpunkte, nur die Grenzen und Schalter.
- **Die Szene** zeichnet das Band als Streifen unter den Greiflagen (300 mm breit), alle 100 mm eine mitlaufende Leiste und jedes Teil darauf, das nicht im Greifer ist, als Würfel von 50 mm.

Vereinfachungen (im Code nicht gekennzeichnet): der Sprung der Beschleunigung an den Enden des Greifens während der Rampe des Bands; der Vorlauf des Shapers ist die mittlere Verzögerung in der Lage, aus der der Durchgang beginnt (ein der Lage folgender Shaper kann am Teil abweichen); die reservierten Grenzen sind vorsichtig (die Bewegungen sind langsamer, als sie ein Planer machte, der die Grenzen längs der Bewegung aufteilt); das zweite Band trägt in der Szene keine Teile, und sein Platz ist, wo immer die Ablagelage ist, wenn das Werkzeug dorthin aufbricht.

## Weitere Analysen

| Analyse | Definition |
| --- | --- |
| Fehlerbänder | Der Zyklus läuft mit der Konfiguration, wie sie ist, und mit jedem Parameter aus `[bounds]` bei seinem unteren und seinem oberen Wert, einer nach dem anderen. Eine Grenze eines Werts, den nur ein ausgeschalteter Effekt benutzt (`[thermal]` ohne `effects.part_heating` oder `thermal_feedback`, `[thermal_feedback]` ohne `effects.thermal_feedback`, `belt.tooth_jump_factor` ohne `effects.belt_tooth_jump`, `ratings.line_module_efficiency` ohne `effects.regenerative_supply`) oder den kein Zyklus benutzt (`ratings.dc_link_discharge_time_constant_s`, das nur bei gesperrten Antrieben wirkt), bekommt hier und in der Empfindlichkeit keine Läufe. Ein Band ist die Hüllkurve des Werts des Prüfurteils über alle Läufe; der ungünstigste Fall besteht nur, wenn jeder Lauf besteht. Die Läufe teilen sich die Prozessorkerne |
| Stichproben der Fehlerbänder | `--bands --samples N`: N Läufe mit jedem Parameter aus `[bounds]` zugleich zwischen seinen Grenzen, als Latin Hypercube: Der Bereich jedes Parameters wird in N gleiche Teile geschnitten, jeder Teil wird in genau einem Lauf an einer zufälligen Stelle darin benutzt, und jeder Parameter hat seine Teile in einer eigenen zufälligen Reihenfolge. Zufallszahlen aus dem eigenen Generator des Simulators und einem Startwert, ein Aufruf wiederholt sich also. Gemeldet werden je Prüfung: die Hüllkurve, der ungünstigste Fall und der Anteil der Läufe (die Konfiguration, wie sie ist, darunter), die bestehen; ein Lauf, in dem eine Prüfung nicht vorkommt, hat sie bestanden. Es findet, was zwei oder mehr Werte zusammen bewirken; es legt keinen Wert genau auf eine Grenze, und N Läufe finden nicht die ungünstigste der 2ⁿ Ecken |
| Ungünstigste Ecke | `--bands --worst` (`analysis::verdict_worst`): je Prüfurteil eine Suche unter den 2ⁿ Ecken. (1) Die Läufe oben mit einem Wert nach dem anderen. (2) Die Ecke, in der jeder Parameter an der Grenze steht, die dieses Prüfurteil allein verschlechterte (an seiner oberen, wo er es gar nicht bewegte); bei einem Prüfurteil, das in jedem Parameter monoton ist und dessen Wirkungen nicht voneinander abhängen, ist das die ungünstigste Ecke. (3) Bis zu `WORST_PASSES` = 3 Durchgänge: Jeder Parameter, der das Prüfurteil allein bewegte, wird auf seine andere Grenze umgelegt, einer nach dem anderen; die verschlechternden Umlegungen werden zusammengenommen, und die ungünstigere aus dieser Ecke und der besten einzelnen Umlegung wird zur Ecke, wenn sie ungünstiger ist als zuvor; ein Durchgang, der nichts Ungünstigeres findet, beendet es. „Ungünstiger“ ist der Abstand, Wert − Grenze (Grenze − Wert bei `belt-least-tension` und den Lebensdauern, `AT_LEAST`), nicht der Wert, weil auch einige Grenzen selbst Schranken haben (Kapazität und Schwelle des Zwischenkreises). `dc-link-energy` ist die Ausnahme: Es fällt nur durch, wo der Bremswiderstand nötig ist und keine Bemessung hat, und mit einem Widerstand füllt sich der Zwischenkreis in jeder Ecke, die stark bremst, bis zu seinem Raum (Abstand überall 0), es wird also nach der Energie in den Kondensatoren geordnet, ein durchfallender Lauf über jedem bestehenden. Eine Ecke läuft einmal für alle Prüfurteile, die auf ihr landen; gemeldet wird je Prüfurteil der ungünstigste Wert aller Läufe, einschließlich derer mit einem Wert nach dem anderen und der Konfiguration, wie sie ist (der ungünstigste ist also nie besser als die Bänder), mit seinem Wert, der Grenze, dem Ergebnis und wo die Parameter standen (ein wie konfiguriert gelassener steht an keiner Grenze). Aufwand: 2n + 1 Läufe, dazu je Durchgang bis zur Zahl der Parameter je Prüfurteil; an der EXCT-30 (24 Prüfungen) 3101 Zyklen auf der Befehlszeile am 21. November 2026, an der Einzelachse (14) etwa 300 in 3,5 s. Eine Suche, kein Beweis: Ein ungünstigster Fall, den keine Kette einzelner Umlegungen aus der Vorzeichenecke erreicht, oder einer innerhalb der Grenzen (eine Resonanz, die eine Steifigkeit dazwischen trifft) kann verfehlt werden |
| Empfindlichkeit | Dieselben Läufe, gemeldet als relative Änderungen von Spitzenmoment und effektivem Moment (je des Motors, den sie am meisten ändert) und der Zykluszeit. Geordnet nach der größten dieser sechs Änderungen |
| Optimierer | Beginnt mit der Konfiguration. Kandidaten: Überschleifen umschalten, Input Shaping ausschalten, wo es ein ist, Geschwindigkeit, Beschleunigung oder Ruck aller Achsen um 1,5 oder 1,2 erhöhen. Ein Kandidat ohne Input Shaping, der an `settling` und sonst nichts scheitert, läuft noch einmal mit dem Shaper, und mit dem der Lage folgenden Shaper, wo die Maschine eine Resonanz meldet; einer mit dem Shaper, der weiterhin allein an `settling` scheitert, mit einem zweiten Shaper bei `profile.shaper2_frequency_hz`, oder, wo dieses 0 ist, bei der zweiten Eigenform der Maschine, auf die ein Shaper wirkt, in der Startlage (`Machine::sway_modes`; das obere Pendeln des Krans mit der Unterflasche, 2,55 Hz), oder mit einem allein bei der Resonanz, die die Maschine dort meldet, wenn diese mehr als 10 % neben `shaper_frequency_hz` liegt (`analysis::second_shaper_frequency`; der Kran ohne Unterflasche: keiner, sein einziges Pendeln gehört dem ersten Shaper). Wo ein zweiter Shaper ein ist, ist auch sein Ausschalten ein Kandidat. Genommen wird der erste davon, der um mehr als 0,1 ms kürzer ist, keine Motorgrenze verletzt und jedes Prüfurteil besteht; wiederholt, bis es keiner mehr ist. **Geometrie** (`analysis::lifts`): Heben, Querfahren und Senken sind drei Abschnitte hintereinander, von denen der erste nur längs der letzten Achse fährt, weg vom Anfang (dem Ziel davor) wie vom Ende der drei, der zweite nur längs der anderen Achsen in dieser Höhe, der dritte nur längs der letzten Achse; die ersten beiden verweilen weder, noch ändern sie die Nutzlast. Seine niedrigste Höhe ist das weiter entfernte der beiden Enden plus `profile.min_clearance_m`. Kandidaten, vor allen anderen: jeder Hub auf seiner niedrigsten Höhe, dann jeder für sich auf seiner niedrigsten und auf halbem Weg dorthin. Nach allen anderen: ein durch einen Zwischenpunkt verrundeter Hub (`control::via_pieces`: eine Gerade vom Anfang senkrecht hinauf zur Hubhöhe, ein Spline durch den Zwischenpunkt zum Punkt senkrecht über dem Ende, eine Gerade hinunter; von `path::plan` innerhalb der Achsgrenzen zeitlich geplant, mit den Übergangskurven aus `profile.path_tolerance_m`), der Zwischenpunkt in der Mitte und 1/2, 1/4, 1/8 der Breite über der Hubhöhe; ein um 1/8 oder 1/32 der Breite längs jeder Achse verschobener Zwischenpunkt; das Verrunden weggelassen. Ein Kandidat mit Zwischenpunkt, dessen geplante Lagen zwischen den beiden Enden (längs der anderen Achsen) den Enden näher kommen als die niedrigste Höhe abzüglich der Bahntoleranz, wird nicht gefahren. Der neue Zyklus wird als Ganzes (`changes`, Eintrag `cycle.segment`, durch `set_text` angewendet) und je Hub gemeldet (`Optimised::lifts`). Am Standard-T-Portal mit einem Abstand von 0,1 m gehen die Hübe auf 0,15 m und der Zyklus mit den anderen Schritten von 6,08 s auf 2,228 s (robust 2,344 s; `sim-cli optimise t-gantry --set profile.min_clearance_m=0.1 [--nominal]`, 17. November 2026 und am 21. November wiederholt; vorher 3,36 und 3,44 s); ein verrundeter Hub gewann dort nie (300 Läufe, mit und ohne eine Bahntoleranz von 2 mm): Die Krümmung des Bogens und seine geringere Geschwindigkeit kosten mehr als die zwei Halte, die er spart. **Hindernisse** (`over_obstacles`): Wo die Konfiguration Hindernisse hat, ist die niedrigste Höhe eines Hubs die niedrigste, bei der seine Querfahrt, in dieser Höhe gerade verfolgt und die Maschine alle Millimeter in Ruhe (wie `check_path`), mit den Kollisionskörpern den Abstand zu ihnen hält; ab der Höhe oben wird sie um das verschoben, was dem Abstand fehlt (oder zu viel ist, nie unter die Höhe oben), bis er auf 1 nm stimmt, höchstens 40-mal innerhalb des Achsbereichs (keine gefunden: Der Hub wird nicht gesenkt). Die Körper bewegen sich mit der letzten Achse eins zu eins, ein Quader quer zur Querfahrt ist also in einem Schritt überwunden: Hub = Oberkante des Quaders + Abstand + wie weit der tiefste Körper unter das Werkzeug reicht. Der Lauf schwankt ein wenig (0,05 mm am T-Portal), ein Kandidat, der allein an `collision` um weniger als 1 mm scheitert, läuft also noch einmal, höchstens zweimal, wobei die von den Hindernissen angehobenen Hübe um das Fehlende und 1 µm höher sind. Ein von einem Hindernis angehobener Hub wird auch durch einen Zwischenpunkt über der nächsten Lage des Hindernisses verrundet probiert, in dieser Höhe und 1/8 der Breite darüber, seine Enden in der Höhe über Aufnahme und Ablage; die geplante Bahn jedes Kandidaten mit Zwischenpunkt wird vor dem Lauf gegen die Hindernisse geprüft (Abstand gehalten). **Profil** (`profile`, `lift_profiles`): je Hindernis `over_obstacles` mit ihm allein; die, die die Höhe anheben, sind im Weg, mit dem Stück der Querfahrt (jeder mm, in der niedrigsten Höhe, in Ruhe), das ihnen näher als der Abstand ist; überlappende Stücke in der größeren Höhe zusammengefasst; bei zweien oder mehr zwei Zwischenpunkte je Stück in dessen Höhe, an dessen Enden. Die Enden der Bahn in der Höhe über Aufnahme und Ablage. Der geplante Spline wird geprüft wie jeder Kandidat mit Zwischenpunkt, und wo ihm Abstand fehlt, werden alle Punkte um das Fehlende und 1 µm angehoben, höchstens dreimal; ein Profil, dem er weiterhin fehlt, wird verworfen. Es ist ein Kandidat neben dem Zwischenpunkt über der nächsten Lage; ein Profil wird nicht verschoben, nur behalten oder verworfen. **Robust** (`OptimiseOptions::robust`; `sim-cli optimise` ohne `--nominal`, die App mit angehakten „Fehlerbändern“): Die schnellste gefundene Einstellung wird mit den Fehlerbändern beurteilt (eine Grenze nach der anderen, 2n + 1 Läufe); wo sie dort an einer Prüfung scheitert, die der Zyklus wie konfiguriert dort besteht, werden die angenommenen Schritte der Suche von der schnellsten abwärts beurteilt, je 2n + 1 Läufe, bis einer besteht; der Zyklus wie konfiguriert besteht nach Definition. Ein Schritt, der in den Bändern allein an `collision` scheitert, um weniger als 1 mm, wird noch einmal beurteilt (ein Lauf und seine Bänder), wobei die von den Hindernissen angehobenen Hübe um das in den Bändern Fehlende und 1 µm höher sind. Prüfungen, an denen der konfigurierte Zyklus in seinen Bändern schon scheitert, werden gemeldet (`Robust::excused`) und nicht beurteilt. EXCT-30 (21. November 2026): Die 1,390 s der Suche scheitern in den Bändern an `belt-least-tension` und `settling`; vier Schritte zurück bestehen 1,756 s; 6 × 139 = 834 Bandläufe, nichts entschuldigt. Standard-T-Portal: 3,244 s scheitern an `settling`, einen Schritt zurück bestehen 3,248 s; 3 × 63 = 189. **Ungünstigste Ecke** (`OptimiseOptions::worst`; `sim-cli optimise --worst`, die App mit angehakter „ungünstigster Ecke“): dasselbe, mit `verdict_worst` statt der Bänder beurteilt. Die Suche hört nach dem ersten Schwung von Läufen auf (die 2n + 1 Läufe allein, die Ecken, die einzelnen Umlegungen eines Durchgangs, seine zusammengenommenen), in dem eine beurteilte Prüfung durchfällt; sie beginnt je Prüfurteil mit der Vorzeichenecke und mit der ungünstigsten Ecke des zuvor beurteilten Schritts (deren wie konfiguriert gelassene Parameter an der Grenze der Vorzeichenecke), der ungünstigeren der beiden. Die schnellste wird zuerst beurteilt, mit Halt bei jedem Durchfallen; wo sie durchfällt, wird der konfigurierte Zyklus ganz nach den entschuldigten Prüfungen durchsucht, die schnellste an den übrigen noch einmal beurteilt, wo sie nur an entschuldigten Prüfungen oder `collision` scheiterte, dann die angenommenen Schritte von der schnellsten abwärts, bis einer besteht (Schritt 0 besteht nach Definition): Bestehen und Durchfallen müssen nicht den Schritten folgen, keiner über dem Ergebnis wird also ausgelassen (`fastest_passing`; bis zum 17. November eine Bisektion, die unterhalb eines schnelleren bestehenden Schritts enden konnte). EXCT-30 (17. November 2026, von der schnellsten abwärts): Die schnellste (1,390 s) scheitert in der Ecke an `belt-least-tension` und `settling` und ebenso jeder der acht Schritte, `pulley-bearing-life` entschuldigt; das Ergebnis sind die konfigurierten 2,048 s, 5444 Eckenläufe, 63 min auf 4 Threads (21. November 2026: dasselbe Ergebnis, 5371 Eckenläufe) (die Bisektion beurteilte drei von sieben Schritten, 3001 Läufe). Standard-T-Portal (26. November 2026): Die 3,244 s der Suche scheitern in der Ecke; vier Schritte zurück bestehen 3,382 s (Geschwindigkeit × 1,8, Beschleunigung und Ruck × 1,5, Überschleifen ein), das Einschwingen am knappsten bei 0,0968 von 0,1 mm; 3769 Eckenläufe. Wegen dieser Zeit nicht die Vorgabe. **Front** (`OptimiseOptions::pareto`): jede gefahrene Einstellung, die jedes Prüfurteil besteht, und vom Ergebnis aus dessen Beschleunigung und Ruck sowie alle drei Grenzen mal 0,8, 0,6 und 0,4 (sechs Läufe), als (Zykluszeit, Energie je Zyklus aus der Einspeisung, höchste `MotorLoad::utilisation`); behalten werden die, zu denen keine andere in allen dreien ebenso gut und in einer besser ist (`non_dominated`). Energie aus der Einspeisung (`supply_energy`): was die Antriebe bezogen, abzüglich dessen, was sie zurückspeisten, plus was der Bremswiderstand verheizte (ein gemeinsamer einmal); mit simuliertem Zwischenkreis auch, was die Entladewiderstände nahmen, und der Verlust der Einspeisung (oder des Gleichrichters), (1/η − 1) dessen, was sie in den Zwischenkreis speiste, und (1 − η) dessen, was sie zurückspeiste, so dass es ist, was die Leitung gab, abzüglich dessen, was das Netz zurückbekam (`the_supply_energy_closes_with_the_dc_links_books`, auf 1e-6) |
| Gleitsinus | Keine Regelung. Ein Sinusmoment an einem Motor zusätzlich zu den Haltemomenten; die Drehzahl dieses Motors wird nach dem Einschwingen (mindestens 0,3 s) über ganze Perioden (mindestens 0,2 s) mit Sinus und Kosinus korreliert. Verstärkung in rad/s je N m |
| Sprungantwort | Die Maschine schwingt sich 0,05 s lang ein, dann wird der Lagesollwert einer Achse ohne Vorsteuerung um die Sprunghöhe versetzt. Anstiegszeit 10 % bis 90 %; Überschwingen als Bruchteil; Einschwingen auf 2 % |
| Frequenzgang des geschlossenen Kreises | Ohne Vorsteuerung, wie die Sprungantwort: ein Sinusversatz auf dem Lagesollwert, am Werkzeug gemessen. Bandbreite: wo die Verstärkung zuerst unter 1/√2 fällt, auf der logarithmischen Frequenzachse interpoliert |
| Motorsuche | Siehe das [Benutzerhandbuch](benutzerhandbuch.md#den-leichtesten-motor-finden). Verstärkung des Drehzahlreglers eines Kandidaten = die der Konfiguration × sqrt( Verhältnis der gesehenen Trägheit × Verhältnis der Rotorträgheiten ), die Rotorträgheit mit der des Getriebes selbst, gegen die eigenen Zahlen der Konfiguration. Dieselbe Regel gilt, wo immer ein Teil mit Namen gewählt wird (`[parts]`, `--motor`, `--gearbox`). „Engste Prüfung“ lässt `dc-link-overvoltage` und, mit einem benutzten Bremswiderstand, `dc-link-energy` weg, solange sie bestehen. **Lastspielmischung** (`search::mix_verdicts_with`): Über mehrere Lastspiele (Gewicht, Zyklus) ist jede Prüfung die des ungünstigsten (Durchfallen vor Bestehen, dann die höchste Auslastung), die Wärme geht aber über die Mischung, wie sich die Lastspiele abwechseln, jedes für sein Gewicht mal seine Zykluszeit, in der gegebenen Reihenfolge, immer wieder: der periodische Zustand des Wärmemodells der Wicklung (ein Knoten, oder Wicklung und Gehäuse mit `effects.motor_thermal_nodes`, mit der eingeschwungenen Übertemperatur und dem Eisenverlust jedes Lastspiels, `winding_stretch`), dessen Spitze in geschlossener Form gefunden wird (`periodic_peak`: Eine Periode bildet den Zustand x₀ auf M x₀ + v ab, der periodische Zustand ist (I − M)⁻¹ v, und innerhalb eines Stücks hat der Ausgang höchstens einen Umkehrpunkt). `motor-thermal` ist die höchste Übertemperatur der Wicklung in diesem Zustand; `drive-current` die Wurzel aus dem Höchsten des thermischen Abbilds des Antriebs, getrieben vom mittleren Quadrat des Stroms jedes Lastspiels, wo die Konfiguration `ratings.drive_overload_time_constant_s` hat (sonst der zeitgewichtete Effektivwert, sqrt(Σ w RMS² t / Σ w t)); `motor-s1` das (effektives Moment / S1-Grenze)² jedes Lastspiels durch den einen Knoten des Motors. Lastspiele, die viel kürzer als die Zeitkonstanten sind, geben die Wärme des Mittels der Mischung, viel längere die eigene des ungünstigsten; dazwischen kommt es auf die Reihenfolge an. Zykluszeit und Energie aus der Einspeisung sind die Mittel je Zyklus, mit den Gewichten der Lastspiele gewichtet |

## Positioniergenauigkeit

`accuracy::study` (`sim-cli accuracy`, `ks.accuracy`) führt jede Werkzeugachse durch den linearen Zyklus der ISO 230-2 und beurteilt die wirkliche Werkzeuglage in Ruhe; zum Verfahren siehe das [Benutzerhandbuch](benutzerhandbuch.md#wie-genau-und-wiederholbar-ist-eine-achse).

| Größe | Definition |
| --- | --- |
| Abweichung x_ij | wirkliche Werkzeugposition abzüglich des Ziels, gemittelt über das letzte Zehntel der Ruhe am Ziel j, Anfahrt i |
| x̄↑, x̄↓, s↑, s↓ | Mittel und Stichproben-Standardabweichung (n − 1) der Anfahrten von unten und von oben |
| B | max_j \|x̄↑ − x̄↓\| |
| R | max_j max(2s↑ + 2s↓ + \|x̄↑ − x̄↓\|, 4s↑, 4s↓) |
| E | max aller x̄↑, x̄↓ − min davon |
| M | max_j (x̄↑ + x̄↓)/2 − min_j desselben |
| A | max_j max(x̄↑ + 2s↑, x̄↓ + 2s↓) − min_j min(x̄↑ − 2s↑, x̄↓ − 2s↓) |
| AP, RP, vAP (Werkzeug) | über die Achsen in Metern, je Ziel und Richtung: der Abstand des Schwerpunkts der erreichten Lagen vom Ziel; l̄ + 3 S_l, l die Abstände vom Schwerpunkt; der Abstand zwischen den Schwerpunkten der beiden Richtungen. Jeweils der größte über Ziele und Richtungen |

**Wärmedehnung** (`effects.thermal_growth`) und **Steigungsfehler** (`effects.lead_error`), beides wahlweise Schlüssel, aus, wo eine Konfiguration sie nicht hat, für die Achsen in `accuracy.axes`: Die wirkliche Position ist x + α (ΔT_config + ΔT_part) (x − x_fixed) + e(x), x die Position, die die Steuerung hält, α `accuracy.screw_expansion_per_k` (11,5e-6 / K, gehärteter Wälzlagerstahl) oder `accuracy.belt_expansion_per_k` (11,5e-6 / K, `[estimate]`: Die Stahlcordzugstränge geben die Teilung vor; kein gefundenes Riemendatenblatt nennt einen Koeffizienten; Glasfasercord läge bei etwa 5e-6, Aramid bei etwa −2e-6), ΔT_part die Übertemperatur des genannten erwärmten Teils (`Sim::heated`), e die Tabelle des Steigungsfehlers, linear zwischen ihren Zeilen und konstant jenseits davon. Die Abbildung wird auf die gemessene Werkzeuglage angewendet, nicht innerhalb der Gleichungen der Maschine: Eine um 1e-4 geänderte Steigung ändert die Trägheit, die der Motor sieht, um 2e-4, weit unter dem, was für einen statischen Test zählt. Mit `effects.load_encoder` wird keines von beiden angewendet, mit `effects.scale_error` aber der eigene Fehler des Längenmessgeräts, an jeder Achse in Metern: eine Gerade von −e an einem Ende des Wegs L bis +e am anderen, e = a · max(1, L / L_a) + i, a die Genauigkeitsklasse, L_a die Länge, für die sie gilt, i der Interpolationsfehler. Eine Klasse ±a sagt, dass der Fehler über jede Länge L_a in dem Band bleibt; dies ist also ihr ungünstigster Fall, die Kurve eines wirklichen Messgeräts liegt darin.

## Effektansichten

Quellen: `losses` und `view_signals` (`loss_powers` und `effect_signals` der Maschine) in der `lib.rs` jeder Maschine; `Lugre::steady`, `Lugre::split` und die Funktionen `loss_power` in [`mech.rs`](../../crates/sim-components/src/mech.rs); `EnergyBudget`, `Tally`, `Comparison` und `compare_effect` in [`analysis.rs`](../../crates/sim-components/src/analysis.rs) und `analysis/`; `HeatedPart` und `Sim::scene` in [`sim.rs`](../../crates/sim-components/src/sim.rs); die Vereinbarungen `TORQUE_PARTS`, `LOSS_PREFIX`, `ENERGY_PARTS`, `FRICTION_SIGNALS`, `THERMAL_KINDS`, `TEMPERATURE_PREFIX` und die Methoden `friction_contacts`, `friction_curve`, `belt_sections` und `thermal_parts` in [`machine.rs`](../../crates/sim-core/src/machine.rs).

Eine Maschine sagt den Effektansichten, was sie weiß, über Signale mit festen Namen und vier Methoden mit Vorgaben; eine Maschine, die nichts davon hat, läuft trotzdem, und die Ansichten sagen nichts über sie. Oberflächen und Analyse finden die Signale allein an ihren Namen.

**Aufwand.** Die Aufteilung der Momente braucht die Beschleunigungen der Maschine, eine weitere Auswertung ihrer Ableitungen. Die Maschine gibt ihre Signale also in zwei Teilen: `base_signals` (Riemenkräfte, Führungslasten, Getriebemomente: was die Prüfurteile in jedem Schritt betrachten) und `effect_signals` (die Signale der Ansichten, nach ihnen), und die Verlustleistungen allein als `loss_powers`, ohne Ableitungen. `Sim::sample` und `run` nehmen beide Teile; `Sim::step` nimmt nur die Verlustleistungen, und nur mit `effects.part_heating` oder `thermal_feedback`; die Analyse summiert Aufteilung und Bilanz nur, wo danach gefragt ist (`analyse_cycle_with(sim, views)`: Die Analyse der App und `sim-cli analyze --breakdown/--budget` fragen danach, Bänder, Empfindlichkeit, Optimierer und Motorsuche nicht). Jede Zahl ist in beiden Fällen dieselbe (`the_cheap_signals_and_the_lean_analysis_change_no_number`).

**Laufzeit der Analysen** (13. November). Wohin die Zeit eines Zykluslaufs geht, Release-Build, an je einem Lauf gemessen: Die Integration der Maschine (16 Auswertungen ihrer Ableitungen je Grundschritt: RK4 mit 4 Teilschritten, je 176 ns am T-Portal) macht 90 % aus; das Summieren der Analyse 10 %, wovon der Bahnfehler (das Werkzeug gegen die letzten 500 Sollwerte, jede Millisekunde) 6 % war, die eigenen Signale der Maschine in jedem Schritt 2 %, die Abtastung aller Signale jede Millisekunde 1 %. Geändert, ohne eine Zahl zu ändern: Die Läufe der Empfindlichkeit teilen sich die Prozessorkerne (sie liefen nacheinander); das Summieren tastet nur die Signale aus `base_signals` ab, wo jedes betrachtete Signal darunter ist (`Sim::sample_base`); der Bahnfehler überspringt ein Stück der Sollbahn, von dem das Werkzeug längs einer Achse um mehr als den bisher kleinsten Abstand (plus 1 pm) entfernt ist, betrachtet die neuesten Stücke zuerst und benutzt den Speicher des ältesten Sollwerts wieder; die Bänder und die Suche nach der ungünstigsten Ecke in der App teilen sich ihre ersten 2 n + 1 Läufe (`verdict_worst_and_bands`). Die Suchen liefen schon auf allen Kernen, und 8 Kerne mit 16 Threads sind dort die Grenze.

### Aufteilung der Momente

Je Motor vier Signale `motor.<id>.torque_inertia`, `_gravity`, `_friction`, `_rest`. Die eigenen Kräfte der Maschine werden mit der Transponierten ihrer starren Kinematik auf die Motoren abgebildet, der Abbildung, die die Momentenvorsteuerung benutzt. T-Portal, mit k_r = r / (2 i) und s = +1 für Motor A, −1 für B:

```text
inertia  = k_r · (I_x + s · I_z)
I_x      = m_c · (ẍ + q̈) + m_z · (ẍ + q̈ + ü) + m_M · ẍ + m′ · w · (v_x − w/2)       elastisch
I_x      = (m_x + m_M + m_idler,x + m_chain(x)) · a_x + ½ · m′ · v_x²                   starr
I_z      = (m_z + m_idler,z + m_M) · z̈
gravity  = s · k_r · m_z · g
friction = τ_shaft(ω) + τ_brake + τ_gear loss + k_r · (F_f,x + F_idler,x + drag + s · (F_f,z + F_idler,z))
rest     = τ − inertia − gravity − friction
```

m_M = 2 (J_pulley + i² J_rotor) / r² sind beide Riemenscheiben und beide Rotoren am Werkzeug gesehen; m_c ist der Wagen mit seiner Masse an Umlenkrollen und Kette; w die Geschwindigkeit des Wagens über dem Boden. Der Getriebeverlust am Rotor ist im elastischen Modell τ_g / i − τ_out / i (was der Rotor dem Getriebe gibt, abzüglich dessen, was die Scheibe erreicht, durch die Übersetzung) und im starren (τ_through − τ_out) / i. Einzelachse, mit r / i statt k_r: inertia = r / i · ((m + J / r²) · a + ½ m′ v²) mit J = J_pulley + i² J_rotor, gravity = r / i · m g sin(Steigung), friction = τ_shaft + τ_brake + τ_gear loss + r / i · (F_f + drag).

**Die Trägheit wird bei der Beschleunigung der Last genommen**, wobei Rotoren und Scheiben drehen, wie eine starre Maschine sie dabei drehte. Rotoren und Scheiben, die am Riemen gegen die Last schwingen oder durch das Getriebespiel schlagen, stehen dann im Rest, zusammen mit der Riemenkraft, die das Schwingen treibt. Bei den eigenen Beschleunigungen der Rotoren genommen, legten die Spielschläge des Standard-T-Portals Spitzen von 1,3 N m in den Trägheitsteil und das Gegenteil in den Rest, bei einem Spitzenmoment des Motors von 0,64 N m (gemessen, bevor die Wicklung mit der Mechanik integriert wurde; nun 0,67 N m).

**Der Rest** enthält: die elastischen Kräfte von Riemen und Getriebe über das hinaus, was die Last braucht (Dehnung, Schwingen, Spiel), die Kraft der Feder der sich neigenden Z-Achse auf Z, Welligkeit und Rastmoment (τ − ripple(τ)), den Zahneingriff, die Prozesskraft und die Endanschläge. Im starren Modell bleiben nur Welligkeit, Zahneingriff, Prozesskraft und Endanschläge; sind diese aus, ist der Rest eines starren Modells bis auf die Rundung null (`a_pure_inertia_move_is_all_inertia`).

**Die Teile ergeben zusammen das Motormoment**, in jedem Schritt bis auf die Rundung (geprüft relativ auf 1e-9), weil der Rest als das definiert ist, was die anderen drei übrig lassen. Eine Aufteilung, die den Rest wegließe, müsste sich von selbst aufaddieren; diese kann es nicht verfehlen, die Tests prüfen also, dass die drei benannten Teile richtig sind (Handrechnungen) und dass der Rest nichts ist, wo nichts elastisch ist.

Die Analyse betrachtet die Teile in jedem Schritt und meldet je Teil die Spitze seines Betrags und seinen Effektivwert (`MotorLoad::torque_parts`). Spitzen und Effektivwerte der Teile addieren sich nicht zu denen des Moments: Sie treten zu verschiedenen Zeiten auf.

### Verlustleistungen und Energieteile

Signale `power.<place>` in W. Jedes ist, was in eine Stelle der Maschine hineingeht, abzüglich dessen, was diese speichert, so dass sie zusammen die Bilanz der Maschine schließen: Die Arbeit der Motormomente Σ τ_k Δφ_k ist gleich der Änderung von `Machine::energy` plus dem Zeitintegral aller `power.*` (`testkit::loss_budget`, 0,1 %; gemessen 1e-4).

| Signal | Leistung |
| --- | --- |
| `power.guide_x`, `power.guide_z` | F_f · v, die LuGre-Kraft mal der Geschwindigkeit der Führung. Zählt als verloren, was die Borsten speichern; das liegt unter einem Millijoule |
| `power.idlers` | F_idler,x · v_x + F_idler,z · v_z |
| `power.cable_chain` | drag · v_x |
| `power.shaft_<motor>` | (τ_shaft(ω) + τ_brake) · ω |
| `power.gearbox_<motor>` | Elastisch: (τ_g / i) · ω − τ_out · θ̇ − k_g · Verdrehung · (ω / i − θ̇), der Verlust durch den Wirkungsgrad und die Dämpfung. Starr: (τ_through − τ_out) / i · ω. An einem Direktantrieb (Übersetzung 1, `Gearbox::is_coupling`) ist die Tabelle `[gearbox]` die Kupplung, und dies ist deren Dämpfung c_g · (ω − θ̇)², als „Dämpfungsverlust der Kupplung“ bezeichnet: die 9,1e-5 J je Zyklus der EXCT-30 |
| `power.belt` | je Abschnitt T · d(geo)/dt − M · d(mat)/dt − dV/dt; c_s · (Rate)², solange er straff ist |
| `power.frame`, `power.tool_flex` | c_f · q̇², c_u · u̇² |
| `power.hard_stops` | −(F_stop + k_s · jenseits) · v je Achse |
| `power.other` | (τ − ripple(τ)) · ω je Motor, abzüglich dessen, was Zahneingriff und Prozesskraft hineinstecken. Was der Prozess nimmt, ist am Werkstück geleistete Arbeit; Welligkeit und Zahneingriff können geben oder nehmen |

Signale `energy.kinetic`, `energy.potential`, `energy.elastic` in J; zusammen ergeben sie `Machine::energy`. Elastisch sind Riemen, Getriebefedern, Gestellfeder, die Feder der sich neigenden Z-Achse und die Endanschläge.

### Energiebilanz

`EnergyBudget` eines Zyklus oder einer Bahn, über den gemessenen Durchlauf (bei einem Zyklus ab dem Zustand nach dem Schritt, in dem der Durchlauf beginnt):

```text
supply = Σ P · dt                                         elektrische Leistung der Antriebe, netto; ohne den Zwischenkreis
       = Σ bezogen                                        mit effects.dc_link: was der Gleichrichter (oder die Einspeisung) aus dem Netz bezog
Zeilen = Kupferverlust je Motor  Σ E_cu                   mit der Mechanik integriert (siehe die Wicklung)
       + Bremswiderstand (mit dem Zwischenkreis; der eine eines gemeinsamen einmal)
       + Entladung des Zwischenkreises bei abgeschalteten Antrieben   mit dem Zwischenkreis: ½ C (U² − U'²) je Schritt durch den Entladewiderstand
       + ins Netz zurückgespeist                          mit effects.regenerative_supply
       + Verlust der Einspeisung (oder des Gleichrichters)   mit effects.dc_link: (1/η − 1) des in den Zwischenkreis Gespeisten + (1 − η) des Zurückgespeisten
       + jedes power.* · dt
       + ΔE Wicklungen (½ L i² aller Motoren)
       + ΔE Kondensatoren (mit dem Zwischenkreis)
       + Δenergy.kinetic, Δenergy.potential, Δenergy.elastic
       + mit der Nutzlast fortgetragen = −(Summe der Sprünge von Machine::energy, wenn die Nutzlast schaltete)
       + crash = Arbeit, die die Drücke der Hindernisse der Maschine entnahmen     mit effects.crash
unaccounted = supply − Zeilen
electrical  = supply − Kupfer − Widerstand − Entladung − Netz − Einspeisung − ΔE Wicklungen − ΔE Kondensatoren − Σ W   (W: Wellenarbeit)
```

Die Elektronik der Antriebe selbst steht nicht in dieser Bilanz, die an den Zwischenkreisen endet; `supply-power` und der Optimierer zählen sie dazu. η ist `ratings.line_module_efficiency` (ein eigener Zwischenkreis nimmt die seines Motors): Auch der Gleichrichter eines S210 verliert seinen Anteil dessen, was er bezieht, ob etwas zurückgespeist wird oder nicht, mit einem Zwischenkreis ist die Einspeisung also das 1/η-Fache dessen, was er empfing (η = 0,98 in den mitgelieferten Konfigurationen: 2,04 % mehr). Die Energie des Gleichrichters wird für sich gezählt, in jedem Schritt, als das, was die Kondensatorenergie wieder auf die der Zwischenkreisspannung hebt. Eine aufgenommene Nutzlast bringt ihre kinetische und potentielle Energie in die Maschine, und eine abgelegte nimmt sie mit; die Simulation summiert diese Sprünge (`Sim::payload_energy`). Die Speicher werden nach dem letzten gezählten Schritt abgelesen: Der gemessene Durchlauf eines Zyklus lässt den Schritt weg, in dem er beginnt, und den, in dem der nächste beginnt, bei Flüssen wie bei Speichern. (Bis zum 12. November wurden die Speicher einen Schritt später gelesen, als die Flüsse endeten, was an den verlustfreien elastischen Konfigurationen bis zu 0,8 % in „nicht erfasst“ legte, damals für Spielschläge gehalten.)

**Die elektrische Seite wird für sich geprüft** (`EnergyBudget::electrical_unaccounted`): die Einspeisung gegen Kupferverlust, Widerstand, die Entladung abgeschalteter Antriebe, Netz, Einspeisung (Verlust), die gespeicherte Energie von Wicklungen und Kondensatoren und die Arbeit der Momente an den Wellen, mit den Wicklungen integriert (`EnergyBudget::shaft_work`). Innerhalb von `ELECTRICAL_TOLERANCE` = 1e-6 der Einspeisung an jeder Maschine und Konfiguration, die verlustfreien eingeschlossen: gemessen höchstens 3,2e-7 (Einzelachse, verlustfrei geneigt), 1e-12 an den Standardkonfigurationen; sie fällt mit jeder Halbierung des Integrationsschritts um das 15-Fache, wie es die vierte Ordnung tut. Mit ausgeschaltetem `effects.back_emf` kommt die Wellenarbeit von nirgends, und dies schließt nicht; keine mitgelieferte Konfiguration hat sie aus. Was `unaccounted` darüber hinaus enthält, ist die eigene Bilanz der Maschine.

**Toleranz.** Was nicht erfasst ist, bleibt an jeder Konfiguration unter `BUDGET_TOLERANCE` = 0,1 % der Einspeisung, die verlustfreien eingeschlossen: gemessen 0,0004 % am Standard-T-Portal (−6,4e-4 J von 144,1 J, `sim-cli analyze t-gantry --budget FILE`, 21. November 2026; −7,1e-4 J von 142,9 J am 17. November, −5,4e-4 J von 143,0 J früher an diesem Tag; vorher 0,009 %, 1,2e-2 J von 139,5 J), 0,00001 % an der Einzelachse, 0,0004 % an der EXCT-30, höchstens 0,03 % am verlustfreien elastischen T-Portal (`the_energy_budget_closes_on_every_machine_and_config`). Es sind die Verluste der Maschine, am Ende jedes Grundschritts genommen und mal den Schritt summiert, die Trapezregel bis auf die Enden des Durchlaufs, und das ungedämpfte Schwingen, das an den verlustfreien Konfigurationen durch das Getriebespiel schlägt und durch das der feste Schritt ohne Ereignisse hindurchintegriert. Eine Achse in einem Anschlag ist die Ausnahme: Dessen Dämpfer nimmt ab dem Augenblick der Berührung Kilowatt auf, was dem Wert am Ende des Schritts bis zu einem ganzen Schritt lang fehlt; dort wird `power.hard_stops` also über die Teilschritte summiert, in die der Schritt geteilt ist (`Sim::step_losses`). Vor dem 23. Dezember fehlten beim Rotationshexapod, dessen Plattform mit rutschenden Kupplungen 0,24 m auf die Anschläge der Kurbeln fiel, 0,5 J von 276 J; seither 6 mJ, der Anteil eines Teilschritts.

### Reibungsansicht

Je Kontakt, den `friction_contacts` nennt (die X- und die Z-Führung des T-Portals, die X-Führung der Einzelachse), ist `friction_curve(i, v, λ)` die stationäre Gleitkraft des LuGre-Modells, in drei Teile zerlegt:

```text
[ λ · F_c · sign(v),   b · v,   λ · (F_s − F_c) · exp(−(v / v_s)²) · sign(v) ]       Summe: g(v) · sign(v) + b · v
```

Seine Signale `<id>.friction_speed`, `_coulomb`, `_viscous`, `_stiction` und `_load_scale` geben an, wo der Kontakt jetzt ist: die eigene Geschwindigkeit der Führung (am T-Portal der Wagen längs des Trägers, nicht die Werkzeugspitze über dem Boden), λ und die Kraft des LuGre-Zustands, zerlegt in b · v und die Borstenkraft σ₀ s + σ₁ ds/dt, im Verhältnis λ F_c : λ (F_s − F_c) e^(−(v/v_s)²) aufgeteilt. Im stationären Gleiten sind das die Teile der Kurve; in Ruhe gehalten wird die Borstenkraft im Verhältnis von F_c zu F_s − F_c aufgeteilt. Die drei ergeben zusammen das Signal `<id>.friction`. Die App zeichnet die Kurve beim Lastfaktor der neuesten Abtastung, bei 200 Geschwindigkeiten von −v_max bis v_max der Achse, nahe dem Stillstand dichter (v_max · (j/100)³), und darauf den Punkt (Geschwindigkeit, Kraft) der neuesten Abtastung; neben der Kurve heißt, dass die Borsten nicht im stationären Gleiten sind (Losbrechen, Umkehren).

Nicht in der Reibungsansicht: die Reibung der Motorwellen (Coulomb und viskos, keine Haftreibung), Umlenkrollen und Energiekette. Sie stehen im Reibungsteil der Aufteilung und in der Energiebilanz.

### Wärmemodell und Wärmeansicht

**Wicklungen** (`effects.winding_heating`, als Vorgabe ein): eine Wärmekapazität je Wicklung, wie zuvor (siehe den Antrieb). Bei konstantem Strom i folgt die Übertemperatur τ dϑ/dt = R(ϑ) i² · R_th − ϑ mit R_th = ϑ_rated / (R(ϑ_rated) i_rated²), sie schwingt sich beim Bemessungsstrom also auf die Bemessungsübertemperatur ein und steigt mit der Zeitkonstante τ = `motor.thermal_time_constant_s`.

**Getriebe und Führungen** (`effects.part_heating`, als Vorgabe aus): `thermal_parts` nennt die Teile, die sich erwärmen, jedes mit der Kennung seines Verlustsignals `power.<id>` und seiner Art (`gearbox` oder `guide`). Jedes ist eine Wärmekapazität mit einem Wärmewiderstand R_th zu seiner Umgebung:

```text
tau · d(rise)/dt = R_th · P − rise              P = power.<id>, der Verlust, den die Energiebilanz zählt
rise(t + dt)     = rise + (1 − exp(−dt / tau)) · (R_th · P − rise)        in jedem Grundschritt, P am Ende des Schritts
```

Der Schritt ist die exakte Antwort der Verzögerung erster Ordnung auf einen über den Schritt gehaltenen Verlust. Unter einem gleichbleibenden Verlust schwingt sich die Übertemperatur auf R_th · P ein, und der Abstand dazu schrumpft mit jedem τ um den Faktor e. R_th, τ und die Bemessungsübertemperatur kommen je Art aus `thermal.<kind>_resistance_k_w`, `_time_constant_s` und `_max_rise_k`. Das Modell lebt in der Simulation (`Sim`), nicht in der Maschine: Der Zustand der Maschine, ihre Energie und die Standardreihe sind unberührt, und nichts wirkt zurück (Reibung und Wirkungsgrad ändern sich nicht mit der Temperatur; `effects.temperature` bleiben die von Hand gesetzten Faktoren). Die Übertemperaturen sind die Signale `temperature.<id>` (K), vorhanden, ob der Effekt ein ist oder nicht; ausgeschaltet bleiben sie, wo sie sind. Ein Umkonfigurieren behält die Übertemperatur jedes Teils, das es noch gibt.

| Maschine | Teile | In der 3D-Ansicht gezeigt durch |
| --- | --- | --- |
| T-Portal | `gearbox_a`, `gearbox_b` (`power.gearbox_a/b`), `guide_x`, `guide_z` (`power.guide_x/z`) | die Getriebe, den Wagen, die Säule der Z-Achse |
| Einzelachse | `gearbox_m`, `guide_x` | das Getriebe, den Schlitten |

Ein Direktantrieb (`gearbox.ratio` = 1, wie die EXCT-30) hat kein Getriebe: Seine Getriebe gehören nicht zu den Teilen, die sich erwärmen, stehen nicht in der Wärmeansicht und werden nicht beurteilt; was `power.gearbox_*` dort zählt, ist die Dämpfung der Kupplung (siehe die Verlustleistungen).

**Die Ansicht** zeichnet über das Fenster der Oszilloskope die Übertemperatur jeder Wicklung und mit `effects.part_heating` die jedes erwärmten Teils und eine Tabelle: jetzt, wo sie sich im analysierten Zyklus einschwingt, ihre Bemessungsübertemperatur und der Anteil der Bemessung, bei dem sie sich einschwingt (über 100 % mit „über der Bemessung“ gekennzeichnet). Der Anteil ist der der eingeschwungenen Übertemperatur, nicht der jetzigen: Bei Zeitkonstanten von 20 bis 40 Minuten ist die jetzige einige Prozent dessen, wo das Teil endet. Eine Wicklung schwingt sich bei `MotorLoad::winding_rise` ein (dem Kupferverlust des effektiven Stroms des Zyklus beim Widerstand dieser Temperatur); ein Teil bei R_th mal seinem mittleren Verlust über den gemessenen Durchlauf, `CycleLoad::part_rises` = R_th · Σ P dt / Zykluszeit, dasselbe wie seine Zeile der Energiebilanz durch die Dauer des Zyklus. Die Übertemperaturen der Wicklungen werden an `motor.rated_temperature_rise_k` bemessen. Die Prüfungen `gearbox-thermal` und `guide-thermal` beurteilen dieselben eingeschwungenen Übertemperaturen.

**Schätzungen.** Das R_th der Führung ist das der Schiene und des Aluminiumprofils, an das sie geschraubt ist, nicht das des Führungswagens allein: Der Wagen läuft über den ganzen Hub und verteilt seine Wärme längs der Schiene, und Aluminium leitet gut. Etwa 0,35 m² Profil bei 10 W/(m² K) (ruhende Luft etwa 5, Strahlung von eloxiertem Aluminium etwa 5) mit einem Rippenwirkungsgrad von etwa 0,6 geben 0,5 K/W (Grenzen 0,25 bis 1); etwa 5 kJ/K Aluminium und Stahl geben τ ≈ 40 min. Der Führungswagen allein, 2 K/W, wie zuerst geschätzt, brachte die X-Führung der EXCT-30 auf 101 K (50,7 W mittlerer Verlust) und die der Einzelachse auf 50 K, mit eingeschaltetem Effekt über die Bemessung von 40 K (die 16,8 K des Standard-T-Portals bestanden). Mit 0,5 K/W schwingen sie sich bei 25,3 K und 12,5 K ein; an der oberen Grenze von 1 K/W erreicht die X-Führung der EXCT-30 50,7 K und fällt im ungünstigsten Fall des Bands durch. Ein R_th je Art: Die Z-Führung des T-Portals sitzt auf einem kleineren Profil und wird mit dem Wert der X-Führung genommen.

**Farbe.** `Sim::scene` gibt einem Teil einen Wärmewert h = Übertemperatur / Bemessungsübertemperatur (`Part::heat`): dem k-ten Motorgehäuse (`scene::MOTOR_PART`, von `drive_unit` gezeichnet) den der Wicklung des Motors k, solange `effects.winding_heating` ein ist, und dem Teil, das `thermal_parts` nennt, seine Übertemperatur, solange `effects.part_heating` ein ist. Die 3D-Ansicht zeichnet das Teil dann in der Wärmeskala statt in seiner eigenen Farbe: blau bei 0, gelb bei 0,5, rot bei 1, magenta über 1 (`model::heat_color`).

### Thermische Rückwirkung

Quelle: `ThermalFeedback` in [`mech.rs`](../../crates/sim-components/src/mech.rs); `effects.thermal_feedback`, als Vorgabe aus. Sie ersetzt `effects.temperature`: Solange sie ein ist, werden die von Hand gesetzten Faktoren aus `[temperature]` nicht benutzt. Sie erwärmt die Teile, wie es `effects.part_heating` tut (`sim::heats`), ob dieses ein ist oder nicht, und vor jedem Grundschritt sagt `Sim` der Maschine die Übertemperaturen, mit denen der letzte endete (`Machine::set_part_temperatures`). Reibung, Wirkungsgrad und EA der Konfiguration gelten bei `thermal_feedback.reference_c` (20 °C, der Temperatur, bei der Getriebehersteller ihr Leerlaufmoment angeben); die Maschine steht bei `ambient_c`, und ein Teil hat die Umgebungstemperatur plus seine Übertemperatur.

```text
nu(T) / nu_ref = exp(B · (1/T − 1/T_ref))                 T in K, B = thermal_feedback.viscosity_slope_k
Führung: b = b_config · nu(T_guide) / nu_ref              Coulomb- und Haftwert bleiben
Getriebe: 1 − eta = (1 − eta_config) · (1 − s + s · nu(T_gearbox) / nu_ref),   mindestens 0.01       s = gearbox_viscous_loss_share
Riemen:  EA = EA_config · (1 − alpha · (T_ambient − T_ref))                    alpha = belt_stiffness_coefficient_1_k
```

- **Viskosität.** Das Gesetz von Andrade (Arrhenius) für die Viskosität eines Schmierstoffs. B aus den Viskositäten eines Mineralöls bei 40 und 100 °C (Viskositätsindex etwa 100): ISO VG 32 (32 und 5,4 mm²/s) gibt 3470 K, VG 68 (68 und 8,7) 4000 K, VG 220 (220 und 19,4) 4730 K; 4000 K, Grenzen 3470 bis 4730. 30 K über dem Bezug hat das Öl das 0,2817-Fache seiner Viskosität, bei −10 °C das 4,74-Fache.
- **Führung.** Der viskose Beiwert ist das Schleppen des Schmierstoffs und folgt der Viskosität; der Coulomb-Wert eines Wälzkontakts und seiner Dichtungen wird als konstant genommen.
- **Getriebe.** Ohne `effects.gearbox_drag` hat das Modell einen Wirkungsgrad und kein Leerlaufmoment. Hersteller geben das Leerlaufmoment bei 20 °C an, und es fällt, wenn das Getriebe warm wird (Planschen und Lagerschleppen in dünnerem Öl), während die Zahnreibung unter Last es nicht tut. Ein Anteil s des Verlusts (1 − η) folgt also der Viskosität, der Rest bleibt: eine Schätzung, s = 0,5, Grenzen 0,25 bis 0,75. 30 K warm hat ein Getriebe mit 95 % 96,80 %. Mit `effects.gearbox_drag` ist das Planschen und Lagerschleppen das [Leerlaufmoment](#getriebe) selbst, T_0 ∝ (ν / ν_ref)^(2/3) bei der Temperatur des Getriebes, und s wird als 0 genommen: Der Wirkungsgrad ist der der Zähne. Das Diagramm von Harmonic Drive für ein Getriebe der Baugröße 32 (20 bis 40 °C: 0,54) stimmt mit diesem Gesetz bei B = 4000 K überein (0,56).
- **Wellendichtungen.** Coulomb- und Losbrechwert der Motorwelle sind die ihrer Dichtungen und Lager; an einem Getriebemotor ist die Dichtung die Eingangsdichtung des Getriebes in dessen Schmierstoff: (ν / ν_ref)^m bei der Temperatur des Getriebes, m `seal_viscosity_exponent` (Schätzung 0,33, Grenzen 0 bis 0,5). Bei −10 °C (ν das 4,74-Fache) ist das das 1,67-Fache des Werts, 30 K über dem Bezug das 0,66-Fache.
- **Riemen.** Polyurethan wird weicher, wenn es warm wird, aber die Stahlcorde tragen EA, und der Modul von Stahl fällt um etwa 2,5e-4 je K: alpha = 3e-4 je K (Grenzen 0 bis 1e-3), 0,6 % bei 20 K. Der Riemen wird bei Umgebungstemperatur genommen: Er hat im Modell keinen eigenen Verlust, und ein EA, das sich im Lauf änderte, änderte die gespeicherte Energie ohne einen Verlust, der dafür aufkäme. Der Faktor des Riemens wirkt also nur, wenn die Umgebung vom Bezug abweicht.
- Ohne die Verluste der Teilerwärmung bleiben die Teile bei Umgebungstemperatur; die Wicklungen gehören nicht dazu (ihr Widerstand folgt schon ihrer Temperatur, `effects.winding_heating`).

Tests: `the_temperature_laws_follow_their_formulas` (die Faktoren bei festen Temperaturen), `with_thermal_feedback_friction_and_gearbox_loss_follow_the_temperature` (die Maschinen bei 30 K), `a_guide_settles_where_its_loss_and_heat_flow_balance` (Einzelachse, R 2 K/W bei 1 m/s: rise = 2 (λ F_c + b ν/ν_ref v) v schwingt sich bei 40,2 K statt 72,5 K ein).

### Thermischer Warmstart

Quelle: `analyse_cycle_with` und `analyse_trajectory_with` in [`analysis/cycle.rs`](../../crates/sim-components/src/analysis/cycle.rs); `effects.thermal_warm_start`, in den mitgelieferten Konfigurationen ein. Er ist kein physikalischer Effekt, sondern wie die Analyse beginnt; er steht unter den Effekten, weil es jeder Schalter eines Laufs tut, die App ihn dort zeigt und eine Konfiguration ohne ihn weiterhin kalt beginnt. Bei thermischen Zeitkonstanten von 20 Minuten bis zu einer Stunde sieht ein Zyklus von Sekunden, aus dem Kalten analysiert, jedes Teil bei der Temperatur, mit der es begann: den Widerstand der Wicklung bei Umgebungstemperatur und mit `effects.thermal_feedback` die Reibung der Führungen und die Verluste der Getriebe kalt. Eine Maschine, die eine Auslegung beurteilt, läuft schon eine Weile.

Die Übertemperaturen, die auf den Lauf zurückwirken, sind die der Wicklungen (mit `effects.winding_heating`: ihr Widerstand) und die der Getriebe und Führungen (mit `effects.thermal_feedback`). Wo es solche gibt, wiederholt sich der Zyklus:

```text
Durchlauf 1            aus dem Kalten, nicht gemessen (wie zuvor)
Durchlauf 2            gemessen ab den Übertemperaturen r_2, die Durchlauf 1 hinterließ: schwingt sie bei s_2 ein
                       (Wicklung: settled_rise(I_rms); Teil: R_th × sein mittlerer Verlust, wie die thermischen Prüfungen urteilen)
Durchlauf 3            gemessen, jede Übertemperatur an seinem Anfang auf s_2 gesetzt: r_3 = s_2
Durchlauf k + 1        der Fixpunkt des geraden Verlaufs durch die Durchläufe: r_(k+1) = r_k + (1 − B)⁻¹ (s_k − r_k),
                       B die eigene Steigung je Übertemperatur m = (s_k − s_(k−1)) / (r_k − r_(k−1)), auf [−20, 0.5] begrenzt,
                       korrigiert, so dass sie auch durch jeden früheren Durchlauf geht (Broydens Korrektur); m allein,
                       wo dieser Schritt länger als 2 max |s_k − r_k| ist
                       oder, wo Durchläufe innerhalb von 1 K auf beiden Seiten liegen, das Gleichgewicht r = Σ λ_k r_k, Σ λ_k (s_k − r_k) = 0
Ende                   wenn max |s_k − r_k| ≤ 0.1 K (WARM_START_TOLERANCE_K), oder nach 4 warmen Durchläufen (WARM_START_PASSES), sobald einer
                       innerhalb von 0.1 K des Gleichgewichts begann, oder nach 12 (WARM_START_PASSES_MOST)
```

Der Schritt: Eine wärmere Führung oder ein wärmeres Getriebe verliert weniger (der Schmierstoff wird dünner), die Übertemperatur, bei der sich ein Durchlauf einschwingt, fällt also mit der, bei der er beginnt, und einfaches Einsetzen r = s pendelt auf den Fixpunkt zu; an der Führung der EXCT-30 (Steigung etwa −0,4) lag es nach vier Durchläufen noch 0,3 K daneben. Die eingeschwungene Übertemperatur einer Wicklung hängt allein von ihrem Strom ab, den eine wärmere Führung ändert: Eine Steigung je Übertemperatur hält das für die der Wicklung selbst, und mit den früheren Durchläufen in B wird es davon getrennt (so viele Durchläufe wie Übertemperaturen geben ganz B; `the_warm_start_finds_the_fixed_point_of_rises_that_act_on_each_other`).

Der letzte gemessene Durchlauf ist das Ergebnis; `CycleLoad::warm_start` hat die warmen Durchläufe und die letzte Änderung und die Prüfurteile eine Zeile `thermal-warm-start` (diese Änderung gegen 0,1 K). Eine Übertemperatur, die sich nicht einschwingt (eine Wicklung, die über das hinaus belastet ist, was ihr Kupfer abgeben kann), beendet die Iteration sofort, nicht konvergiert. Ebenso ein Lauf, der in einem warmen Durchlauf anhält (ein Antrieb schaltet ab, die Maschine trifft ein Hindernis); einer, der anhält, bevor ein warmer Durchlauf begann, wurde aus dem Kalten gemessen, wie `CycleLoad::warm_start` dann sagt. Keiner von beiden hat eine Zeile `thermal-warm-start`: Das Abschalten, der Zusammenstoß oder `motor-thermal` fällt dafür durch. Über einen gemessenen Durchlauf driften die Übertemperaturen mit ihren Zeitkonstanten, um ein hundertstel Kelvin in einem Zyklus von Sekunden. Eine Trajektorie oder Bahn (`analyze --path`) zählt als Zyklus, der sich wiederholt: Zwischen den Durchläufen fährt die Maschine zu ihrem Anfang zurück (`Command::MoveTo`) und ruht 0,3 s; danach werden die Übertemperaturen gesetzt, und was der Rückweg an einer schwach gedämpften Maschine schwingend zurückließ, ist im nächsten Durchlauf. Jeder warme Durchlauf kostet einen Zyklus mehr. An den mitgelieferten Konfigurationen einer (die Wicklungen allein konvergieren in einem: ihre eingeschwungene Übertemperatur hängt nur vom Strom ab); mit eingeschalteter Teilerwärmung und Rückwirkung zwei (T-Portal, Delta-Picker) oder drei (Einzelachse, EXCT-30, die 0,045 K daneben endet). `verdicts` am Standard-T-Portal mit eingeschalteter Rückwirkung dauerte 3,8 s gegen 2,9 s aus dem Kalten.

Wo die Durchläufe nicht innerhalb von 4 warmen konvergieren, können sich die eingeschwungenen Übertemperaturen über eine Periode von 2 oder 3 Durchläufen
wiederholen (eine Aufnahme, die zwischen zwei Orten wechselt): `period_of` findet sie, und der Warmstart macht mit Spannen dieser Periode weiter,
als eine gemessen. Wo es keine gibt, schwingt sich keine Übertemperatur bei sich selbst ein, aus einem von zwei Gründen:

- Die eingeschwungene Übertemperatur springt. Die EXCT-30 mit einigen 1FK2-Motoren in den ungünstigsten Ecken ihrer Schranken, ihr Drehzahlregler nahe an seiner
  Grenze, schwingt bei einem 0,05 K höheren Beginn etwas länger oder kürzer nach, und ihre Wicklungen schwingen sich 0,7 K auseinander ein.
- Der Zyklus wiederholt sich nicht: Was ein Durchlauf in Bewegung lässt, geht in den nächsten über. Der Kran mit `effects.hook_block` in
  seinem ungeformten Zyklus: Das Doppelpendel trägt das Pendeln weiter (0,57 m in den Verweilzeiten), und zwei Durchläufe mit demselben Beginn schwingen sich
  0,107 K auseinander ein, mehr als die 0,1 K (bis zum 27. Dezember 2,7 K, die Wicklung der Brücke Durchlauf für Durchlauf bei 1,9 bis 4,7 K); geformt
  konvergiert er auf 0,017 K.

Die Maschine, deren Übertemperaturen sich je Durchlauf um etwa ein Tausendstel des Unterschieds bewegen, bleibt dann beim Gleichgewicht r oben,
wo der mittlere Verlust der Durchläufe die Übertemperatur hält (`the_warm_start_stays_at_the_jump_of_a_settled_rise`). Der Warmstart
macht weiter, bis ein Durchlauf dort beginnt, und der ist der gemessene; `thermal-warm-start` ist, wie weit sein Beginn vom
Gleichgewicht liegt, plus was dem Gleichgewicht zum Schließen fehlt. Ein weiterer Durchlauf beginnt bei denselben Übertemperaturen (`WarmStart::repeat`, Zeile
`thermal-cycle-repeat` der Prüfurteile): Schwingen sich die beiden gleich ein, springt die Übertemperatur dort; liegen sie weiter auseinander als die Toleranz, ist die Bewegung selbst
von Durchlauf zu Durchlauf verschieden. Der gemessene Durchlauf ist einer von denen, die sich ausgleichen: Die Übertemperatur seiner Wicklung liegt um bis zu deren Streuung neben
dem Mittel.

Was er verschiebt: Die am stärksten belastete Wicklung jeder Maschine schwingt sich in den mitgelieferten Zyklen bei 1,4 bis 35 K ein; an sechs von ihnen (Einzelachse, T-Portal, D3, Parallel-SCARA, Regalbediengerät, fliegende Säge) ändern sich die Prüfurteile gegen einen kalten Start um weniger als 0,5 %, die Energie des Zwischenkreises um bis zu 5 %. Mit eingeschalteter Teilerwärmung und Rückwirkung schwingt sich die Führung der Einzelachse bei 10,03 K statt 12,52 K ein (ihre viskose Reibung ist dort das 0,637-Fache der kalten, nicht das 1-Fache), und ihr `gearbox-continuous` fällt von 0,793 auf 0,680 N m; die Führung des T-Portals bei 3,91 K statt 4,31 K; die X-Führung der EXCT-30 bei 15,91 K statt 23,70 K, ihre Wicklungen bei 9,16 und 8,79 K statt 9,33 und 8,90 K (`sim-cli verdicts` mit `--set effects.part_heating=true` und zusätzlich `--set effects.thermal_feedback=true`, 27. Dezember 2026, Wicklungen mit `sim-cli analyze`; 8,87 und 8,51 K statt 9,04 und 8,62 K am 26. November; 8,81 und 8,46 K statt 8,98 und 8,56 K am 17. November; vorher 6,62 und 6,08 K statt 6,88 und 6,24 K). Eine auf 0,5 A bemessene Wicklung (Einzelachse) schwingt sich bei 73,8 K ein, und der Kupferverlust des gemessenen Durchlaufs ist R (1 + 0,0039 · 73,8) I² = 1,026 W statt der kalten 0,797 W.

Tests: `a_winding_started_warm_loses_the_hand_calculated_copper_power_at_its_settled_rise`, `a_guide_started_warm_has_the_hand_calculated_friction_at_its_settled_rise`, `the_warm_start_converges_on_the_default_t_gantry_within_its_pass_limit` (belt_and_heat).

### Riemenansicht

`belt_sections` nennt die Riemenabschnitte, jeden mit seiner Vorspannung. Signale `<id>.tension` (N, das vorhandene `belt.<i>.tension`) und `<id>.stretch` (m):

```text
stretch = geo − mat         die Länge des Abschnitts abzüglich seines ungedehnten Riemens; T = EA · stretch / mat (+ Dämpfung)
starres Modell: stretch = geo − geo / (1 + P / EA) = geo · P / (EA + P), tension = P
```

In Ruhe ohne Last hat jeder Abschnitt die Vorspannung P und die Dehnung geo · P / (EA + P). Gegen die Schwerkraft gehalten, tragen die Abschnitte das Gewicht: an der Einzelachse T₂ − T₁ = m g sin(Steigung); am T-Portal, dessen Z-Achse in der Schleife des Abschnitts 2 hängt, 2 T₂ − T₁ − T₃ = m_z g und T₁ = T₃. Die Ansicht zeichnet Kraft (mit der Vorspannung als gestrichelter Linie) und Dehnung (mm) je Abschnitt über das Fenster der Oszilloskope und eine Tabelle der neuesten Abtastung mit `ratings.belt_max_tension_n` und dem Anteil davon.

**Farbe.** Die `scene` jeder Maschine färbt die Streifen eines Abschnitts nach h = (T − P) / P, auf ±1 begrenzt, aus denselben Kräften wie die Signale. Die 3D-Ansicht verschiebt die eigene Farbe des Riemens über 0 um h nach Rot (rot bei T = 2 P) und darunter nach Blau (blau bei T = 0, schlaff). Die Ansicht zeichnet diese Skala als ihre Legende.

### Effektvergleich

`compare_effect(entry, cfg, effect)` kopiert die Konfiguration zweimal, setzt `effects.<effect>` in der einen auf true und in der anderen auf false und fährt jede auf einer eigenen Simulation (zwei Threads) durch den konfigurierten Zyklus. Wie in `analyse_cycle` ist der zweite Durchlauf der gemessene: Jedes Signal wird einmal je Millisekunde behalten, die Zeit ab dem Anfang dieses Durchlaufs gezählt. `Comparison::difference(i)` ist die Spitze von |ein − aus| und der Effektivwert von ein − aus des Signals i über die Zeilen, die beide Läufe haben; wo der Effekt die Zeiten ändert (Überschleifen, Input Shaping), wird der Rest des längeren Durchlaufs nicht verglichen. Eine Konfiguration unterscheidet sich im Vergleich mit sich selbst in nichts (die Simulation ist deterministisch).

Bei gleichbleibender Geschwindigkeit ist der Unterschied eines Reibungseffekts die Reibkraft durch den Antriebsstrang: Führungsreibung ein gegen aus ändert das Motormoment um r / i · (λ F_c + b v) / η an einem Motor, der sein Getriebe treibt (× η an einem zurückgetriebenen); am T-Portal trägt jeder Motor die Hälfte (r / (2 i)), plus oder minus die Kraft, die die Borsten der Z-Führung halten, während Z stillsteht.

## Anpassung

Quelle: [`identify.rs`](../../crates/sim-components/src/identify.rs), [`trace.rs`](../../crates/sim-components/src/trace.rs).

**Nachfahren.** Die Lagesollwerte der Motoren aus der Aufzeichnung werden durch die direkte Transformation zu Werkzeuglagen und laufen als Trajektorie. Jede Zeile wird eine Zeile früher befohlen, weil ein Lauf eine Zeile schreibt, bevor er den Schritt zu dieser Zeit rechnet. Die eigene Steuerung des Simulators macht aus den Lagen die Drehzahl- und Momentenvorsteuerung. Die Simulation beginnt mit dem eigenen Zustand der Aufzeichnung: in Ruhe bei p0 − v0 T / 2 (p0 die Solllage der ersten Zeile, v0 deren gemessene Geschwindigkeit in Werkzeugeinheiten), sie läuft längs p0 − v0 T / 2 + v0 T (2,5 u⁴ − 3 u⁵ + u⁶) an, u = t / T, ein glatter Übergang der Geschwindigkeit ohne Beschleunigung an beiden Enden, über T = max(0,25 s, 1,875 |v0| / (a_max / 4)) je Achse, und erreicht p0 mit v0 eine Zeile vor der ersten; ab dort werden die Zeilen aufgezeichnet. Der Anlauf beginnt mit dem Sollwert, den die Maschine dort in Ruhe hat (dem ihrer Motoren, um eine Durchsenkung vom Werkzeug entfernt), und baut diesen Unterschied längs eines glatten Übergangs ab. Eine Aufzeichnung, die in Ruhe beginnt, wo die Maschine der Konfiguration in Ruhe steht (die Sollwerte ihrer Antriebe die der ersten Zeile, auf einen Geberschritt genau, wie in einer Aufzeichnung, die ein Lauf der Konfiguration oder ein Antrieb in ganzen Geberschritten schrieb), fährt keinen Anlauf: Das Nachfahren beginnt mit diesem Zustand, Zeile 0 die ruhende Maschine. Hinter der letzten Zeile führen zwei Punkte die Bewegung mit Geschwindigkeit und Beschleunigung der letzten Zeilen fort, bevor sie anhält, nicht aufgezeichnet.

**Reibung über den Gleitwert hinaus** (`identify::friction_details`, Zeilen von `fit`). Aus Kraft F, Geschwindigkeit v und Weg einer Achse, mit ihren starren Werten m, b, c (Coulomb), k (Konstante): die nach der letzten Bewegung in Ruhe gehaltene Kraft, das Mittel von F − k über das letzte Stück, dessen über 11 Zeilen gemittelte Geschwindigkeit innerhalb von 1 % der Höchstgeschwindigkeit um null liegt, nach dessen ersten 0,1 s; der Losbrechwert, das Mittel von sign(v) (F − m a − b v − k) über die Zeilen zwischen 1 und 5 % der Höchstgeschwindigkeit, deren Geschwindigkeit dem Betrag nach fällt und ihr Vorzeichen über das Fenster behält; die Steifigkeit im Vorgleiten, σ = c ln 2 / x0 mit x0 dem Weg ab dem Umkehrpunkt, bei dem sign(v_after) (F − m a − k) durch null geht, der Median über die Umkehrungen (Dahls Gesetz oben). Mittel mit dem Standardfehler von n Zeilen, um (1 + ρ) / (1 − ρ) für deren Korrelation ρ zur Nachbarzeile verbreitert; der Median mit dem 1,25-Fachen der Streuung der Umkehrungen durch die Wurzel ihrer Zahl. Dasselbe am nachgefahrenen Lauf, wie bei den starren Werten.

**Stufe 1, starre Werte.** Motormomente werden über die Transformation der Maschine zu Achskräften (Motorwinkel je Achsweg; auf beiden Seiten dieselbe Leistung), die Anpassung arbeitet also auch dort je Achse, wo jeder Motor jede Achse bewegt. Je Achse kleinste Quadrate von

```text
Kraft = Masse · Beschleunigung + viskos · Geschwindigkeit + coulomb · sign(Geschwindigkeit) + Konstante
```

Die Beschleunigung ist die zweite Differenz des Achswegs (die Lage eines Gebers ist weit weniger verrauscht als die abgeleitete Geschwindigkeit, und Rauschen auf einem Regressor zieht dessen Wert gegen null); Kraft, Geschwindigkeit und jede Spalte werden gleichermaßen mit einem Dreieck der halben Breite h geglättet (`identify::smoothing_span`, 40 ms, wo die Aufzeichnung es erlaubt), ebenso wie bei der Anpassung in den Koordinaten der Motoren. Zeilen unter 5 % der Höchstgeschwindigkeit oder deren Fenster eine Umkehr oder einen Stillstand enthält (eine Geschwindigkeit unter 1e-4 der höchsten), werden weggelassen. Eine während der Aufzeichnung aufgenommene oder abgelegte Nutzlast (gefunden wie bei der Anpassung in den Koordinaten der Motoren) fügt je Sprung eine Spalte hinzu, die Kraft der Nutzlast auf die Achse ab dem Sprung. Dieselbe Schätzung läuft an der Aufzeichnung und an der eigenen Simulation der Konfiguration mit deren Sollwerten, über die Zeilen, die beide nehmen, und auf den Spalten der Aufzeichnung; was die einfache Schätzung falsch macht (Getriebeverluste, die mit dem Moment wachsen, lastabhängige Reibung), macht sie auf beiden Seiten falsch, der Unterschied ist also das, um was die Konfiguration danebenliegt. Ihre Standardfehler sind die dieses Unterschieds: die Varianz des Rauschens aus dem Residuum von (Aufzeichnung − Nachfahren), Σ (r_trace − r_replay)² / (N − m · per) · per, wobei per ≈ 1,5 h Zeilen als eine Messung zählen und jeder der m angepassten Werte Freiheitsgrade im Umfang von per Zeilen nimmt; mindestens 0,001 des eigenen Residuums der Aufzeichnung, der Untergrenze, auf die ein Nachfahren des eigenen Laufs der Konfiguration ohne Rauschen sonst fiele. An der eigenen Aufzeichnung der Konfiguration mit Rauschen decken die Bänder es ab (Standardabweichung von (angepasst − Konfiguration) / Fehler 0,88 bis 1,15 über 80 Startwerte); an einer Maschine, die von der Konfiguration abweicht, vermischt das starre Modell die Änderungen ein wenig (an der Einzelachse zeigen sich 1,5 kg mehr Masse als 1,57 kg), was ein zweiter Durchgang mit korrigierter Konfiguration herausnimmt. Dieselben Fehler in den Koordinaten der Motoren.

**Stufe 2, Resonanz.** In einem Gleitsinus vom Motormoment zur Motordrehzahl zeigt sich die am Riemen schwingende Last als Senke. Verstärkung mal Frequenz ist bei einer reinen Trägheit konstant; die Flanken der Senke sind, wo das die doppelte Leistung des tiefsten Punkts hat. Frequenz = geometrisches Mittel der beiden Flanken; Dämpfungsgrad = (obere − untere) / (2 · Frequenz); Frequenzfehler = halber Abstand der Punkte des Gleitsinus dort. Der Gleitsinus der Konfiguration läuft bis zum Faktor √2 über den gemessenen Bereich hinaus, damit eine Senke nahe dessen Ende beide Flanken behält. Welche der Senken der Konfiguration die gemessene Eigenform ist, sagt, wie sie sich mit der Steifigkeit verschieben (`fit_sweep`): Die Konfiguration wird mit einem um 1,1 erhöhten `belt.stiffness_ea_n` noch einmal durchfahren (`STIFFNESS_PROBE`), und jede Senke, der Senke derselben Eigenform in der Probe zugeordnet (der nächsten, innerhalb eines Faktors 1,2), gibt ihren Exponenten s in f ∝ k^s, s = ln(f_probe / f) / ln 1,1: 1/2 bei einer Eigenform, die der Riemen allein trägt, weniger bei einer, an der er beteiligt ist, 0 bei einer, die er nicht trägt. Jede Senke mit s ≥ 1/4 wird als die gemessene probiert: Die Steifigkeit, die sie auf die gemessene Frequenz legt, verschiebt jede Senke mit ihrem eigenen Exponenten, und genommen wird die Senke, deren verschobene Senken die gemessenen am besten treffen (die Summe der logarithmischen Abstände, jede gemessene Senke zur nächsten verschobenen und jede verschobene innerhalb des gemessenen Bereichs zur nächsten gemessenen; bei gleichen Summen die nähere). Der Faktor wird dann gefunden, indem die Konfiguration damit durchfahren wird: eine Sekante auf ln f über ln k aus der eigenen Senke der Konfiguration und der der Probe, höchstens vier weitere Gleitsinus (`SECANT_STEPS`), die Senke jedes Schritts die, die am nächsten dort liegt, wo die Sekante sie hinlegt (innerhalb eines Faktors 1,2), da sich eine Eigenform, an der der Riemen nur beteiligt ist, über einen weiten Bereich nicht wie sqrt(k) verschiebt. Sein Fehler ist der der gemessenen Frequenz, Faktor · (Fehler / f) / s, mit s der Sehne von der Lösung zum nächsten durchfahrenen Punkt, der mindestens den Schritt der Probe entfernt ist. Ohne eine Senke mit s ≥ 1/4 oder ohne `belt.stiffness_ea_n` in der Konfiguration die in der Frequenz nächste Senke mit dem reinen Riemengesetz, (gemessene / konfigurierte Frequenz)².

## Pneumatikzylinder

Quelle: [`pneumatic.rs`](../../crates/sim-components/src/pneumatic.rs). Eine Maschinendatei hängt einen mit einem Knoten
`[[machine.cylinder]]` an ([Maschinendateien](maschinendateien.md)). An einem Schaltventil ist der Zylinder keine
Werkzeugachse: Der Zyklus steuert sein Ventil und wartet auf seine Endlagensensoren (`valves` und `wait` in
`[[cycle.segment]]`, siehe [config-reference.md](../config-reference.md)). Seine Zustände folgen auf die der Maschine: Kolbenposition x (0 eingefahren, s
ausgefahren) und Geschwindigkeit v und je Kammer die Masse m und die innere Energie U der Luft, dann laufende Summen für die Bilanzen.

**Kammern.** Deckelseite 1 (Fläche A1 = π D²/4), Stangenseite 2 (A2 = A1 − π d²/4), jede ein Kontrollvolumen eines idealen Gases
(R = 287,058 J/(kg K), κ = 1,4, c_p = κ R/(κ − 1)):

```text
V1 = V01 + A1 x,  V2 = V02 + A2 (s − x),  p = (κ − 1) U / V,  T = p V / (m R)
dm/dt = ṁ,   dU/dt = c_p T_in ṁ + α A (T_wall − T) − p dV/dt
```

T_in ist bei einströmender Luft die Temperatur des Anschlusses, bei ausströmender die der Kammer. **Thermische Annahme:**
adiabat mit Wärmeübergang zur Wand, `heat_transfer_w_k` = α A je Kammer. 0 ist der adiabate Grenzfall (die Luftfeder einer geschlossenen
Kammer hat den Exponenten κ); ein gegenüber dem Vorgang schneller Wärmeübergang (α A ≫ m c_v / t) ist der
isotherme Grenzfall (Exponent 1). Beide Grenzfälle sind an der Eigenfrequenz geprüft. Wand und Versorgung haben
`ambient_temperature_k`. An der Kolbendichtung vorbei geht Luft von der Kammer mit dem höheren Druck in die andere, ṁ = ρ0 C (p1 − p2) (`seal_leak_c_dm3_s_bar`, 0 bei einer dichten Dichtung), und nimmt c_p T der Kammer mit, die sie verlässt: Masse und Enthalpie der beiden Kammern ändern sich um gleiche, entgegengesetzte Beträge, die Energie des Gases ist also davor und danach dieselbe.

**Strömungselemente (ISO 6358).** Jeder Strömungsweg ist ein Leitwert C (m³/(s Pa), ANR; die Konfiguration gibt l/(s bar) an)
und ein kritisches Druckverhältnis b:

```text
ṁ = C p_up ρ0 sqrt(T0 / T_up) ψ(r),  r = p_down / p_up,  ρ0 = 1.185 kg/m³, T0 = 293.15 K (ANR, ISO 8778)
ψ = 1 bei r ≤ b (überkritisch),  ψ = sqrt(1 − ((r − b) / (1 − b))²) darüber
```

Die letzten 0,5 % von r vor 1 sind eine Gerade durch null (die Steigung der Wurzel ist dort unendlich, was kein fester Schritt
integriert; eine Vereinfachung, siehe unten). Elemente in Reihe werden zu C = (Σ C_i⁻³)^(−1/3) und 1 − b = C² Σ (1 − b_i)/C_i² zusammengefasst:
die Kubikregel für die überkritische Strömung, und b so, dass sich bei kleinen Druckabfällen (wo das elliptische Gesetz Δp ∝ ṁ² (1 − b)/C² ist)
die Abfälle addieren.

**Ventil und Wege.** Ein 5/2-Wegeventil (oder ein 5/3-Wegeventil mit gesperrter Mittelstellung) schaltet `valve_switch_time_s`, nachdem sich sein Befehl
ändert; beim Ausfahren liegt Kammer 1 an der Versorgung (`supply_pressure_bar` Überdruck plus Umgebung) und Kammer 2 an der Abluft
(Umgebung), beim Einfahren umgekehrt. In eine Kammer strömende Luft geht durch Ventil und Schlauch (die Rückschlagventile der Drosseln und
Dämpfungen offen); aus ihr strömende durch Ventil, Schlauch und ihre Abluftdrossel (`throttle_extend_*` am Anschluss der Stangenseite,
`throttle_retract_*` an dem der Deckelseite). Innerhalb von `cushion_length_m` vor ihrem Ende (effects.cylinder_cushion) schließt der
Dämpfungszapfen die Hauptbohrung, und die Kammer entlüftet allein durch Ventil, Schlauch und die Dämpfungsschraube, über den
ersten Millimeter eingeblendet.

**Kolben.**

```text
(m + payload) dv/dt = p1 A1 − p2 A2 − p_atm (A1 − A2) − F_load − (m + payload) g sin(incline) − F_seal + F_stop
F_seal = (F_c + k_p p̄_g) (1 + (r_s − 1) exp(−(v/v_s)²)) tanh(v / v_ε) + b v      (effects.cylinder_friction)
```

p̄_g ist der mittlere Überdruck der Kammern (`friction_coulomb_n_bar` je bar), r_s das Losbrechverhältnis, v_s die
Stribeck-Geschwindigkeit, v_ε die Glättung; eine Stribeckkurve statt der LuGre-Borsten der Führungen, deren Borstensteifigkeit
bei den Geschwindigkeiten eines Zylinders ohne Gewinn einen steifen Zustand hinzufügte. F_stop ist `mech::HardStop` mit den eigenen
`stop_stiffness_n_m` und `stop_damping_n_s_m` des Zylinders (den elastischen Puffern), immer ein. Die Nutzlast sitzt auf der Stange, solange
der Greifer sie hält (effects.payload).

**Was er meldet** (`cylinder.<id>.*`): Position, Geschwindigkeit, beide Drücke (absolut) und Temperaturen, den Ventilschieber, die beiden
Endlagensensoren (ein, sobald der Kolben `sensor_delay_s` lang innerhalb von `sensor_band_m` am Ende war), den Durchfluss der Versorgung und
die bezogene Luft in Normlitern (ANR), die Luft des letzten Doppelhubs (zwischen zwei Schaltungen auf Ausfahren), die Energie des
Kompressors dafür (`compressor_energy_kwh_m3`), die letzten Hubzeiten hin und zurück (vom Schalten des Schiebers bis
in das Sensorband), die Geschwindigkeit und die Bewegungsenergie beim Eintritt in die Dämpfung (ohne Dämpfung am Endanschlag), die
Geschwindigkeit am Endanschlag, das Zurückprallen von ihm und die Einschwingzeit (bis der Kolben das Sensorband zuletzt verließ) und
den Lastfaktor. Prüfungen: `cushion-energy` (die höchste Bewegungsenergie beim Eintritt in die Dämpfung gegen
`rated_cushion_energy_j`) und `load-factor` (die Kraft, gegen die der Zylinder arbeitet, Last und Gewicht, durch p_g A1
beim Ausfahren oder p_g A2 beim Einfahren, das Ungünstigere, gegen `load_factor_limit`, nach der üblichen Regel 0,7).

**Das Mitfahren** (`effects.cylinder_reaction`, `Ride` in [`pneumatic/servo.rs`](../../crates/sim-components/src/pneumatic/servo.rs)).
Die bewegte Masse m gehört zu den Massen des Körpers, der den Zylinder trägt. Ein Zylinder längs einer linearen Achse, die ihn
trägt (schräg zu ihr: mit dem Kosinus), oder auf einem nachgiebigen Grund spürt die Beschleunigung seines Trägers längs seines
Hubs, −m A, und drückt den Träger mit der Geschwindigkeitsänderung seines Kolbens gegen ihn zurück, −m dv/dt. Beide werden genommen, wie der
letzte Grundschritt sie hinterließ, 62,5 µs zu spät, über einen Lauf ist also jeder Impuls genau m mal der Geschwindigkeitsänderung. Die Arbeit geht
durch die Bilanzzeile `power.cylinder_reaction`. Von Hand: Eine Stange von 0,5 kg, die an einem freien Schlitten von zusammen 11,147 kg 100 mm
ausfährt, schiebt ihn 4,486 mm zurück (`a_cylinder_along_its_carriage_pushes_it_back`). Ein nachgiebiger Grund nimmt den Druck längs des
ganzen Hubs auf, auch beim Kippen und auch dort, wo keine Werkzeugachse längs liegt (`Machine::base_ride`): 2,5 kg bei 0,3 m/s geben dem Gestell unter einem
Z-Zylinder 0,75 N s (`a_servo_pneumatic_axis_pushes_the_frame_that_carries_it`); die Zeile enthält diese Arbeit nur, wo der Grund
in der Bilanz steht (`effects.base_reaction`). Auf einer Drehachse oder auf einer Maschine, die am Werkzeug keine Kraft annimmt,
wird ein Zylinder abgelehnt.

**Energie.** Der Zylinder ist ein offenes System: `Machine::energy` und die Energieansicht lassen ihn weg. Seine eigene Bilanz: Die
Änderung von U1 + U2 + ½ m v² + (m g sin + F_load + p_atm (A1 − A2)) x + den Federn der Anschläge ist gleich der Enthalpie aus der
Versorgung abzüglich der an die Abluft, plus die Wärme aus der Wand, abzüglich der Arbeit der Dichtungen und der Dämpfer der Anschläge, jede
als Zustand integriert.

**Schritt.** Das Modell ist steif, wo eine Kammer klein ist: Das gerade Ende des Strömungsgesetzes, die Luftfeder des Totvolumens,
die Anschläge, die Glättung der Dichtung und der Wärmeübergang geben je eine Rate; ein Zylinder, dessen größte Rate mal dem
Teilschritt des Integrators (`sim.dt_s / sim.substeps`) 2 übersteigt, wird mit `error-cylinder-unstable` abgelehnt, das die Rate
und den größten Teilschritt nennt, der reichte (RK4 ist bis 2,8 stabil). Nicht modelliert: der Schieberweg eines Schaltventils (es schaltet nach seiner Verzögerung sofort), die Dynamik der Schläuche (ein Schlauch ist ein
Strömungselement; sein Volumen gehört in die Totvolumen), ein Zylinder auf einer Drehachse.

## Servopneumatik

Quelle: [`pneumatic/servo.rs`](../../crates/sim-components/src/pneumatic/servo.rs). Ein Proportionalventil an der Stelle des
schaltenden und, mit `tool_axis = true` im Knoten, ein Lageregler darauf, der den Zylinder zu einer Achse des
Werkzeugs macht: Er folgt zusammen mit den Servoachsen dem Sollwert des Zyklus, einer Bahn oder eines Programms, an jeder Stelle seines Hubs.

**Das Ventil** (`valve = "proportional"`), ein 5/3-Schieber mit vier Steuerkanten. Seine Lage y (−1 bis 1 seines Wegs)
folgt dem Befehl u, der zuerst ein Spiel von der Breite `valve_hysteresis` durchläuft, als Glied zweiter Ordnung:

```text
y'' = ω² (u − y) − 2 ζ ω y',   ω = 2π f / sqrt(1 − 2ζ² + sqrt(1 + (1 − 2ζ²)²)),   f die Frequenz bei −3 dB
o(y) = (y − l) / (1 − l), begrenzt auf 0 … 1,   l = valve_overlap
```

Die Versorgung zur Kolbenseite und die Stangenseite zur Abluft öffnen mit o(y), die beiden anderen Kanten mit o(−y); der Leitwert einer Kante ist o C, in
Reihe mit dem Schlauch und auf dem Weg hinaus mit der Drossel oder der Bohrung der Dämpfung. Mit einer Unterdeckung (l unter 0) sind alle vier Kanten
in der Mitte um |l| / (1 + |l|) offen, und Luft läuft geradewegs durch. Von Hand bei 95 Hz und ζ = 0,7: ω = 590,96 1/s; eine
Kante halb offen, C 1,65 in Reihe mit einem Schlauch von 3,0: 0,8194 l/(s bar)
(`a_proportional_valve_meters_by_its_spool_s_place`).

**Der Regler** tastet die Lage des Kolbens und die Drücke beider Kammern alle `control_cycle_s` ab; was er ausrechnet, wirkt einen
Takt später. Auf seinen Luftfedern hat der Kolben die Frequenz

```text
ω0² = κ (p1 A1² / V1 + p2 A2² / V2) / m
```

31,4 Hz bei 0,5 kg in Hubmitte eines DSBC-32-100, 14 Hz bei 2,5 kg, fast ohne Dämpfung. Der Regler verlangt den Ruck

```text
j = j_soll + k2 (a_soll − a) + k1 (v_soll − v) + k0 (x_soll − x)
k0 = ωc ω0²,  k1 = ω0² + 2 ζc ω0 ωc,  k2 = 2 ζc ω0 + ωc,   ωc = 2π loop_frequency_hz,  ζc = loop_damping
```

der die Pole auf (s + ωc)(s² + 2 ζc ω0 s + ω0²) legt: Er lässt dem Kolben seine Frequenz und gibt ihm Dämpfung. Dann
öffnet er das Ventil um das, was diesen Ruck bei den gemessenen Drücken und der gemessenen Lage gibt, die Verstärkungen folgen also dem Hub. a ist
die Druckkraft durch die Masse (die Rückführung des Differenzdrucks), abzüglich ihres Mittels über 5/ωc, da eine gleichmäßige Reibkraft
keine Beschleunigung ist. Innerhalb von `standstill_window_m` um einen ruhenden Sollwert bleibt das Ventil in seiner Mitte, damit die Reibung
es nicht hin und her pendeln lässt.

**Prüfungen.** `cylinder-following` (der größte Abstand vom Sollwert), `cylinder-accuracy` (der größte, sobald der Sollwert
`settle_time_s` lang geruht hat), `cylinder-valve` (die größte Öffnung, die der Regler verlangte) und `cylinder-stability`: die Spitze von
|1 / (1 + L)| über Frequenz und Hub, L der am Befehl des Ventils aufgeschnittene Kreis, mit dem Nacheilen des Ventils, den Filtern, der
Verzögerung und dem Halten des Takts (1,5 Takte) darin. Eine Spitze von 2 lässt mindestens 6 dB Amplitudenreserve und 29° Phasenreserve; ein
Kreis, dessen Nyquist-Kurve −1 umschließt, ist instabil und wird als 1000 gemeldet. Die Signale `gain_margin` und
`phase_margin` sind die ungünstigsten über den Hub. An `machines/servo-pneumatic-axis.toml`: 3,1 mm von 10, 0,35 mm von 0,5, 0,16 von 0,9
und 1,75 von 2. Bei einer verlangten Dämpfung von 1,5 ist das Ventil zu langsam, die Prüfung meldet 1000, und der simulierte Kolben folgt
5,5 mm dahinter und ruht 0,78 mm daneben, außerhalb der 0,5 mm (`a_servo_pneumatic_axis_follows_its_setpoint_and_its_margins_tell_when_it_cannot`).

Nicht modelliert: Strömungskräfte am Schieber, eine Drift des Nullpunkts des Ventils, das Rauschen der Drucksensoren und die Laufzeit der Schläuche
(bei 0,5 m etwa 1,5 ms).

## Hydraulikzylinder

Quelle: [`pneumatic/oil.rs`](../../crates/sim-components/src/pneumatic/oil.rs). Ein `[[machine.cylinder]]`, in dessen Tabelle
`medium = "oil"` steht: Kolben, Dichtungen, Anschläge, Rückwirkung, Schieber des Proportionalventils und Lageregler sind die der
beiden Abschnitte darüber; in den Kammern ist Öl mit einem Anteil a mitgeführter Luft, und die Versorgung ist ein eigenes Aggregat.

```text
v(p) = (1 − a)(1 − (p − pa)/E0) + a (pa/p)^(1/n)
E(p) = v / ((1 − a)/E0 + a (pa/p)^(1/n) / (n p))
dp/dt = E/V (q v(p) − dV/dt)
ω0² = (E1 A1²/V1 + E2 A2²/V2) / m
q = o Q_N Δp / (sqrt(Δp_N) (Δp² + p_l²)^(1/4))
(V_g/(n p_s) + V_o/E) dp_s/dt = v (q_Pumpe − q_DBV − q_Ventil),   V_g = V_a (p_0/p_s)^(1/n)
```

**Das Öl.** v ist, was ein Volumen von 1 beim Umgebungsdruck pa bei p einnimmt, E sein Kompressionsmodul aus der Nachgiebigkeit der
Flüssigkeit (`bulk_modulus_pa` = E0) und der Blasen (`entrained_air_share`, `gas_exponent`; `effects.cylinder_entrained_air`). Keine
Luft löst sich, das ist die weiche Seite. Von Hand bei 50 bar mit 0,5 % Luft: 1,490 GPa von 1,6
(`air_in_the_oil_softens_it_by_the_hand_calculated_amount`). Unter 0,05 bar bleibt E, wie es dort ist: Die Blasen füllen, was
der Kolben leer lässt (Kavitation).

**Der Kolben auf seinem Öl** schwingt mit ω0; bei gleichen Flächen in Hubmitte ist das sqrt(4 E A²/(V m)), V beide Kammern zusammen:
120,5 Hz bei 50 kg an 40 mm Kolben mit 0,35 l (`the_piston_rings_at_the_hydraulic_natural_frequency`). Der Lageregler ist der der
„Servopneumatik“, mit diesem ω0 und, je Anteil der Ventilöffnung, der Verstärkung des Öls.

**Das Ventil.** Jede Kante folgt der Wurzel ihres Druckabfalls vom Nennvolumenstrom des Datenblatts aus (`valve_flow_l_min` bei
`valve_flow_drop_bar` je Kante), laminar unter `valve_laminar_bar`. Die Kanten der Stangenseite haben davon den Anteil
`valve_rod_share`: Bei gleichen Kanten saugt eine hängende Last die Kolbenseite eines 2:1-Zylinders leer. Ein ganz offenes
Ventil bewegt den Kolben mit k sqrt((p_s A1 − F)/(A1³ + A2³/s²)) (`a_loaded_piston_runs_at_the_hand_calculated_speed`). Etwas
Unterdeckung ist die Leckage des Schiebers, `seal_leak_l_min_bar` eine laminare Leckage am Kolben vorbei.

**Die Versorgung** (`effects.cylinder_supply_dynamics`; aus steht sie auf ihrem Sollwert): Eine druckgeregelte Pumpe fördert voll bis
`supply_pressure_bar` und nichts mehr `pump_band_bar` darüber, um `pump_lag_s` verzögert; das Gas des Speichers ist polytrop; das
Druckbegrenzungsventil öffnet im Verhältnis zum Druck über `relief_pressure_bar`.

**Energie.** Öl vom Strom q trägt q (w + p v), w seine elastische Energie; jede Drosselung macht aus dem Unterschied Wärme. Die Arbeit
der Pumpe ist die Änderung dessen, was Kammern, Speicher und Kolben gespeichert haben, die Wärme und die Arbeit der Dichtungen und
Anschläge, auf 1e-6 über einen Hub hin und zurück mit offenem Druckbegrenzungsventil
(`the_pump_s_work_is_stored_throttled_or_rubbed_away`).

**Prüfungen** neben den vieren des Lagereglers und `load-factor`: `cylinder-pressure` (der höhere Kammerdruck gegen
`rated_pressure_bar`), `cylinder-speed` (gegen `rated_speed_m_s` der Dichtungen), `cylinder-supply` (wie weit die Versorgung unter
ihren Sollwert einbricht), `cylinder-suction` (wie weit eine Kammer unter den Umgebungsdruck fällt, wo das Öl Luft abgibt) und
`cylinder-buckling` (die Kraft auf die Stange zu Eulers Last π² E I/l², l `buckling_length_m`). An `machines/hydraulic-axis.toml`:
91,8 von 161 bar, 0,33 von 1 m/s, kein Einbruch, kein Unterdruck; ω0 27 bis 36 Hz, Empfindlichkeitsspitze 1,34, 0,28 mm dahinter,
0,14 mm in Ruhe.

Nicht modelliert: Temperatur und Zähigkeit des Öls, Druckwellen in den Leitungen (ihr Volumen gehört in die Totvolumen),
Strömungskräfte am Schieber, ein Tank unter Druck.

## Bekannte Vereinfachungen

Jede Stelle, an der der Code einen Kommentar `shortcut:` trägt (`git grep -n "shortcut:" -- crates catalog/tools tools`, 38 am 27. Dezember 2026), in den Rust-Crates, dem Python-Paket und drei Python-Werkzeugen außerhalb des Simulators (mit *Werkzeug* gekennzeichnet).

| Wo | Vereinfachung | Wann ausbauen |
| --- | --- | --- |
| [`sim-components/src/pneumatic.rs`](../../crates/sim-components/src/pneumatic.rs), Modul | Die letzten 0,5 % des Druckverhältnisses vor 1 im Strömungsgesetz der ISO 6358 sind eine Gerade durch null (`LINEAR`), nicht die Wurzel. | der laminare Bereich der ISO 6358-3, wenn ein Test gegen Messdaten die letzten 0,5 % eines Drucks braucht |
| [`sim-components/src/mech.rs`](../../crates/sim-components/src/mech.rs), `Lugre::eval` | Borsten, die sich schneller als `BRISTLE_RATE_MAX` einschwängen, schwingen sich mit dieser Rate ein, ihre Kraft so skaliert, dass das Gleiten weiterhin das Niveau nimmt | den Reibungszustand implizit rechnen, wenn je zählt, was Borsten innerhalb von 10 µs tun |
| [`sim-components/src/mech.rs`](../../crates/sim-components/src/mech.rs), `Buffer` | Ein Stoßdämpfer ist ein linearer Dämpfer mit Feder; die Kraft eines selbsteinstellenden bleibt näher an einer konstanten, die Spitze des linearen ist bei gleicher Energie bis zu doppelt so hoch | mit der Kraft über dem Hub vom Hersteller |
| [`sim-components/src/path/by_motors.rs`](../../crates/sim-components/src/path/by_motors.rs), `smoothed` | Die Durchläufe der Geschwindigkeitskurve enden bei einer Änderung von 1e-7 ihres Höchstwerts oder nach `CURVE_SWEEPS`; eine scharfe Senke konvergiert um etwa 1 % je Durchlauf | die Biegungen direkt lösen (eine Parabel um jede Senke), wenn die Senken einer Maschine mehr brauchen |
| [`sim-components/src/path/by_motors.rs`](../../crates/sim-components/src/path/by_motors.rs), `TIMED_BOTH_WAYS` | Eine Strecke von mehr als 100 Stücken zwischen zwei Halten wird nur als Kette geplant, wegen der Rechenzeit; eine aus verrundeten Ecken mit kurzen Geraden dazwischen kann Stück für Stück bis zu ein Fünftel schneller sein | Ketten an ihren langsamsten Stellen teilen, wenn lange Programme mit verrundeten Ecken es brauchen |
| [`sim-components/src/path/by_motors.rs`](../../crates/sim-components/src/path/by_motors.rs), `CHAIN_STEPS_MOST` | Eine Strecke von mehr als 2,5 Millionen Profiltakten zwischen zwei Halten (42 Minuten bei 1 ms) wird Stück für Stück geplant, jedes mit einer Beschleunigung von null an beiden Enden | Schritte, die bei gleichbleibender Geschwindigkeit wachsen, wenn Programme länger ohne Halt laufen |
| [`sim-components/src/path/pieces.rs`](../../crates/sim-components/src/path/pieces.rs), `CORNER_TRIES` | Bei Bahnen mit mehr als 100 Stücken werden weniger Eckentoleranzen unter der gegebenen versucht, über 800 keine; eine größere Toleranz kann dort also etwas langsamer sein | Jede Strecke zwischen zwei Halten für sich versuchen, wenn lange Programme es brauchen |
| [`sim-components/src/analysis/tally.rs`](../../crates/sim-components/src/analysis/tally.rs), `repeating_peak` | Wo das Überlastabbild des Antriebs im Durchlauf abschaltete, senkte der Antrieb seinen Strom, und das Abbild ist in seinem Anfang nicht mehr linear; die Spitze ist die des Durchlaufs, wie er lief, korrigiert, als wäre es das (sie liegt ohnehin auf oder über der Abschaltung) | — (das Prüfurteil fällt in beiden Fällen durch) |
| [`sim-components/src/analysis/life.rs`](../../crates/sim-components/src/analysis/life.rs), `life_modification_factor` | κ unter 0,1, wo ISO 281 keinen Beiwert gibt, wird als 0,1 genommen (a_ISO 0,1); über 4 als 4, wie es die Norm sagt | wenn eine Maschine ihre Lager so langsam mit so dünnem Schmierstoff betreibt |
| [`sim-components/src/chain.rs`](../../crates/sim-components/src/chain.rs), `add_balance` | Die eigene Federrate eines Gewichtsausgleichs steht nicht in den Eigenformen der gehaltenen Achsen (`coupled_modes`): einige N/mm neben den N/µm eines Antriebs | — |
| [`sim-core/src/balance.rs`](../../crates/sim-core/src/balance.rs), `with_weights` | Kein Impuls des Gestells von hier, wo ein Gegengewicht mitfährt oder an einem Hebel sitzt: Nur die Maschine weiß, wo es im Raum ist | — |
| [`sim-components/src/gripper.rs`](../../crates/sim-components/src/gripper.rs), Modul | Das Produkt, das kippen kann, hat kein eigenes Trägheitsmoment | es ergänzen, wenn hohe Teile schnell gedreht werden |
| [`sim-components/src/liquid.rs`](../../crates/sim-components/src/liquid.rs), `Watch` | Was die Flüssigkeit spürte, wird jede Millisekunde behalten, je 32 Byte | ausdünnen, wenn Bahnen von Stunden Flüssigkeit tragen |
| [`sim-components/src/line.rs`](../../crates/sim-components/src/line.rs), der Schritt der vollständigen Simulation | Benachbarte Maschinen werden alle 5 ms betrachtet, bei den Geschwindigkeiten dieser Maschinen einige Millimeter auseinander | jede Millisekunde, wo eine Berührung zeitlich genau bestimmt werden muss |
| [`sim-components/src/route.rs`](../../crates/sim-components/src/route.rs), der Wegsucher | Eine Achse ohne Bereich wird durch 1e-12 geteilt, nicht durch 0; sie kann sich nicht bewegen, der Einheitswürfel ist dort also flach | — |
| [`sim-components/src/dxf.rs`](../../crates/sim-components/src/dxf.rs), `MOST_EDGES` | Verbinden und Ordnen vergleichen jede Kante mit jeder anderen, eine Sekunde bei 20.000 Kanten, der Obergrenze | ein Raster der Enden |
| [`sim-components/src/catalog.rs`](../../crates/sim-components/src/catalog.rs), `motor_data` | Bei einem Hersteller, der keine Stillstandswerte druckt (Yaskawa, Mitsubishi), stehen seine Bemessungswerte dafür, bei einem, der kein Bemessungsmoment druckt (SEW CMP), sein Stillstandsmoment: bei Drehzahl einige Prozent zu viel | mit den Bemessungsdaten der Hersteller |
| [`sim-components/src/catalog.rs`](../../crates/sim-components/src/catalog.rs), `apply_drive` | Die Hersteller veröffentlichen keinen Grundlaststrom; der Anteil des S210 am Bemessungsstrom steht dafür | mit veröffentlichten Grundlastströmen |
| [`sim-components/src/catalog.rs`](../../crates/sim-components/src/catalog.rs), `motor_config` | Teile je Motor behalten die Taktzeiten, den Startwert des Rauschens und den Zwischenkreis des gemeinsamen `[drive]` | wenn die Antriebe einer Maschine verschiedene Takte brauchen |
| [`sim-components/src/catalog/mechanics.rs`](../../crates/sim-components/src/catalog/mechanics.rs), `fitting` | Für einen Flansch wird eine Adapterplatte angenommen, und die Länge der Welle wird nicht geprüft | mit den motorspezifischen Adapterlisten der Hersteller (ihren Konfiguratoren) |
| [`sim-components/src/charts.rs`](../../crates/sim-components/src/charts.rs), `torque_speed` | Keine S3-Linie im Drehmoment-Drehzahl-Diagramm: Kein Katalog, den der Simulator liest, gibt S3-Daten an | mit diesen Daten |
| [`sim-components/src/drive.rs`](../../crates/sim-components/src/drive.rs), `flux` | Der Rotor hat keine eigene Temperatur | ihm einen Knoten geben, wenn die Erwärmung der Magnete durch Wirbelströme zählt |
| [`sim-components/src/report.rs`](../../crates/sim-components/src/report.rs), `width` | Fette Schrift wird 6 % breiter genommen; die Maße der fetten Schrift stehen nicht in der Tabelle | wenn eine fette Spalte je genau passen muss |
| [`machine-t-gantry/src/lib.rs`](../../crates/machine-t-gantry/src/lib.rs), die Kräfte der Abschnitte | In einem gerissenen Riemenabschnitt bewegt sich die Masse des Riemens weiterhin wie zuvor mit den Scheiben und dem Wagen | — |
| [`machine-joint-kit/src/arm.rs`](../../crates/machine-joint-kit/src/arm.rs), `dynamics` | Ohne die Nutzlast tragen die Gelenke des Pendelns eine eigene Einheitsträgheit, vom Arm getrennt, damit sie lösbar bleiben | sie weglassen, wenn die Nutzlast geht, und wieder hinzufügen, wenn sie kommt |
| [`machine-joint-kit/src/planar.rs`](../../crates/machine-joint-kit/src/planar.rs), die Neigung, bei der eine Kante aufsetzt | Ein Läufer des Planarmotors setzt in jeder Höhe bei derselben Neigung auf, der am größten Spalt | eine Berührung der vier Ecken, wenn das Aufsetzen eines Läufers simuliert werden soll |
| [`machine-joint-kit/src/conveyor.rs`](../../crates/machine-joint-kit/src/conveyor.rs), die Trommel eines Gurtförderers kurz vor dem Rutschen | Die Trommel überträgt höchstens 0,999 ihrer Grenze, da ein Schritt den Schlupf seines Anfangs nimmt | ein impliziter Schritt, wenn ein Tausendstel des Reibschlusses je zählt |
| [`sim-netlist/src/lib.rs`](../../crates/sim-netlist/src/lib.rs), `no_suite_configs` | Eine Maschinendatei bringt keine verlustfreien Konfigurationen für die Standardreihe mit; die Tests bauen ihre eigenen | — |
| [`sim-netlist/src/lib.rs`](../../crates/sim-netlist/src/lib.rs), `Cache` | Jeder verschiedene Text einer Maschinendatei bleibt für die Lebensdauer des Prozesses, etwa die Größe der Datei je Bearbeiten und erneutem Öffnen in der App | wenn eine Sitzung mit Hunderten von Änderungen es zeigt |
| [`sim-netlist/src/machine.rs`](../../crates/sim-netlist/src/machine.rs), `ConfigMachine::new` | Eine Achse ohne Führung blendet das Schleppen ihrer Energiekette unter 1 cm/s aus | der Achse eine Führung geben, um die Geschwindigkeit zu setzen |
| [`sim-app/src/schematic.rs`](../../crates/sim-app/src/schematic.rs), ein Test | Die neuen Knoten der Arten, die keine Datei in `machines/` hat (`linear_motor`, `worm`), werden nicht probiert | sobald eine Maschinendatei einen hat |
| [`sim-app/src/ui.rs`](../../crates/sim-app/src/ui.rs), `usage` | `dc-link-energy` wird beim Namen genannt, da ein Prüfurteil nicht sagt, wie es urteilt; an seiner Grenze hält der Chopper die Spannung, ein Anteil dort sagt also nur, dass der Widerstand übernommen hat | wenn Prüfurteile mitführen, wie sie urteilen |
| [`sim-app/src/ui.rs`](../../crates/sim-app/src/ui.rs), `concerns` | Die Lastfarben verlassen sich auf die Teilekennungen der Szene und darauf, dass das k-te „motor“, „gearbox“, „pulley“ das des Motors k ist | wenn die Maschine die Teile nennt, die jede Prüfung betrifft |
| [`sim-app/src/ui.rs`](../../crates/sim-app/src/ui.rs), `inspector` | Eine Beschriftung ist ihrem Teil nahe, wenn sie innerhalb von 0,2 m um dessen Mitte steht | Beschriftungen, die ihr Teil nennen, wenn eine Maschine sie weiter weg setzt |
| [`sim-py/src/lib.rs`](../../crates/sim-py/src/lib.rs), `PySim` | Ein Schritt hält den GIL von Python (ein Takt ist kurz) | ihn freigeben, wenn lange Schritte aus mehreren Threads gewünscht sind |
| [`sim-py/python/kinematics_sim/mcp.py`](../../crates/sim-py/python/kinematics_sim/mcp.py), `LIMITS` | Eine Zusammenfassung eines Abschnitts von `docs/overview.md`, von Hand gepflegt (das Wheel kann `docs/` nicht mitführen) | sie mit diesem Abschnitt aktualisieren |
| *Werkzeug* [`catalog/tools/cataloglib/pdfvec.py`](../../catalog/tools/cataloglib/pdfvec.py), Modul | Liest nur unverschlüsselte PDFs mit Flate- und Objektströmen, keine Bilder, keine Schriftdekodierung | eine PDF-Bibliothek, wenn ein Dokument mehr braucht |
| *Werkzeug* [`tools/cad/onshape_mass.py`](../../tools/cad/onshape_mass.py), Modul | Der Weg über die URL ist ungeprüft (keine Schlüssel), und ob der Trägheitstensor von Onshape auf den Schwerpunkt oder den Ursprung bezogen ist, ist offen (`--inertia-about`) | beides an einem Quader prüfen, sobald es Schlüssel gibt |
| *Werkzeug* [`tools/validation_dashboard.py`](../../tools/validation_dashboard.py), `outcomes` | Ein in zwei Crates definierter Testname bekommt die Ergebnisse beider Crates zusammen | — (die Quelllinks unterscheiden sie) |

## Weitere Vereinfachungen

Im Code nicht als `shortcut` gekennzeichnet, aber wissenswert. Die meisten stehen in den Abschnitten oben.

| Bereich | Vereinfachung |
| --- | --- |
| Motor | Eine Ersatzwicklung; mit `effects.field_weakening` (in den mitgelieferten Konfigurationen ein) die q-Achse eines d-q-Modells. Keine Stränge, keine PWM und keine Totzeit des Wechselrichters; die drehzahlabhängigen Verluste (`effects.iron_loss`) erwärmen den Motor nach der thermischen Aufteilung der Bemessungsdaten und bremsen die Welle um die Lücke des gedruckten Bemessungsmoments, für beide ein Exponent über der Drehzahl. Der d-Strom der Feldschwächung nimmt die ungesättigte Gegenspannung (eine Spannungsreserve bis zum Anteil der Sättigung). Schrittmotor und Asynchronmotor sind eigene Modelle |
| Antrieb | Verzögerungen sind ganze Takte; der Jitter des Feldbusses sind ganze Profiltakte, gleichverteilt, Telegramm für Telegramm unabhängig. Dieselben Einstellungen für jeden Antrieb. Die Filter sind allgemein, nicht die eines Herstellers |
| Stabilitätsreserven des Kreises | Ein steigender Durchgang durch die negative reelle Achse jenseits von −1, den kein fallender aufhebt (ein instabiler offener Kreis), wird nicht gezählt; die offenen Kreise der Servoregelung sind stabil |
| Wärme | Eine Wärmekapazität je Wicklung, Getriebe und Führung (`effects.part_heating`); keine Riementemperatur (der Riemen hat Umgebungstemperatur). Mit `effects.thermal_feedback` folgen Führungsreibung und Getriebeverluste den Temperaturen (ein Viskositätsgesetz für alle Schmierstoffe); ohne ihn sind `effects.temperature` zwei von Hand gesetzte Faktoren |
| Zwischenkreis | Einer je Antrieb oder einer für alle mit der Summe ihrer Kapazitäten; Rückspeisung ins Netz nur durch eine ideale Einspeisung mit einem Wirkungsgrad (`effects.regenerative_supply`); der Bremswiderstand erwärmt sich mit `effects.braking_resistor_heating` (an in den mitgelieferten Dateien); keine Kapazität der Einspeisung und kein Widerstand der Stromschiene; der Entladewiderstand zieht nur, solange die Antriebe gesperrt sind |
| Riemen | Masse auf die Scheiben konzentriert oder Trum für Trum summiert, wo sich die Trume anders über dem Boden bewegen (T-Portal, die Maschinendateien mit gekoppeltem Riemen und des Portals). Querschwingung der freien Trume nur als Frequenzen der ersten Eigenform, ohne Amplitude (`effects.belt_span_vibration`); Zahnsprung mit einem quasistatischen Gesetz des Aufsteigens und dem Gleiten des Riemens über einen sinusförmigen Kamm (`effects.belt_tooth_jump`); kein Verschleiß |
| Reibung | Führungslasten aus der befohlenen Beschleunigung einer verlustfreien starren Maschine, nicht aus der wirklichen. Momente auf einen Führungswagen nur am Linear-Delta, dessen Stangengelenke neben der Mitte der Führung stehen dürfen (`geometry.rod_joint_along_m` und Ähnliche) |
| Getriebe | Ein Wirkungsgrad der Zähne (mit `effects.gearbox_drag` fällt der Wirkungsgrad bei Teillast, mit der Drehzahl und in der Kälte; mit `effects.gearbox_mesh_friction` ist sein Verlust eine haftende Zahnreibung, nur in den elastischen Modellen); die Grenze der Reibung im Verhältnis zum Moment, das die Feder durchleitet, nicht zum Mittel aus Eingang und Ausgang; konstante Steifigkeit, außer mit `effects.gearbox_stiffness_curve`; harte Totzone |
| Gestell | Eine Eigenform, nur in X |
| Z-Achse | Starrer Körper, der sich auf einer nachgiebigen Führung neigt, nur in X |
| Halt | Kategorien 0, 1 und 2 ([Stopps](#halte)); Kategorie 2 bremst längs der Bewegungsrichtung, nicht längs einer gekrümmten Bahn, und ohne Ruckgrenze; die AUS3-Rampe ist eine Zeit ab der Bemessungsdrehzahl; keine sichere Momentenüberwachung über den Zeitgeber von SS1 hinaus |
| Bremsen | Eine Feder bis zum Bremsmoment, dann Rutschen mit diesem; kein Verschleiß. Einfall- und Lüftverzögerung eine für alle Bremsen einer Maschine (`effects.brake_delay`); während der Lüftverzögerung hält der Antrieb gegen die Bremse (die Bremsensteuerung eines Antriebs wartete darauf). Im starren Modell hält die Feder die ganze Maschine mit der für den Rotor gedachten Dämpfung |
| Zyklus | Die Masse der Nutzlast schaltet bei der Ankunft als Sprung oder steigt und fällt mit `effects.gripper_time` linear über die Zeit des Greifers (das Anschlagseil des Krans und das Pendeln des Gelenkarms weiterhin als Sprung, wenn er fertig ist), nicht mit der eigenen Steifigkeit der Backen oder der Auflage; die Zeiten des Greifers sind fest oder ein Vakuumaufbau erster Ordnung; Bewegung und Nachgiebigkeit des Greifers rechnet `effects.gripper_dynamics` (an nur in `machines/gripper-portal.toml`). Die Haltekraft des Saugers wird mit senkrechter Achse und seinem Vakuum am Schaltpunkt beurteilt. Eine pendelnde Nutzlast nur an den Gelenkmaschinen (`effects.payload_swing`) |
| Vorsteuerung | Starres Modell mit Trägheit und Schwerkraft, verlustfrei: Der Wirkungsgrad des Getriebes darauf gehört der Reibungsvorsteuerung oder bleibt, wenn diese aus ist, im Integrator. Die Reibungsvorsteuerung (eine aufgezeichnete Kennlinie oder die eigene Reibung der Maschine längs des Plans) ist ein, wo das Werkzeug damit besser folgt, anderswo aus ([Validierung](validierung.md#reibungsvorsteuerung-in-den-mitgelieferten-konfigurationen)) |

## Gewichtsausgleich

`effects.balancer` mit `[[balancer]]` (`sim_core::balance`). Jeder hat einen Weg c, der seiner Achse q folgt, die Energie ∫F dc und die
Kraft −F dc/dq auf die Achse:

| | c(q) | F(c) | vom Antrieb mitgetragen |
| --- | --- | --- | --- |
| Gegengewicht am Seil | −i q, seine Höhe gegen die Achse | m g | m i² |
| Gegengewicht an einem Hebel l | l sin(q − q₀) | m g | m l² |
| Gasfeder | wie weit sie eingeschoben ist | F₁ (1 + (x − 1) c / s) (T / 293,15 K) | – |
| Feder | wie weit sie ausgezogen ist | F₀ + k c | – |

An einem Drehgelenk steht eine Gasfeder oder Feder zwischen zwei Punkten im Abstand a und b vom Gelenk, L² = a² + b² − 2 a b cos(q − q₀).
Die Reibung F_f tanh(ċ / 0,01 m/s) dc/dq ist die Verlustzeile `power.balancer`. Ein Gegengewicht, das auf einer anderen Achse mitfährt, fügt seine Masse zu dem hinzu,
was diese Achse trägt, und koppelt mit einem Träger darunter: Der Träger bewegt den Schlitten mit m_z und das Gegengewicht mit −i m. Im
Impuls bewegt sich das Gegengewicht je Meter der Achse um i nach unten. Von Hand: 10 kg gehoben, 8 kg dagegen, 1:1, 5 m/s²:
2 · 9,80665 + 18 · 5 = 109,6 N statt 148,1 N. Eine Gasfeder von 80 N, Progression 1,3, nimmt über 0,2 m 18,4 J auf.

Weggelassen: die eigene Masse der Federn, Dehnung und Masse des Seils, die Enddämpfung einer Gasfeder und der langsame Verlust ihres Gases. Die Rate einer Feder
steht nicht in den Eigenformen, die die Reglereinstellung der Antriebe benutzt: einige N/mm neben den N/µm eines Antriebs. Auf einem nachgiebigen Grund nimmt eine Gelenkmaschine nur
ein Gegengewicht, das gerade neben ihr hängt. Die Fehler `balancer/lost` und `balancer/weak` lassen den Antrieb mit dem Gewicht allein.

## Wellenanbauten

Jedes `[[coupling]]` ist eine Masse m an der Motorwelle über eine Feder k und einen Dämpfer c am Radius r: m x'' = F - (was
an ihr wirkt), F = k (r φ - x) + c (r φ' - x'), und die Welle nimmt -F r auf. Ihre Eigenfrequenz bei gehaltenem Rotor ist
√(k / m) / 2π, an einem Rotor der Trägheit J √(k (1 / m + r² / J)) / 2π, und wo sie der Welle folgt, kommt m r² hinzu.

Die Borsten, der Generatorstrom und der Griff klingen nur auf ihren Endwert ab; sie werden mit ihrer Exponentialfunktion
integriert, genau bei fester Rate. Für den Rest teilt eine Schranke der schnellsten Rate, λ = (C + √(C² + 4 K)) / 2 mit K und C
als Summen aller Federn und Dämpfer über die Massen, die sie bewegen, den Schritt so, dass λ h ≤ 0,5 ist. Über 256 Teile
hinaus wird der Lauf abgelehnt.

Jeder Anbau führt Buch: Arbeit der Welle + Energie von außen = weitergegebene Energie + Verluste + gespeicherte
Energie. Ein Lauf, in dem er mehr als 5 % dessen gewinnt, was durch ihn ging, und 10 mJ, ist ein Fehler. Die beiden
Wärmeknoten nehmen jeden Verlust auf: C₁ T₁' = Σ P - G (T₁ - T₂), C₂ T₂' = G (T₁ - T₂) - H (T₂ - T_a). Mit
`effects.thermal_warm_start` beginnt der gemessene Durchlauf dort, wo sie sich wiederholen: Ein Durchlauf führt die Erwärmungen r
nach Φ r + g, Φ = exp(A t), also r = (I - Φ)⁻¹ g. Weggelassen ist die Federenergie, die eine mit der Temperatur
veränderliche Steifigkeit aufnimmt oder abgibt.

Verschleißtiefe (Archard): h' = K |F| (s |v| + |Δv|) / (H A), v die Geschwindigkeit, mit der die Flanken abrollen, s
`specific_sliding`, Δv die Rate, mit der der Eingriff nachgibt (Reibverschleiß). Schadenssumme (Miner): D' = (|F| / F_ref)^e |v| / (p N),
eine Last je Teilung p. `attachment-wear` und `attachment-damage` sind die mittlere Rate des gemessenen Durchlaufs mal
`ratings.required_life_h` gegen `max_wear_m` und `max_damage`; von mehreren Anbauten an einem Motor zählt der, der
seiner Grenze am nächsten ist. Der Verschleiß weitet das Zahnspiel innerhalb eines Laufs, nicht über die hochgerechnete Lebensdauer.

## Gestelle und Träger aus Profilen

`[stand]` (`stand.rs`): jeder Stab ein Euler-Bernoulli-Balken im Raum, in zwei geteilt; seine Biegung über die Enddrehungen gegen die
Sehne geschrieben, mit der Nachgiebigkeit L / (6 E I) [[2, −1], [−1, 2]] + diag(1/k₁, 1/k₂) von Balken und Ecken. Das Tragwerk wird durch seine statischen Formen (Guyan) auf die
sechs Koordinaten der Maschine reduziert und wird zu Steifigkeit und Masse des Grunds; seine Dämpfung hat in jeder Eigenform den Dämpfungsgrad
`stand.damping_ratio`. Exakt für Lasten durch die Maschine, die niedrigste Frequenz etwas zu hoch. Die Spannung ist
N/A + M/W an Enden und Mitten, das Eigengewicht des Gestells eingeschlossen. Schub macht einen Stab um 12 E I / (G A_v L²) weicher (Timoshenko),
A_v = A h / (b + h) für den Steg eines Rohrs. Knicken: [Festigkeit](#festigkeit).

Der Träger des Portals: Durchbiegung aus dem quasistatischen Durchhang plus der Eigenform, Spannung M/W der bewegten Last am Wagen plus das Eigengewicht des
Trägers.

## Festigkeit

Quelle: [`strength.rs`](../../crates/sim-components/src/strength.rs), für das Gestell [`stand.rs`](../../crates/sim-components/src/stand.rs)

`[strength]` legt Signale auf Stäbe, Schweißnähte und Schrauben. Sie werden über den Zyklus einmal je Millisekunde gelesen, wie für jede Prüfung einer Bemessung; ein
schnelleres Schwingen ist nicht im Kollektiv. Jede Prüfung ist ein Anteil dessen, was das Teil trägt, höchstens 1.

| Teil | Formel | Aus |
| --- | --- | --- |
| Stab, bezogene Schlankheit λ = √(A Re / N_cr), N_cr = π² E I / (K L)² | F_k = χ A Re, χ = 1 / (Φ + √(Φ² − λ²)) ≤ 1, Φ = (1 + α (λ − λ₀) + λ²) / 2; Anteil F S / F_k. Stahl: λ₀ = 0,2, α 0,13 / 0,21 / 0,34 / 0,49 / 0,76 für Linie a0 / a / b / c / d. Aluminium: Klasse A α = 0,20, λ₀ = 0,1, Klasse B 0,32, 0 | EN 1993-1-1:2005, 6.3.1.2, Tabellen 6.1 und 6.2; EN 1999-1-1:2007, 6.3.1.2, Tabelle 6.6 |
| Ermüdung: Schwingbreiten | Rainflow-Zählung des sich wiederholenden Zyklus, begonnen an seinem höchsten Punkt | ASTM E1049-85, 5.4.5 |
| Ermüdung: ertragene Lastspiele | Δσ_C / γ_Mf bei 2·10⁶; Normalspannung Neigung 3 bis 5·10⁶, 5 bis 10⁸, darüber keine; Schub Neigung 5 bis 10⁸ | EN 1993-1-9:2005, 7.1 |
| Ermüdung: Aluminium | dasselbe mit den eigenen Neigungen des Kerbfalls: m1 bis 5·10⁶, m2 bis 10⁸, darüber keine | EN 1999-1-3:2007, 6.2 |
| Ermüdung: Summe | D = Σ n / N, Normalspannung und Schub addiert | Palmgren und Miner; EN 1993-1-9, 8(3) |
| Vorspannkraft der Schraube | F_M = 0,9 R_p A_s / √(1 + 3 (3/2 d₂/d_s (P/(π d₂) + 1,155 µ_G))²), kleinste F_M / α_A − F_Z | VDI 2230 Blatt 1 |
| Spannung der Schraube | √(σ_z² + 3 (0,5 τ)²) / R_p, σ_z = (F_M + Φ F_A) / A_s | VDI 2230 Blatt 1 |
| Verbindung öffnet sich | (1 − Φ) F_A / F_V,min | VDI 2230 Blatt 1 |
| Verbindung rutscht | F_Q S / (q µ_T (F_V,min − (1 − Φ) F_A)) | VDI 2230 Blatt 1 |
| Ermüdung der Schraube | Φ ΔF_A / (2 A_s) gegen 0,85 (150 / d + 45) N/mm², vor dem Vergüten gerollt | VDI 2230 Blatt 1 |
| Gestell knickt | der kleinste Faktor a auf die höchsten Druckkräfte der Stäbe, bei dem K − a K_G singulär ist (geometrische Steifigkeit, zwei Elemente je Stab) | Lehrbuch |
| Stab weicht seitlich aus | M_cr = π / L √(E I_side G I_t) gegen seine höchste Biegung | Lehrbuch, gleiche Endmomente |

- `curve = "iiw"` geht mit der Neigung 3 (Schub 5) ohne Knick weiter. Die IIW-Empfehlungen legen ihren auf 10⁷ Lastspiele (10⁸ bei Schub) und gehen
  mit einer anderen Neigung weiter; welche das bei Lasten wechselnder Höhe ist, ließ sich in keiner öffentlichen Quelle prüfen, das Programm bleibt also auf der
  sicheren Seite davon.
- Die Mittelspannung wird nicht angerechnet: Eine Schwingbreite zählt im Druck gleich viel, wie in EN 1993-1-9 für Nähte, wie sie vom Schweißen kommen.
- Vorkrümmung und Eigenspannungen eines Stabs stecken in χ. Das Knicken des Gestells (`stand-buckling`) ist die elastische Last des geraden
  Rahmens: Was die Vorkrümmung seiner Stäbe und eine Schiefstellung wegnehmen, muss in dem geforderten Faktor stecken (`ratings.stand_min_buckling_factor`).
- Eine so dünne Wand, dass sie für sich beult (Querschnitte der Klasse 4), eine Schweißnaht des Stabs und ihre entfestigte Zone (Aluminium verliert
  dort bis zur Hälfte seiner Festigkeit) stecken nicht in χ.
- Nicht beurteilt: die Biegung der Schraube und eine exzentrische Verspannung, die Pressung unter ihrem Kopf, die Einschraubtiefe (`load_factor` wird angegeben und
  nicht berechnet), Bleche, die beulen, die Kehle einer Kehlnaht über die eingegebene Nennspannung hinaus, Kerb- und Strukturspannungen.
  Die höchsten Druckkräfte der Stäbe werden zusammengenommen, auch wo sie zu verschiedenen Zeitpunkten auftreten, was auf der sicheren Seite liegt.
- **Es ist eine Auslegungsprüfung und kein Nachweis**: Die Formeln sind die der genannten Normen, geprüft an den veröffentlichten Beispielen, die in der
  [Validierung](validierung.md) stehen; die Normen selbst haben mehr Bedingungen, als hier abgefragt werden. EN 1993-1-9 ist in ihrer Ausgabe von 2005 gemeint; die Ausgabe von 2025 war
  nicht verfügbar.

## Der Greifer als bewegter Körper

Quelle: [`grasp.rs`](../../crates/sim-components/src/grasp.rs). Mit `effects.gripper_dynamics` (und `effects.gripper_time`)
bewegt sich der Greifer aus `[gripper]` und baut seine Kraft auf, das Teil schwingt auf der Nachgiebigkeit der Finger oder Sauger, rutscht, wo
die Reibung es nicht hält, und drückt die Maschine zurück. Mitgeliefert an `machines/gripper-portal.toml`.

**Die Kraft des Griffs** N(t).

- Sauger der Fläche A an einem Volumen V: ein Ejektor, dessen Durchfluss geradlinig von Q auf null bei seinem Endvakuum
  p_v fällt, gegen ein Leck an den Lippen, das bei p_v Q_l beträgt: V dp/dt = Q (p_v − p) − Q_l p; belüftet V dp/dt = −Q_vent p; N = A p. Das
  Vakuum endet bei p_v Q / (Q + Q_l) mit der Zeitkonstante V / (Q + Q_l).
- Backen, jede eine Masse, laufen von ihrem Anschlag in offener Stellung auf das Teil. Die Nachgiebigkeit von Finger und Teil gibt die Kraft,
  N = k s + c s', nie einen Zug. `jaw_drive = "pneumatic"`: ein Kolben zwischen zwei Kammern, die sich durch C und b des Ventils
  (ISO 6358) bei Umgebungstemperatur füllen und leeren. `"electric"`: ein Antrieb, der die Backen mit einer Geschwindigkeit fährt und mit einer
  höchsten Kraft drückt. Trockene Reibung wirkt gegen beide.

Der Griff ist bei `holding_pressure_pa` oder `grip_force_n` gemacht, und die Bewegung beginnt; die Kraft steigt weiter. Losgelassen ist bei
`release_pressure_pa` oder wenn die Backen `jaw_clearance_m` vom Teil weg sind. Ein Lauf desselben Modells am Anfang gibt die
Greifzeiten des Zyklus; `close_s` und `open_s` werden nicht gelesen.

**Das Teil** (Masse m, Trägheit I, Schwerpunkt c unter dem Griff) hängt in jeder Richtung an einer Feder mit Dämpfer: seitlich
längs x und y, längs z, Kippen um x und y, Drehen um z. Mit u der Verschiebung des Griffs längs x, φ dem Kippen, f der
Kraft je kg, die das Teil verlangt (Beschleunigung, Drehen, Gewicht), und α der Drehbeschleunigung des Werkzeugs:

```text
m (u'' − c φ'') = −m f_x − S,   I φ'' = −I α − k_t φ − c_t φ' − c S − m f_z c φ,   S = k (u − u0) + c_u (u − u0)'
```

u0 ist, wo der Griff haftet. Er rutscht (Coulomb), wo die Kraft quer zum Griff mehr ist als

| | seitlich | längs z | um z |
| --- | --- | --- | --- |
| Sauger | μ (N − Zug längs z) | löst sich, wo der Zug N übersteigt | 2/3 μ (N − Zug) r |
| Backen, die längs x des Werkzeugs schließen | y mit z: 2 μ N; x: N, wo die Finger nachgeben | mit y | 4/3 μ N r |

r = `lever_m`. Ein Teil, das sich löst oder um `lose_slip_m` gerutscht ist, ist verloren: Die Maschine fährt ohne es weiter, bis sie das
nächste greift. Während der Griff gemacht oder gelöst wird, trägt und hält das, worauf das Teil steht, den Rest von ihm.

**Die Maschine** hat die Nutzlast als eine Masse, die fest an ihr sitzt. Dazu gibt der Griff S + m f_x längs x und ebenso in den
anderen Richtungen, als Kraft und Moment am Werkzeug. Die Kraft wird für die Mitte des kommenden Schritts ausgerechnet, aus der
Beschleunigung, wie sie sich ändert, und über ihn gehalten; ihre Arbeit steht in der Bilanzzeile der Nutzlast. Von Hand: Ein Schlitten von 6,385 kg und ein Teil von
2 kg an 1e5 N/m schwingen in 24,52 ms gegeneinander (`a_free_carriage_and_its_part_swing_against_each_other`).

**Prüfungen.** `part-slip`: der größte Rutschweg des Teils im Griff, gegen `ratings.part_slip_tolerance_m` (1000: verloren).
`part-placed`: wie weit sein Schwerpunkt beim Loslassen neben seinem Platz im Griff stand, durch Rutschen und Schwingen, gegen
`ratings.part_place_tolerance_m`. Signale `gripper.force`, `gripper.vacuum`, `gripper.jaw`, `gripper.part_shift`,
`gripper.part_sag`, `gripper.part_slip`. Am Förderband (`[conveyor]`) schließt der Greifer `grip_s` lang: Eine zu kurze Zeit zeigt sich als
verlorenes Teil.

Weggelassen: die Nachgiebigkeit des Teils selbst, die Verschiebung seines Gewichts quer zum Griff im Moment am Werkzeug (m g u), Backen, die
ungleichmäßig schließen, Backen, die in die Lücke eines verlorenen Teils weiterlaufen, und die Energie, die den Greifer bewegt (Druckluft, sein Antrieb).

## Ein Werkzeugwechsler

Quelle: [`tool_changer.rs`](../../crates/sim-components/src/tool_changer.rs). Mit `[tool_changer]` ist die Nutzlast der Strecke und der
Vorsteuerung das, was an der Kupplung hängt: das Werkzeug und das Teil darin, als ein Körper. Mit m_i, r_i und J_i der
Masse, dem Schwerpunkt ab Mitte der Kupplung und dem Trägheitstensor um diesen Schwerpunkt:

```text
m = Σ m_i,   r = Σ m_i r_i / m,   J = Σ (J_i + m_i (|d_i|² E − d_i d_iᵀ)),   d_i = r_i − r
```

Das geht in die eigenen Nutzlastwerte der Maschine. Hat sie nur einen Wert für das Trägheitsmoment, um die Drehachse, bekommt sie
es um diese Achse; hat sie drei, fehlen die Deviationsmomente. Während der Wechsler kuppelt, kommt das Werkzeug gleichmäßig in
Zwanzigsteln dazu, wie das Teil, während der Greifer schließt.

**Was die Kupplung hält**, im Koordinatensystem des Werkzeugs, mit a der Beschleunigung ihrer Mitte, g nach oben, ω und α der
Drehgeschwindigkeit und Drehbeschleunigung des Werkzeugs:

```text
F = m (a + g + α × r + ω × (ω × r)),   M = r × F + J α + ω × (J ω)
```

`tool-coupling-force` und `tool-coupling-moment` halten das größte |F| und |M| des Zyklus gegen `max_force_n` und
`max_moment_nm`. Die Beschleunigung ist die des simulierten Werkzeugs. Nennt der Hersteller Biege- und Drehmoment getrennt, folgt das
Modell dem nicht: |M| gegen das kleinere der beiden liegt auf der sicheren Seite. Von Hand: 5 kg bei 10 m/s² quer und 1 g sind 70,0 N
(`a_tool_taken_in_the_cycle_weighs_and_costs_time`).

Nicht enthalten: das Spiel der Kupplung, der Stoß beim Kuppeln, ihre Luft- und Stromleitungen.

## Ein Produkt, das kippt oder rutscht

`[payload.product]` (`gripper.rs`): mit F der Kraft, die die Masse des Produkts in dessen eigenem Koordinatensystem verlangt, kippt ein stehendes, wenn
|F_x| h > F_z b/2, und rutscht, wenn |F_xy| > µ F_z; unter einem Sauger muss, was der Zug von der Haltekraft übrig lässt, das größere von |F_xy| / µ
und |F_xy| h / r tragen. Der Sauger ist der aus `[gripper]`, mit oder ohne `effects.gripper_time`; wo die Tabelle oder der Sicherheitsfaktor fehlt, steht die Prüfung als nicht beurteilt da, mit den Schlüsseln, die ihr fehlen. Der Schwerpunkt nimmt die eigene Beschleunigung eines drehenden Werkzeugs mit. Das Trägheitsmoment des Produkts wird weggelassen.
