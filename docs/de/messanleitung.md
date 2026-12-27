# Einen Antriebsstrang für den Simulator vermessen

Wie man an einer realen Maschine aufzeichnet, damit `sim-cli identify` und `sim-cli fit` Trägheit, Reibung, Steifigkeit, Dämpfung und die Verzögerungen des Antriebs daran anpassen können. Hier steht, was aufzuzeichnen ist, mit welchen Testbewegungen, wie schnell abgetastet wird, wie die Aufzeichnung exportiert und wie das Ergebnis gelesen wird. Wie das Ergebnis veröffentlicht wird, beschreibt [datasets/README.md](../../datasets/README.md) (englisch).

Alles hier wurde an synthetischen Aufzeichnungen erprobt (denen des Simulators und eines Motormodells mit LuGre-Reibung, Geberquantisierung, Rauschen und einer Verzögerung des Stromregelkreises) und an Dateien, die nach dem dokumentierten oder beobachteten Aufbau der Herstellerexporte gebaut sind. Eine reale Maschine wurde gelesen, der Kugelgewinde-Prüfstand des ISW ([datasets/isw-ball-screw-axis](../../datasets/isw-ball-screw-axis/)), aus seinen dSPACE-Aufzeichnungen in CSV umgewandelt; der Herstellerexport eines realen Antriebs noch nicht. Betrachten Sie Ihre Maschine als Probe auf diese Anleitung und melden Sie, was nicht gepasst hat.

## Der kurze Weg: geplante Fahrten und ein Bericht

`sim-cli measure <Maschine> --plan ORDNER` schreibt zwei für diese Maschine gemachte Fahrten innerhalb ihrer Grenzen und eine Anleitung: `fit` (jede Achse für sich, langsam und schnell) und `check` (dieselben Achsen mit anderen Geschwindigkeiten), beide ohne Nutzlast zu fahren. Nach Abschnitt 2 aufgezeichnet, gleicht `sim-cli measure <Maschine> --trace fit.csv --check check.csv --report DATEI.pdf` Reibung und Massen ab und sagt, wie genau das Modell bei der Fahrt ist, die es nicht kennt. Der Export eines Antriebs geht über eine Zuordnungsdatei (`--map`, Abschnitt 5). Zeichnen Sie den Lagesollwert aus demselben Takt auf wie die Lage. Der Rest dieser Seite ist für alles, was darüber hinausgeht: Steifigkeit, Verzögerungen, ein Datensatz zum Veröffentlichen.

## Was gebraucht wird, und welche Fahrt was liefert

An der Maschine:

- die Maschine mit wirksamen Sicherheitsfunktionen (Abschnitt 1), eine Achse, die sich über einen Teil ihres Hubs frei bewegen kann, und jemand, der sie bedienen darf;
- das Werkzeug des Antriebs mit seiner Trace-Funktion (Startdrive, TwinCAT Scope, der CODESYS-Trace) und Zugang zum Antrieb;
- aus den Datenblättern und dem Antrieb: Nennmoment und Rotorträgheit des Motors, Übersetzung des Getriebes, Weg je Motorumdrehung (Scheibenradius oder Spindelsteigung), Striche des Gebers je Umdrehung, Taktzeiten, Reglerverstärkungen und Filter des Antriebs;
- die Masse, die beim Messen auf der Achse sitzt (Nutzlast, Greifer, Leitungen), gewogen;
- ein Rechner mit `sim-cli` oder der App ([Eine Version installieren](installation.md)); sein Teil der Arbeit kann später am Schreibtisch geschehen.

Welche Fahrt (Abschnitt 4) welchen Wert liefert, in welcher Zeile des Berichts er abgelesen wird und unter welchem Schlüssel er in eine Kopie der Maschinenkonfiguration eingetragen wird. Die Schlüssel sind die der Riemenachse (`single-axis`); die der anderen Maschinen stehen in der [Konfigurationsreferenz](../config-reference.md) (englisch). `i` ist die Übersetzung des Getriebes, `r` der Radius der Riemenscheibe.

| Gesucht | Fahrt und Abtastzeit | Abzulesen (`fit`; `identify`) | Einzutragen unter |
| --- | --- | --- | --- |
| Bewegte Masse | `inertia-sines` oder `cycle`, 1 ms | `moved_mass_kg`; `inertia_kg_m2` | `mass.carriage_kg`: den Unterschied zwischen angepasstem Wert und Konfiguration addieren; aus `identify` (J − Rotor − Getriebe − Scheibe / i²) (i / r)², abzüglich der Nutzlast |
| Viskose Reibung | `inertia-sines` oder `friction-map`, 1 ms | `viscous_friction_n_s_m`; `viscous_nm_s_rad` | `friction_x.viscous_n_s_m` und `motor.friction_viscous_nm_s_rad`: beide mal angepasst / Konfiguration |
| Coulomb-Reibung | `friction-map`, 1 ms | `coulomb_friction_n`; `coulomb_nm` | `friction_x.coulomb_n`, `friction_x.stiction_n`, `motor.friction_coulomb_nm` und `motor.friction_breakaway_nm`: alle mal angepasst / Konfiguration |
| Stribeck-Geschwindigkeit | `friction-map`, 1 ms | nicht ausgegeben; `stribeck_speed_rad_s` | `friction_x.stribeck_m_s`: mal r / i |
| Vorgleitsteifigkeit | `slow-reversal`, 1 ms oder schneller | `presliding_stiffness_n_m`; `presliding_stiffness_nm_rad` | `friction_x.bristle_stiffness_n_m`: aus `identify` mal (i / r)² |
| Konstanter Zug | jede Fahrt, die in beide Richtungen dreht, 1 ms | `constant_force_n`; `constant_torque_nm` | eine Neigung: `geometry.incline_deg`; für den Zug eines Kabels oder einer Feder gibt es keinen Schlüssel |
| Riemensteifigkeit | der Frequenzgang des Antriebs oder gewöhnliche Bewegungen | `stiffness_factor` (`--stiffness`) oder der Faktor, den `--sweep` ausgibt; `stiffness_nm_rad` | `belt.stiffness_ea_n`: mal dem Faktor, sobald die Massen stimmen |
| Verzögerungen des Antriebs | jede Fahrt, im Takt des Stromreglers | nicht ausgegeben; `current_loop_time_constant_s`, `current_loop_dead_time_s` | mit `drive.torque_filter_s` und `drive.current_delay_cycles` vergleichen; Verstärkungen und Filter selbst werden so eingetragen, wie der Antrieb sie hat |

Tragen Sie einen Wert mit seiner Unsicherheit ein: `[bounds]` nimmt den Schlüssel mit einem unteren und einem oberen Wert, dem Wert ± 2 Standardfehler. Fahren Sie danach die Aufzeichnung `cycle` mit der geänderten Konfiguration nach (`sim-cli replay MASCHINE --config DATEI --trace cycle.csv --map map.toml`): Die Abweichung des Moments muss kleiner sein als vorher, auch bei einer Aufzeichnung, an die nichts angepasst wurde.

## Eine vermessene Maschine beitragen, Schritt für Schritt

Nur Messdaten zeigen, dass der Simulator mit einer realen Maschine übereinstimmt, und jeder Datensatz, der hereinkommt, ergibt eine Zeile in [datasets/RESULTS.md](../../datasets/RESULTS.md). Auch ein Getriebe allein auf einem Prüfstand ist willkommen, seine Reibung und Temperatur ohne Last oder sein Übertragungsfehler: Es braucht keine Maschine, nur die Spalten aus [datasets/README.md](../../datasets/README.md), und die Schritte 2 bis 5 entfallen. Was der Datensatz einer Maschine braucht, der Reihe nach:

1. **Die Maschine wählen.** Eine, die der Simulator hat (`sim-cli list`): eine Riemen- oder Spindelachse, ein Portal, ein Delta, ein SCARA, ein Roboterarm. Die Achse muss sich mit eingeschalteten Sicherheitsfunktionen über einen Teil ihres Hubs frei bewegen können (Abschnitt 1).
2. **Mindestens zwei Aufzeichnungen der echten Arbeit der Maschine machen**, ohne dazwischen etwas zu ändern:
   - einen **Zyklus** (Abschnitt 4, `cycle`): die Bewegung, die die Maschine in der Produktion macht, 5 bis 30 s, hin und zurück. An der ersten Aufzeichnung des Datensatzes werden die freien Werte (Masse, Reibung, eine konstante Kraft) angepasst;
   - eine oder mehrere **Gegenproben**: andere Bewegungen derselben Maschine (eine andere Geschwindigkeit, ein Sinus, eine `friction-map` mit konstanten Geschwindigkeiten in beide Richtungen). Nach ihnen wird nichts eingestellt, deshalb zeigen sie, ob die Anpassung über ihre eigenen Daten hinaus gilt;
   - wenn der Antrieb es kann, einen **Frequenzgang** (Motormoment zu Motordrehzahl) an einer oder mehreren Stellungen: Er prüft die erste Eigenfrequenz.
3. **Je Motor diese Signale aufzeichnen** (Abschnitt 2): Lagesollwert, Lageistwert, Drehzahlistwert, Momentenistwert; den Momentensollwert, wenn der Antrieb ihn hergibt. **Abtastzeit**: 1 ms (der Lagereglertakt) für den Zyklus, die Gegenproben und die Reibungskennlinie; der Stromreglertakt (62,5 bis 250 µs) für einen Momentensprung oder eine Rauschanregung (Abschnitt 3). Lassen Sie Reglerverstärkungen und Filter des Antriebs wie in der Produktion und schreiben Sie sie auf.
4. **Jede Aufzeichnung so exportieren**, wie das Werkzeug des Antriebs sie exportiert (Abschnitt 5: Startdrive-CSV, TwinCAT-Scope-CSV, CODESYS-Trace oder irgendeine CSV-Datei mit Kopfzeile), und die Zahlen nicht bearbeiten. Ein Frequenzgang kommt in eine CSV-Datei mit den Spalten `frequency_hz`, `gain_rad_s_per_nm` (und wahlweise `phase_deg`).
5. **Den Ordner anlegen**, `datasets/<id>/`, als Kopie von [datasets/template/](../../datasets/template/):

   | Datei | Was |
   | --- | --- |
   | `dataset.toml` | die Metadaten (unten) |
   | `README.md` | die Maschine, die Einstellungen des Antriebs, je Datei ihre Testbewegung, und alles Auffällige |
   | `<recording>.csv` (oder `.txt`, `.trace`) | eine Datei je Aufzeichnung, wie exportiert |
   | `map.toml` | eine Zuordnung je Exportformat: welche Spalte welches Signal ist, in welcher Einheit |
   | `machine.toml` (freiwillig, empfohlen) | die Maschine als Konfiguration der Maschine des Simulators, jeder geänderte Wert mit `[source]`, `[catalogue]` oder `[estimate]` gekennzeichnet |

6. **`dataset.toml` ausfüllen**: `[dataset]` mit id (Name des Ordners), title, description, **licence**, contributor (eine Organisation oder `anonymous`), recorded (nur Jahr und Monat), `synthetic = false`; `[machine]` mit kind, transmission, mounting, dem Weg je Motorumdrehung, der Nutzlast, `simulator` (die Maschinen-Id des Simulators, z. B. `"screw-axis"`), `config` (`"machine.toml"`) und `set` (einzelne Werte über der Konfiguration, so wie `--set` sie nimmt, z. B. `["effects.payload = false"]`); `[drive]` mit Hersteller, Baureihe und Takten; `[motor]` mit Baureihe, Nennmoment, Rotorträgheit, Geberstrichen; ein `[[recording]]` je Datei mit `file`, `map`, `test` und `sample_time_s`. [datasets/README.md](../../datasets/README.md) nennt jeden Schlüssel.
7. **Lizenz.** Wir empfehlen **CC BY 4.0** (`CC-BY-4.0`): Jeder darf die Daten nutzen und nennt Sie dabei. CC0-1.0, CC-BY-SA-4.0, ODbL-1.0 und PDDL-1.0 werden ebenfalls angenommen. Bieten Sie nur Daten an, die Sie veröffentlichen dürfen: an der eigenen Maschine gemessen oder von ihrem Eigentümer unter einer dieser Lizenzen veröffentlicht (dann Quelle und DOI im README nennen).
8. **Anonymisieren** (die Liste in [datasets/README.md](../../datasets/README.md#anonymisation)): keine Namen, E-Mail-Adressen, IP-Adressen oder Net-IDs, Pfade, Seriennummern, Kunden oder Standorte; das Datum nur auf den Monat genau.
9. **Prüfen und berichten:**

   ```text
   sim-cli check-dataset datasets/<id>
   sim-cli fit --dataset datasets/<id> --report report/
   ```

   Der erste Befehl darf nichts beanstanden. Der zweite fährt jede Aufzeichnung auf der Maschine und mit der Konfiguration nach, die der Datensatz nennt, passt die freien Werte an der ersten an und schreibt `report/report.md` mit der Abweichung des Moments (Effektivwert und ungünstigster Abtastwert, in N m und als Anteil der Spitze) an der angepassten Aufzeichnung und an jeder Gegenprobe, den angepassten Werten neben denen der Konfiguration mit ihren Standardfehlern, den `[bounds]` der Konfiguration, der ersten Eigenfrequenz gegen jeden gemessenen Frequenzgang, den Momentenverläufen als SVG und den Zahlen als CSV. Eine schlechte Anpassung ist kein Grund, die Daten zurückzuhalten: Gerade daraus muss der Simulator lernen.
10. **Anbieten**: ein Issue mit dem Formular „Offer a measured dataset“ öffnen (es fragt nach allem, was oben steht) oder einen Pull Request mit dem Ordner. Danach trägt `UPDATE_RESULTS=1 cargo test --release -p sim-cli --test results` die Zeile in [datasets/RESULTS.md](../../datasets/RESULTS.md) ein.

Die Abschnitte 1 bis 7 unten sagen, wie jede Testbewegung aufgezeichnet wird und wie zu lesen ist, was `identify` und `fit` ausgeben.

## 1. Sicherheit zuerst

Die Testbewegungen fahren die Achse ohne den üblichen Ablauf der Maschine und zum Teil mit verstellten Regelkreisen.

- Nur mit wirksamen Sicherheitsfunktionen fahren (STO / SS1, Endschalter, Software-Endlagen innerhalb des freien Wegs). Eine Hand bleibt am Not-Halt.
- Jede Bewegung mit einem Zehntel von Geschwindigkeit und Moment beginnen und dann steigern.
- Senkrechte Achse: an ihr nie die Verstärkung des Drehzahlreglers senken oder das Moment springen lassen, ohne dass ein Gegengewicht da ist oder die Haltereserve der Bremse geprüft wurde; die Reibungs- und Sprungversuche sind für waagerechte Achsen oder für die Achse ohne Last.
- Momentensprung und Rauschanregung können den Riemen anregen. Die ersten Versuche beobachten und bei jeder aufklingenden Schwingung anhalten.

## 2. Was aufzuzeichnen ist

Je Motor, an der Motorwelle. Die Namen sind die üblichen; die Zuordnungsdatei (Abschnitt 5) sagt dem Import, welches Signal welches ist und welche Einheit es hat.

| Signal | Gebraucht für | SINAMICS S120 / S210 (Trace in Startdrive) | TwinCAT 3 (Scope) | CODESYS SoftMotion (Trace) |
| --- | --- | --- | --- | --- |
| Lagesollwert | Nachfahren, Verzögerung des Lageregelkreises | r2665 (LU) | `NcToPlc.SetPos` (Anwendereinheit) | `fSetPosition` (u) |
| Lageistwert | alles | r2521 (LU) oder r482 (Rohwert des Gebers, läuft über) | `NcToPlc.ActPos` | `fActPosition` |
| Drehzahlistwert | alles (wahlweise: sonst die Steigung der Lage) | r61 (1/min, ungeglättet) | `NcToPlc.ActVelo` | `fActVelocity` |
| Momentenistwert | alles | r80 (N m) | die Prozessdaten des Antriebs, z. B. CiA 402 0x6077 (‰ von 0x6076) | `fActTorque` (N m am Getriebeabtrieb) |
| Momentensollwert | Verzögerung des Stromregelkreises | r79 (N m) | z. B. 0x6071 Zielmoment oder der interne Sollwert des Antriebs | `fSetTorque` |

Hinweise:

- Der Momentenistwert ist das, was der Antrieb aus dem Strom schätzt (k_T × I_q); die Anpassung nimmt ihn als das Moment an der Welle. Drehmomentwelligkeit und die Temperaturdrift von k_T zeigen sich als Rauschen der Reibung.
- Die NC-Achse von TwinCAT hat in `NcToPlc` kein Moment; nehmen Sie den Momentenwert des Antriebs selbst in das Scope auf.
- CODESYS SoftMotion gibt das Moment am Getriebeabtrieb an; mit `scale = 1 / Übersetzung` in der Zuordnung wird es auf den Motor bezogen.
- Lagen in LU, Inkrementen oder mm brauchen `per_rev` in der Zuordnung: Einheiten je Motorumdrehung. Bei SINAMICS gilt LU je Motorumdrehung = p2506 × p2505 / p2504.
- Ein Rohwert des Gebers (r482, ein 32-Bit-Zähler) läuft über; geben Sie `wrap = 4294967296` an.

## 3. Wie schnell abtasten

| Was | Abtastzeit | Warum |
| --- | --- | --- |
| Trägheit, Reibung, Nachfahren des Zyklus | 1 ms (der Lagereglertakt) | Die Anpassung mittelt über ±5 ms. |
| Verzögerung des Lageregelkreises | der Lagereglertakt | |
| Verzögerung des Stromregelkreises | der Strom- oder Drehzahlreglertakt (62,5 bis 250 µs) | Die Verzögerung ist einige Takte lang; bei 1 ms wird nur ihre Totzeit aufgelöst, und eine kürzere Zeitkonstante erscheint als 0 ± eine Zeile. |
| Momentensprung (Nachschwingen) | ≤ 1/20 der Schwingungsperiode: 125 µs bei 400 Hz | Der gedämpfte Sinus wird Zeile für Zeile angepasst. |
| Frequenzgang aus einer Aufzeichnung | der Stromreglertakt, 125 µs oder schneller | Bei 1 ms verschiebt das Halten des Moments den Einbruch um 10 % bei 125 Hz (erprobt). |
| Langsame Umkehr (Vorgleiten) | 1 ms oder schneller, langsam genug für vier Zeilen im Umschlag (unten) | |

Der Speicher eines Trace ist begrenzt: Zeichnen Sie die langen, langsamen Versuche mit 1 ms und die kurzen, schnellen mit der schnellen Rate auf, als getrennte Aufzeichnungen.

## 4. Die Testbewegungen

Jeder Versuch ist eine Aufzeichnung. Die Namen sind die Werte von `test` in einem Datensatz.

### inertia-sines: Trägheit und viskose Reibung

Ein Drehzahlsollwert aus der Summe zweier Sinus, z. B. 50 % der Nenndrehzahl bei 1 Hz plus 15 % bei 3,7 Hz, 4 s lang, innerhalb des Hubs. Beschleunigungen von 30 bis 60 % der Grenze der Achse. Der Motor muss in beide Richtungen drehen: Eine Richtung allein kann Coulomb-Reibung nicht von einem konstanten Moment trennen. Lageregelung mit den normalen Verstärkungen der Maschine genügt.

### friction-map: Coulomb, viskos, Stribeck

Konstante Drehzahlen in beide Richtungen, jede mindestens 0,5 s gehalten, nachdem die Drehzahl eingeschwungen ist: z. B. ±0,25, ±0,4, ±0,6, ±1, ±1,6 und ±2,5 % der Nenndrehzahl, dann ±5, ±10, ±25 und ±50 %. Der Stribeck-Abfall liegt in den Haltestufen bei niedriger Drehzahl; die Anpassung behält ihn nur, wo die Aufzeichnung ihn klar über ihrem Rauschen zeigt, und gibt dann das Losbrechmoment (`stiction_nm`) und seine Drehzahl (`stribeck_speed_rad_s`) aus. Schnell durch die niedrigen Drehzahlen zu fahren genügt nicht: Ein Durchgang von einigen ms zeigt eine niedrigere Spitze als die stationäre Kennlinie (der Nachlauf der Reibung im LuGre-Modell; in den Versuchen ergaben die Sinus allein 0,067 N m bei wahren 0,080 N m, mit den Haltestufen 0,077 N m).

Zeichnen Sie warm auf (nach 20 Minuten Zyklus) und, wenn es auf die Reibung ankommt, auch kalt: Der viskose Anteil des Fetts ändert sich um einige zehn Prozent.

### slow-reversal: Vorgleiten (LuGre σ0)

Ein Lagesinus mit kleiner Geschwindigkeit durch null: z. B. 0,3 rad/s Amplitude bei 0,5 Hz am Motor, 6 s lang. Nach jeder Umkehr schlägt die Reibung über den Vorgleitwinkel Tc / σ0 (µrad bis mrad am Motor) von einem Gleitniveau auf das andere um. Die Anpassung nutzt eine Umkehr nur, wenn der Umschlag endet, solange die Drehzahl unter 1 % der höchsten Drehzahl der Aufzeichnung bleibt, und mindestens vier Zeilen überspannt; die Umkehr muss also langsam sein: eine Beschleunigung durch Drehzahl null unter etwa 2 Tc / (σ0 (10 h)²) bei der Abtastzeit h, womit der Vorgleitwinkel zehn Zeilen dauert. Ein Geber mit 20 Bit oder besser. Rechnen Sie mit einem Fehler von ±30 %; σ0 bleibt bei jeder Aufzeichnung eines Antriebs eine grobe Zahl.

### torque-step: Steifigkeit und Dämpfung aus dem Nachschwingen

Die Verstärkung des Drehzahlreglers so weit gesenkt, wie es sicher ist (oder Momentenregelung), ein Momentensprung von 10 bis 30 % des Nennmoments an einer freien Achse, 0,1 bis 0,3 s lang mit der schnellen Rate aufgezeichnet. Die Motordrehzahl schwingt mit der Resonanz von Motor gegen Last. `identify --step-from T --step-to T` passt einen gedämpften Sinus auf einem quadratischen Trend (der starren Beschleunigung) an und gibt dessen Frequenz und Dämpfungsgrad aus; mit `--motor-inertia J` (der Rotorträgheit aus dem Datenblatt plus allem, was auf der Motorseite von Riemen oder Kupplung sitzt) und der Gesamtträgheit aus derselben Aufzeichnung auch Steifigkeit und Dämpfung des Zweimassenmodells. Ein Sprung mit voller Verstärkung des Drehzahlreglers zeigt den geschlossenen Regelkreis, nicht die Mechanik.

### noise-excitation oder frequency-response: das Zweimassenmodell

Am besten: die Frequenzgangmessung des Antriebs selbst an der Mechanik (Motormoment zu Motordrehzahl), als Tabelle aus Frequenz und Verstärkung exportiert. In die Spalten `frequency_hz` und `gain_rad_s_per_nm` umgerechnet, passt `identify --sweep DATEI` sie an. Sonst zeichnen Sie 10 bis 30 s lang im Stromreglertakt auf, während ein Rauschmoment (PRBS) auf den Sollwert addiert wird; `identify --from HZ --to HZ` berechnet daraus den Frequenzgang vom Moment zur Drehzahl (Welch, Hann-Fenster; die Aufzeichnung muss acht Fenster von je vier Perioden der niedrigsten Frequenz enthalten, bei 1 Hz also 30 s) und passt das Modell an. Die Zeile `response_lowest_coherence` sagt, wie sauber der Frequenzgang ist: Unter etwa 0,8 enthält das Band vor allem Rauschen, oder ein Regelkreis korreliert das Moment mit der Drehzahl (die Verstärkung des Drehzahlreglers senken).

Das Modell: Motor- und Lastträgheit, durch eine Feder mit Dämpfung verbunden, und eine viskose Reibung am Motor. Der Frequenzgang muss den Einbruch (Antiresonanz), eine Spitze darüber und mindestens drei Punkte unter einem Drittel des Einbruchs enthalten. Die Gesamtträgheit kommt aus dem Teil unterhalb des Einbruchs und sollte mit der Trägheit des Versuchs inertia-sines übereinstimmen; ist sie deutlich höher, verbiegt die Reibung den Frequenzgang bei niedrigen Frequenzen noch (höher beginnen oder stärker anregen).

### Verzögerungen und Filter des Antriebs (Stufe 3)

Aufgezeichnet mit irgendeiner der Bewegungen oben. `identify` passt Verstärkung × Verzögerung erster Ordnung × Totzeit an, vom Momentensollwert zum Moment (der Stromregelkreis mit seinen Filtern: braucht den Momentensollwert in der Zuordnung und die schnelle Rate) und vom Lagesollwert zur Lage (der Lageregelkreis als Ganzes). Der Sollwert gilt von Zeile zu Zeile als gehalten, wie ein Antrieb ihn hält. Eine Totzeit unter null heißt, dass der Ausgang dem Sollwert vorauseilt: Beide wurden mit verschiedenen Uhren aufgezeichnet, oder einer wird einen Takt zu spät protokolliert. Berichtigen Sie die Uhr mit `time_offset_s` in der Zuordnung, oder notieren Sie den Versatz. Mit Geschwindigkeits- und Momentenvorsteuerung folgt die Lage ihrem Sollwert so eng, dass nur eine Totzeit bleibt; das ist das erwartete Ergebnis.

### cycle: Nachfahren

Der echte Zyklus der Maschine ohne Wechsel der Nutzlast (an einem Delta, SCARA oder Arm wird ein Greifen oder Ablegen gefunden: siehe die Schwingbewegung unten), für `sim-cli replay` und `fit`, die die Aufzeichnung mit der Konfiguration der Maschine im Simulator vergleichen. Das Nachfahren beginnt mit Lage und Geschwindigkeit der ersten Zeile der Aufzeichnung (ein Anlauf vor der ersten Zeile), eine Aufzeichnung darf also in Bewegung beginnen und enden. Die Aufzeichnung des Simulators hält in jeder Zeile den Sollwert, mit dem der Antrieb bis zu dieser Zeile gearbeitet hat, den des Takts davor; eine Quelle, die den Sollwert aufzeichnet, den ihr Regler mit der Lage desselben Takts vergleicht (die dSPACE-Aufzeichnungen des ISW-Prüfstands), ist einen Takt voraus: Geben Sie ihrem Sollwert in der Zuordnung `time_offset_s` = einen Lagereglertakt, dann sind die Schleppfehler vergleichbar.

### swing: ein Delta, ein SCARA oder ein Arm

Wo die Motoren nicht im Verhältnis zu den Achsen drehen (die Arme des Delta) oder sich die Trägheit, die ein Motor dreht, mit der Pose ändert (der Ellbogen eines SCARA oder Arms), regressiert `fit` die Motormomente auf das eigene Starrkörpermodell der Maschine (τ = Y(q, q̇, q̈) θ, in den Koordinaten der Motoren) und passt die Masse der Nutzlast (als Faktor) an, und je Motor eine zusätzliche Trägheit, viskose und Coulomb-Reibung und ein konstantes Moment. Derselbe Zyklus wie oben genügt, besser ist aber eine Schwingbewegung: jede Achse um die Startpose mit eigener Amplitude und Frequenz (am Delta 0,2 m quer bei 0,6 und 0,9 Hz und 0,06 m auf und ab bei 1,1 Hz; am SCARA 0,8, 0,35 und 0,8 rad und 40 mm bei 0,5 bis 1,1 Hz), über eine Sekunde ein- und ausgeblendet, 8 s, mit gehaltener Nutzlast. Über einen großen Teil des Bereichs, damit sich die Schwerkraft mit der Pose ändert; mit mehreren Frequenzen, damit Trägheit und Reibung getrennt werden. Werte, die die Aufzeichnung nicht trennen kann (ihre Schätzungen korrelieren mit mehr als 0,95), werden auf dem Fehlerkanal genannt: Bekannt ist nur ihre Summe. Ein Rotor und die Trägheit seines Arms um das Gelenk sind immer ein einziger Wert.

An einem Arm oder SCARA (einer URDF-Kette) nimmt die Anpassung zusätzlich je Glied den Faktor seiner Masse (Masse, statisches Moment und Trägheit zusammen, so wie die URDF skaliert würde) und die Änderung seines statischen Moments entlang x, y und z seines Rahmens. Viele davon kennt das starre Modell nur als Summen: Ein Glied, das um eine feste Achse dreht, vergrößert die Trägheit seines Motors und sonst nichts; Pinole, Flansch und Nutzlast sitzen auf einer Achse und wirken als eine Masse. Andere trennt nur eine Aufzeichnung, die die richtigen Gelenke bewegt: das Gewicht eines Glieds gegen ein konstantes Moment nur dort, wo sein Gelenk schwingt. Die Anpassung behält einen eigenen Wert nur, wo die Varianz keines Werts von den anderen um mehr als 100 aufgebläht wird (weniger als ein Zehntel seiner Spalte außerhalb dessen, was die anderen erklären); jeder andere wird in die Werte vor ihm gefaltet, Nutzlast und Motoren zuerst, und der Hinweis nennt den Anteil jedes Werts (`fit-combined`: Die gezeigte Änderung ist die eigene plus jeden Faktor mal der des gefalteten Werts). Für die Masse eines Glieds schwingen Sie die Gelenke, an denen es hängt, über einen großen Teil ihres Bereichs gegen die Schwerkraft. Am Sechsachsarm mit elastischen Getrieben (wie ausgeliefert) wird die Last dorthin gesetzt, wo die Verdrehung der Getriebe sie hält: der Winkel jedes Motors abzüglich der Verdrehung, die sein Moment über die Getriebesteifigkeit hält (ein Zweimassenmodell je Gelenk), der Rotor bei seiner eigenen Beschleunigung. Das Moment und jede Spalte der Anpassung werden gleich über ±40 ms geglättet, was das Nachschwingen der Getriebe herausnimmt; über weniger, wo die Bewegungen einer Aufzeichnung dafür zu kurz sind (die 60-ms-Hübe des Vierarm-Deltas: ±30 ms), aber nie über weniger als eine Periode der niedrigsten Eigenschwingung der Maschine. Mit einem 1,2-mal schwereren Glied 2 und einem 1,3-mal schwereren Glied 3 ergab sich der Wert von Glied 2 zu +0,558 ± 0,025 bei wahren 0,565 (vor dem 14. November −9,4: Das starre Modell an den Winkeln der Motoren nahm die Verdrehung für die Bewegung der Glieder). Schwingen Sie deutlich unterhalb der Resonanz der Getriebe (am Arm schwingt Gelenk 2 bei etwa 9 Hz nach).

Eine Nutzlast, die während der Aufzeichnung gegriffen oder abgelegt wird, wird in den Momenten gefunden (keine Aufzeichnung hat eine Greiferspalte): Der Faktor der Nutzlast wird der Reihe nach vor und nach jeder Zeile angepasst, und die Zeile mit der kleinsten Quadratsumme ist der Schritt, wo sich die Faktoren davor und danach um mehr als sechs Standardfehler stärker unterscheiden als im Nachfahren der Konfiguration selbst (das die Nutzlast durchgehend hält). Am Delta ergab sich ein Greifen bei 3,5 s zu 3,503 s ± 0,001 s, der Faktor 0 davor und 1 danach auf 0,01 genau. Mehrere Schritte werden nacheinander gefunden, jeder in einem Abschnitt zwischen den schon gefundenen, bis zu acht: Ein Greifen bei 2,5 s und ein Ablegen bei 5,5 s ergaben sich zu 2,489 ± 0,019 s und 5,502 ± 0,002 s, × 0,006, 0,990 und 0,007 ± 0,015. Ein Schritt muss ein Zehntel der Aufzeichnung von ihren Enden und von den anderen Schritten entfernt liegen. An einem Portal oder einer Einzelachse (Anpassung je Achse) gibt ein Schritt jeder Achse eine eigene Spalte, die Kraft der Nutzlast ab dem Schritt; der Hinweis (`fit-axis-payload-step`) nennt seinen Zeitpunkt und die Änderung des Faktors der Nutzlast (+1 gegriffen, −1 abgelegt), ebenso die Zeilen `payload_step_s,<Achse>` und `payload_factor_change,<Achse>`, und die Werte der Achse sind die vor dem ersten Schritt.

### moves: Riemensteifigkeit ohne Frequenzgang

`fit --trace DATEI --stiffness` passt die Steifigkeit der Riemen (`belt.stiffness_ea_n` oder die mit `--stiffness-key` genannte Feder) daran an, wie die eigenen Bewegungen der Aufzeichnung nachschwingen: Die Konfiguration wird mit der Steifigkeit mal einem Faktor nachgefahren, und der gesuchte Faktor ist der, bei dem die Motormomente abzüglich ihres Mittels über ±10 ms zu denen der Aufzeichnung passen. Regelkreise, Filter und Reibung der Konfiguration dämpfen das Nachschwingen dabei wie an der Maschine, also genügt ein Zyklus, oder einige gewöhnliche Bewegungen an den Grenzen der Maschine; zuerst müssen die Massen stimmen. Was den Riemen anregt, ist der Ruck an den Rampen und, bei Fahrt, die Welligkeit und das Rastmoment des Motors, die durch die Eigenfrequenz laufen. Die Anpassung wird abgelehnt (`fit-move-not-excited`), wo der Standardfehler des Faktors über einem Zehntel von ihm liegt, der beste Faktor an einem Ende von 0,25 bis 4 liegt oder die Leistung des Nachschwingens in der Aufzeichnung unter dem 1,25-Fachen dessen liegt, was der angepasste Nachlauf davon übrig lässt (der Nachlauf erklärt einen Effektivwert von weniger als der Hälfte seines Rests: Die Bewegung schwingt nur in Höhe ihres Rauschens nach): An der Einzelachse wird eine Bewegung von 2 mm mit 1 m/s³ und 0,2 m/s² abgelehnt, zwei Bewegungen von 0,8 m an den Grenzen der Konfiguration ergeben 0,708 ± 0,015 bei einem Riemen von 0,7. Eine Frequenzgangmessung bleibt die bessere Messung, wo der Antrieb sie anbietet.

## 5. Exportieren und zuordnen

| Format | Export | Gelesen als | Was belegt ist |
| --- | --- | --- | --- |
| `sinamics` | Trace in Startdrive / TIA Portal: „Messung exportieren“ als CSV | Eine Tabelle: Die Zeile vor der ersten Zahlenzeile enthält die Namen, mit Einheiten in `[..]` oder `(..)` oder einer Einheitenzeile darunter; `;`, `,` oder Tab; Dezimalkomma, wo der Trenner kein Komma ist. | Siemens beschreibt nur, dass es den Export gibt, nicht seinen Aufbau. Die Testdatei ist eine Annahme. Das eigene Format `.ttrecx` (ein ZIP aus XML und Binärdaten, nur aus einem nachgebauten Leser bekannt) wird nicht gelesen. |
| `twincat` | TwinCAT 3 Scope View, Export als CSV mit vollem Kopf | Der Kopfblock aus Schlüssel-Wert-Paaren je Kanal (`Name`, `SymbolName`, `SampleTime[ms]`, `Unit`, ...), dann eine Zeit- und eine Wertspalte je Kanal, in ms ab dem Start (oder FILETIME-Stempel). Kanäle mit verschiedenen Abtastzeiten, aufgefüllte Zellen und die Zeile `EOF` werden verarbeitet. | Der Aufbau echter Exporte von Scope 3.4 (die Testdaten des Projekts pytcs). Die Werte werden wie exportiert genommen; ob Scope `ScaleFactor` und `Offset` vor dem Export anwendet, ist nicht belegt, prüfen Sie also einen Wert gegen den Antrieb. Die `.svdx` ist nicht beschrieben und wird nicht gelesen. |
| `codesys` | CODESYS-Trace: „Trace speichern“ als `.trace`, `.txt` oder `.trace.csv` | `.trace`: UTF-16-XML, `Values` und `Timestamps` je Variable, µs, wo `MicroSeconds` wahr ist, sonst ms. `.txt`: eine Zeitspalte mit ihrer Einheit im Kopf. `.trace.csv`: ein Datenblock je Variable. | Echte Exporte einer auf CODESYS V3.5 SP20 beruhenden Umgebung (MOVIRUN). In der `.trace.csv` wird µs daran erkannt, dass in `Flags` das Bit 32 gesetzt ist; das wurde in einem Export gesehen und ist nicht beschrieben. |
| `csv` | alles andere | wie `sinamics`, wobei `time` die Zeitspalte nennt | |

Kopieren Sie [datasets/template/map.toml](../../datasets/template/map.toml) und behalten Sie den Block Ihres Formats. Die Motoren der Zuordnung stehen in der Reihenfolge der Motoren der Maschine, wo gegen eine Konfiguration nachgefahren oder angepasst wird. Alle Signale werden (linear) auf ein gemeinsames Raster umgerechnet, mit dem Schritt der Lage des ersten Motors oder `sample_time_s`, über die Zeit, die alle abdecken. `time_unit` ersetzt die Einheit der Zeitspalte eines `csv`- oder `sinamics`-Exports (die Exporte von TwinCAT und CODESYS nennen ihre, die Zuordnung darf es dort nicht). Eine Zeitspalte ohne Einheit ist in Sekunden, es sei denn, ihr Schritt ist ein Antriebstakt in ms (ein ganzes Vielfaches von 125 µs ab 0,5): Ein Startdrive-Export in ms ohne Einheit wird dann in ms gelesen, mit einem Hinweis auf stderr; `time_unit = "s"` behält Sekunden. Die Daten sind die Zahlenzeilen am Ende der Datei, der Kopf ist die Zeile (und vielleicht eine Einheitenzeile) direkt darüber; Zeilen weiter oben, Metadaten wie `Sample time;0,001`, werden mit einem Hinweis übersprungen. Zeiten, die nicht steigen, werden mit Signal und Zeile abgelehnt. Ein falsch geschriebener Schlüssel wird abgelehnt, ebenso eine Einheit, die der Import nicht kennt, sofern nicht `scale` sagt, wie daraus N m werden.

Dann:

```text
sim-cli identify --trace trace.csv --map map.toml --out report.csv --overlay overlay.csv
sim-cli identify --trace step.csv --map map.toml --step-from 0.05 --step-to 0.25 --motor-inertia 3.6e-5
sim-cli identify --sweep response.csv
sim-cli fit MACHINE --trace cycle.csv --map map.toml
sim-cli fit delta-d3 --trace swing.csv --map map.toml
sim-cli fit MACHINE --trace cycle.csv --map map.toml --stiffness
```

`--motor N` wählt bei `identify` den Motor aus einer Aufzeichnung mit mehreren Motoren.

## 6. Den Bericht lesen

Eine Zeile je Größe: Wert, Standardfehler und das 95-%-Intervall (Wert ± 1,96 Standardfehler):

```text
quantity,of,value,standard_error,ci95_low,ci95_high
inertia_kg_m2,m,1.049089e-4,1.165e-7,1.046806e-4,1.051373e-4
coulomb_nm,m,8.483956e-2,3.080e-4,8.423579e-2,8.544332e-2
friction_model_fit_percent,m,9.839305e1,,,
```

- Die Standardfehler kommen aus der Kovarianz der kleinsten Quadrate, erweitert für Reste, die von Zeile zu Zeile korrelieren. Sie gelten, wenn das Modell stimmt. Wo es nicht stimmt (eine Reibung, die nicht Stribeck folgt, eine zweite Resonanz), ist der Fehler größer als angegeben: Vergleichen Sie die Anpassungen zweier Aufzeichnungen desselben Versuchs. An synthetischen Aufzeichnungen des statischen Reibungsmodells stimmte die Streuung von viskoser und Coulomb-Reibung und konstantem Moment über 12 Startwerte des Rauschens mit ihren Standardfehlern überein (Effektivwert der z-Werte unter 2); an Aufzeichnungen mit LuGre-Reibung und Regelkreisen lagen die Werte innerhalb von 5 Standardfehlern oder einigen Prozent bei den wahren.
- `*_fit_percent` sagt, wie gut das Modell die Aufzeichnung wiedergibt: 100 % × (1 − |gemessen − Modell| / |gemessen − Mittelwert|). Über 90 % für das Reibungsmodell am geglätteten Moment ist gut. Bei weniger sehen Sie sich den Vergleich (`--overlay`) an; ein periodischer Rest ist Rastmoment oder Welligkeit, ein Rest, der der Lage folgt, eine Last, die sich über den Hub ändert.
- `*_following_error_fit_percent` ist dasselbe für Sollwert − Ausgang, was mehr sagt, wo der Ausgang eng folgt. Es wird negativ, wo der Schleppfehler vor allem Rauschen ist.
- Eine Zeitkonstante von 0 ± eine Zeile heißt, dass die Aufzeichnung sie nicht auflösen kann: schneller aufzeichnen.
- Keine Zeile für Losbrechmoment, Stribeck-Drehzahl oder Vorgleitsteifigkeit: Die Aufzeichnung zeigte sie nicht deutlich (siehe die Versuche oben).

Was die Werte in der Konfiguration des Simulators sind: Die Gesamtträgheit ist der Rotor plus alles, was auf den Motor bezogen wird (`mass.*`, die Trägheiten von Riemenscheibe und Getriebe); die Reibungswerte sind die Summe aus Führung, Getriebe und Motorlagern an der Motorwelle. `sim-cli fit MASCHINE` teilt sie gegen eine Konfiguration nach Achsen auf.

`fit` schreibt den Wert der Konfiguration, den angepassten und dessen Standardfehler nebeneinander, den der Konfiguration aus derselben Schätzung an ihrem eigenen Nachfahren der Aufzeichnung, sodass herausfällt, was die Schätzung auf beiden Seiten falsch macht. An einem Delta, SCARA oder Arm sind die Zeilen `payload_factor` (1 für die Konfiguration) und je Motor `added_inertia_kg_m2` (nahe 0 für die Konfiguration), `viscous_friction_nm_s_rad`, `coulomb_friction_nm` und `constant_torque_nm`, an der Motorwelle und mit den Verlusten des Getriebes darin; die Hinweise nennen die Änderung. An einem Arm oder SCARA folgen je Glied `link_mass_factor` (1 für die Konfiguration) und `link_first_moment_x_kg_m` (`_y_`, `_z_`, nahe 0 für die Konfiguration), nur die, die die Aufzeichnung trennt; wo die Nutzlast während der Aufzeichnung gegriffen oder abgelegt wurde, `payload_factor_before`, `payload_factor_after` und `payload_step_s` (Zeitpunkt und Standardfehler) anstelle von `payload_factor`; bei mehreren Schritten gehören die Faktoren danach und ihre Zeilen zu `payload 1`, `payload 2`, ... Wellgetriebe verlieren ein Viertel dessen, was durch sie geht, und bei schwererer Nutzlast mehr: Das zeigt sich als mehr Coulomb-Reibung an dem Gelenk, das sie trägt, und lässt sich davon nicht trennen. `--stiffness` fügt `stiffness_factor` mit seinem Standardfehler hinzu und den Effektivwert des Nachschwingens in der Aufzeichnung sowie dessen, was der angepasste Nachlauf davon übrig lässt (das Rauschen, wo die Anpassung gut ist).

## 7. Was es nicht leistet

- Es sagt nicht, wo Reibung oder Trägheit sitzen (Führung, Getriebe, Motor): Das Moment eines Motors sieht die Summe.
- Spiel, eine zweite Resonanz oder eine Steifigkeit, die sich über den Hub ändert (die freie Länge eines Riemens), sind nicht im Zweimassenmodell; passen Sie nahe der Stellung an, in der die Maschine meistens arbeitet.
- Das Reibungsmodell ist statisch plus Vorgleiten; der Nachlauf der Reibung bei schnellen Umkehrungen wird nicht angepasst.
- Die Importe wurden an Dateien erprobt, die nach dem Aufbau der Hersteller gebaut sind, nicht an Dateien realer Antriebe dieses Projekts. Rechnen Sie damit, dass der erste echte Export eine Korrektur braucht; schicken Sie ihn (anonymisiert) bitte mit dem Issue.
