# Benutzerhandbuch

Ein Abschnitt je Aufgabe. Jeder nennt den Befehl, erklärt die Ausgabe und führt die Grenzen auf, die für diese Aufgabe zählen. Die Physik dahinter steht in der [Modellreferenz](modellreferenz.md), die Konfigurationsschlüssel stehen in der [Konfigurationsreferenz](../config-reference.md).

Die Physik dahinter steht in der [Modellreferenz](modellreferenz.md); die Konfigurationsschlüssel stehen in der [Konfigurationsreferenz](../config-reference.md) (englisch). Die englische Fassung dieses Handbuchs ist [user-guide.md](../user-guide.md).

- [Erste Schritte: der einfache Modus](#erste-schritte-der-einfache-modus)
- [Für alle Befehle gleich](#für-alle-befehle-gleich)
- [Einen Motor für einen Zyklus auslegen](#einen-motor-für-einen-zyklus-auslegen)
- [Eine reale Katalogmaschine prüfen](#eine-reale-katalogmaschine-prüfen)
- [Den leichtesten Motor finden](#den-leichtesten-motor-finden)
- [Einfluss unsicherer Parameter erkennen und mit Fehlerbändern beurteilen](#einfluss-unsicherer-parameter-erkennen-und-mit-fehlerbändern-beurteilen)
- [Einen Zyklus verkürzen](#einen-zyklus-verkürzen)
- [Einen Delta-Picker auslegen](#einen-delta-picker-auslegen)
- [Einen Linear-Delta auslegen](#einen-linear-delta-auslegen)
- [Einen Hexapod oder einen Seilroboter auslegen](#einen-hexapod-oder-einen-seilroboter-auslegen)
- [Einen Tripod auslegen](#einen-tripod-auslegen)

- [Einen Wickler auslegen](#einen-wickler-auslegen)
- [Eine Bahn fahren und den Bahnfehler ablesen](#eine-bahn-fahren-und-den-bahnfehler-ablesen)
- [Programme: G-Code und Roboterprogramme](#programme-g-code-und-roboterprogramme)
- [Prüfurteile, Suche und Optimierung auf einer Bahn](#prüfurteile-suche-und-optimierung-auf-einer-bahn)
- [Die Form der Bewegungen wählen](#die-form-der-bewegungen-wählen)
- [Regler einstellen und Input Shaping nutzen](#regler-einstellen-und-input-shaping-nutzen)
- [Eine Antriebsaufzeichnung nachfahren und Parameter anpassen](#eine-antriebsaufzeichnung-nachfahren-und-parameter-anpassen)
- [Sehen, wohin Moment und Energie gehen](#sehen-wohin-moment-und-energie-gehen)
- [Fehler und Verschleiß einspeisen](#fehler-und-verschleiß-einspeisen)
- [Signale aufzeichnen, Antriebe sperren](#signale-aufzeichnen-antriebe-sperren)
- [Eine SPS über OPC UA anbinden](#eine-sps-über-opc-ua-anbinden)
- [Das Modell in Simulink / Modelica über FMI nutzen](#das-modell-in-simulink--modelica-über-fmi-nutzen)
- [Die App bedienen](#die-app-bedienen)

In den Beispielen steht `sim-cli` für `cargo run -q --release -p sim-cli --`. Jede gezeigte Ausgabe stammt von dem Befehl, der darüber steht. Wo ein Befehl Meldungen ausgibt, lief er mit `--lang de`; in den Beispielen ist die Option der Kürze halber weggelassen. Die Spaltennamen der CSV-Ausgabe und die Namen der Prüfungen sind englische Bezeichner und in beiden Sprachen gleich.

## Erste Schritte: der einfache Modus

Du kennst dich mit Motoren und Antrieben wenig aus und möchtest eine Maschine ausprobieren? Dann fang hier an. Du brauchst
keine Befehle und kein Vorwissen. Starte die App (`sim-app`). Beim ersten Mal öffnet sie sich im einfachen Modus und zeigt
vier kurze Tipps. Siehst du stattdessen viele Reiter und Kurven, klicke oben links auf **Einfach**.

Links siehst du die Maschine. Ziehe mit der Maus, um sie von allen Seiten zu sehen, und drehe am Mausrad, um näher
heranzukommen. Rechts stehen drei Schritte.

**1. Was möchtest du bewegen?** Fünf Bilder stehen für fünf Arten von Arbeit: schieben, greifen, heben, drehen und
bearbeiten. Klicke auf eines, dann zeigen Karten, welche Maschinen das können und wofür jede gut ist. Ein Klick auf eine
Karte wählt sie aus.

**2. Deine Aufgabe.** Zwei bis fünf Regler: Wie schwer ist das Teil, wie weit muss es, wie lange darf eine Runde dauern?
Jeder Regler geht nur so weit, wie es für diese Maschine sinnvoll ist. Du kannst auch auf die Zahl klicken und tippen.
Halte die Maus still auf ein Wort, dann steht da, was es bedeutet.

**3. Ergebnis.** Drücke **Start**. Die Maschine läuft, und im Hintergrund wird berechnet, ob alles hält: Motor, Riemen,
Lager und so weiter. Dann sagt dir eine Ampel:

- **Grün:** Es klappt, und zwar auf Dauer. Alle Prüfungen wurden gemacht, und alle sind bestanden.
- **Gelb:** Bisher ist nichts falsch, aber etwas konnte nicht geprüft werden, oder du hast ein Teil kaputt gemacht,
  und die Maschine kommt damit zurecht. Der Text sagt, was es ist.
- **Rot:** So klappt es nicht. Der Text sagt, was nicht stimmt und was du versuchen kannst, zum Beispiel: „Der Motor wird
  zu heiß. Versuche ein leichteres Teil oder mehr Zeit pro Runde.“

Bei grüner oder gelber Ampel stehen darunter die großen Zahlen: Zeit pro Runde, Teile pro Stunde, Strom, Stromkosten pro
Jahr und wie weit die Maschine beim Halten neben dem Ziel steht. Bei roter Ampel, oder solange etwas kaputt ist, stehen
dort keine: Diese Teile bekommt niemand. Trage deinen eigenen Strompreis und deine Laufzeit ein: 0,20 € für die Kilowattstunde und
4000 Stunden sind nur geschätzt. Gezählt wird, was die Motoren ziehen. Steuerung, Licht und Druckluft kommen dazu.

Sobald die erste Runde gelaufen ist, meist nach weniger als einer Sekunde und bei den langsamsten Maschinen nach etwa vier, erscheint ein **erstes, grobes Ergebnis** und sagt
das auch: Die Maschine ist kalt gestartet und noch nicht in ihrem Takt, deshalb ist die Ampel dabei nie grün. Das endgültige
Ergebnis kommt von selbst und tritt an seine Stelle; ein Balken zeigt, wie weit es ist.

Ist die Ampel rot, drücke **Mach, dass es klappt**. Die App sucht eine Einstellung, die besteht: Sie repariert, was du
kaputt gemacht hast, versucht dann stärkere Motoren und dann ein ruhigeres Tempo. Dein Gewicht, dein Weg und deine Pausen
bleiben, wie sie sind. Danach sagt sie, was sie geändert hat, und **Änderung zurücknehmen** holt deine eigene Einstellung
zurück. Die erste Einstellung, die klappt, wird sofort übernommen; die App sucht dann weiter nach einer besseren, einem
stärkeren Motor oder einem schnelleren Tempo, und setzt sie an ihre Stelle, wenn es eine gibt. Abbrechen kannst du jederzeit
und behältst, was da ist. Findet sie nichts, sagt sie, was auch beim ruhigsten Tempo nicht hält und welche Regler du ändern
kannst.

**Mach etwas kaputt.** Lass den Riemen reißen, mach einen Motor schwach, lass ein Teil klemmen: Ein Klick macht es kaputt,
ein Klick repariert es. Das Ergebnis sagt dann zuerst, was das kaputte Teil bewirkt. Drücke **Neu starten** und sieh zu, was passiert. In echt geht dabei nichts zu Bruch.

**Zeig mir die Details** öffnet die Expertenansicht mit derselben Maschine und denselben Einstellungen, **Einfach** bringt
dich zurück. Hast du in der Expertenansicht etwas geändert, für das es keinen Regler gibt, sagt der einfache Modus das ganz
oben, und es gilt weiter.

Behalte im Kopf: Einige Grenzwerte sind geschätzt und nicht vom Hersteller; der einfache Modus sagt, wenn das so ist. Das
Ergebnis ist gut für einen ersten Eindruck. Bevor du etwas kaufst oder baust, lass es von jemandem prüfen, der sich mit
Maschinen auskennt. Die App merkt sich den Modus, deinen Strompreis und deine Laufzeit.

## Für alle Befehle gleich

```text
sim-cli COMMAND MACHINE [options]
```

`MACHINE` ist `t-gantry` (T-Portal) oder `single-axis` (Einzelachse); `sim-cli list` gibt beide aus. Diese Optionen kennt jeder Befehl außer `list`:

| Option | Wirkung |
| --- | --- |
| `--machine-file FILE` | An Stelle von `MACHINE`: eine in einer TOML- oder JSON-Datei beschriebene Maschine, ohne Rust-Code aus Bauteilen verschaltet (eine FMU davon trägt die Datei mit). Siehe [Maschinendateien](maschinendateien.md) |
| `--config FILE` | Diese Konfiguration statt der Standardkonfiguration der Maschine verwenden. Die Konfiguration der EXCT-30 ist `crates/machine-t-gantry/exct-30.toml` |
| `--motor ARTICLE` | Einen Motor aus dem Katalog Siemens S210 in die Konfiguration einsetzen, z. B. `1FK2205-4AF`. Setzt `parts.motor` |
| `--supply 230v` oder `400v` | Die Netzspannung, für die die Motordaten gelten. Setzt `parts.motor_supply`. Ohne Angabe gilt der Wert der Konfiguration |
| `--gearbox SIZE-FRAME-RATIO` | Ein Kataloggetriebe in die Konfiguration einsetzen (Baugröße-Flansch-Übersetzung), z. B. `NRK070-04-5`. Setzt `parts.gearbox` |
| `--set path=value` | Einen einzelnen Konfigurationswert ändern, z. B. `--set mass.payload_kg=3.0`. Mehrfach möglich. Wird nach den Bauteilen angewendet; einzelne Werte eines Katalogbauteils lassen sich so überschreiben; die Aufstellbedingungen eines Antriebs (`ratings.drive_ambient_c`, `drive_altitude_m`, `drive_pulse_frequency_hz`) vor ihnen, da der Antrieb beim Einsetzen abgemindert wird. Ein Schlüssel, den die Konfiguration nicht hat, wird angelegt, wo eine Konfigurationsdatei ihn haben darf: der eigene Wert eines Motors in `[drive.<id>]` und den anderen Tabellen je Motor (`--set drive.b.velocity_kp_nm_s_rad=0.05`) oder ein Schlüssel, den eine Datei ergänzen darf (die Bemessungswerte über die Standardkonfiguration hinaus, diese Bedingungen); jeder andere wird mit dem nächstliegenden Schlüssel abgelehnt |
| `--resize schlüssel=wert` | Ein Maß samt allem ändern, was daran hängt (Massen, Trägheiten, Steifigkeiten, Dämpfungen), z. B. `--resize geometry.upper_arm_m=0.5`. Mehrfach möglich; vor `--set`. Für Maschinen mit Maßgesetzen, heute der Dreiarm-Delta: siehe [Einen Delta-Picker auslegen](#einen-delta-picker-auslegen) |
| `--out FILE` | Die CSV-Daten in eine Datei schreiben statt auf die Standardausgabe. Die Datei wird neben dem Ziel geschrieben und darüber verschoben, wenn der Befehl sein Ergebnis hat; ein fehlschlagender Befehl lässt eine vorhandene Datei, wie sie war |
| `--lang en` oder `de` | Sprache der Meldungen. Die Spaltennamen der CSV-Ausgabe werden nicht übersetzt |
| `--catalog ORDNER` | Liest den Bauteilkatalog aus ORDNER, einer Kopie von [`catalog/`](../../catalog) mit derselben Schemaversion, statt des eingebauten; jede Tabelle des eingebauten Katalogs muss darin sein (eine ältere Kopie, der eine Tabelle fehlt, wird mit dem Dateinamen abgelehnt), und eine Tabelle, der eine Spalte fehlt oder deren Zeile weniger Felder hat als der Kopf, wird mit Dateiname und Spalte oder Zeile abgelehnt. Auch `sim-app` nimmt die Option |
| `--catalog-extra ORDNER` | Eigene Bauteile über dem Katalog (siehe „Eigene Bauteile“ unten) |

Regeln, über die man leicht stolpert:

- `--set` ändert nur Werte, die es gibt. Ein falsch geschriebener Schlüssel wird abgelehnt und der nächste Schlüssel genannt, wo einer nahe liegt (`Die Konfiguration enthält einen Wert, den diese Maschine nicht kennt: mass.cariage_kg (meinten Sie mass.carriage_kg?)`), ein Wert vom falschen Typ ebenso. Ein Wert außerhalb des Bereichs wird mit Pfad und Wert gezeigt, und mit der Grenze, wo eine Masse, ein Radius, eine Steifigkeit, Dämpfung, Nutzlast oder ein anderes gemeinsames Lesen der Konfiguration ihn abgelehnt hat (`Konfigurationswert liegt außerhalb des gültigen Bereichs: mass.payload_kg = -5 (darf nicht negativ sein)`, oder `(muss größer als 0 sein)`, oder die Grenze der endlichen Zahl vom Betrag höchstens 1e15); eine Prüfung an anderer Stelle zeigt nur den Wert.
- `--motor`, `--supply` und `--gearbox` brauchen eine Tabelle `[parts]` in der Konfiguration. Alle drei mitgelieferten Konfigurationen haben eine.
- Jede Option außer `--cycle`, `--time-optimal`, `--bands` und `--worst` erwartet einen Wert. Eine Option ohne ihren Wert wird abgelehnt (`Dieser Option fehlt ihr Wert: --time`), ebenso eine Option, die der Befehl nicht kennt, etwa eine falsch geschriebene (`Diese Option kennt der Befehl nicht: --cylce`). Eine Zahl muss endlich sein: `--time inf` wird abgelehnt. Ein Wert darf auch hinter einem Gleichheitszeichen stehen: `--time=0.5`.
- Ein Wort, das der Befehl nicht nimmt, wird abgelehnt, mit der Option, der es nahe kommt (`run single-axis cycle`: `meinten Sie --cycle?`); ein Befehl beurteilt eine Maschine auf einmal. Ebenso eine Datei, deren Endung nicht zu ihrem Inhalt passt: Ein Bericht endet auf `.pdf`, `.html` oder `.htm`, eine Tabelle auf `.csv` oder, als Excel-Arbeitsmappe, auf `.xlsx`.
- `--cycle`, `--move`, `--trajectory` und `--path` schließen einander aus (`Von diesen Optionen kann nur eine zugleich angegeben werden: --cycle --move`).
- Eine Konfigurationsdatei darf nur Schlüssel enthalten, die die Standardkonfiguration der Maschine hat: Ein falsch geschriebener Schlüssel wird abgelehnt (`Die Konfiguration enthält einen Wert, den diese Maschine nicht kennt: mass.cariage_kg`, hinter der Datei und der Zeile). Ausgenommen sind `[bounds]`, das seine eigene Prüfung hat, und `ratings.pulley_max_torque_nm`.
- Zahlen werden beim Lesen der Konfiguration geprüft. NaN und unendlich werden für jeden Wert abgelehnt, eine negative Zahl dort, wo die Größe nicht negativ sein kann (eine Nutzlast, eine Dämpfung, ein Spiel, die Vorspannung des Riemens), und eine Startpose außerhalb der Verfahrbereiche. Die Meldung nennt den Schlüssel: `Konfigurationswert liegt außerhalb des gültigen Bereichs: gearbox.backlash_rad`.
- Ein Fehler gibt eine Zeile auf der Fehlerausgabe aus; der Befehl endet mit dem Code 2.
- `sim-cli help` listet die Befehle, einen je Zeile, in der Sprache von `--lang`; `sim-cli help BEFEHL` (oder `sim-cli BEFEHL --help`) gibt die Optionen eines Befehls aus, `sim-cli help options` die, die jeder Befehl kennt, `sim-cli help paths` die Formate der Pfaddateien und `sim-cli help units` die Einheiten der Spalten. Ein Aufruf mit falschen oder fehlenden Argumenten nennt die Hilfe seines Befehls. `sim-cli --version` (oder `-V`) gibt die Version und den Git-Commit aus.
- Beendigungscodes: 0, wenn der Befehl lief und alles besteht, was er beurteilt; 1, wenn er lief und eine durchgefallene Zeile ausgegeben hat (`FAIL` in der Ergebnisspalte von `verdicts`, `margins`, bei den Prüfungen von `report`, `replay --tolerance` und `fit --within`, oder unter den Urteilen, die `stop` und `accuracy` auf der Fehlerausgabe ausgeben) oder wenn bei `analyze` die Antriebe abschalteten und die Zahlen dort enden; 2 bei einem Aufruf- oder Konfigurationsfehler. Die Tabelle wird vollständig ausgegeben, bevor der Code 1 ist; ein Skript kann also die Zeilen lesen und den Code prüfen. Die Standardkonfiguration des Brückenkrans fällt bei `residual-sway` absichtlich durch, `verdicts` endet bei ihr also mit 1.
- Ein Ergebnis, das nicht endlich ist (eine instabile Regelung ergibt `inf` oder `nan`, ebenso eine Wicklung, die ohne Ende heißer wird), wird nach der Tabelle auf der Fehlerausgabe genannt: `sim-cli margins MASCHINE` misst die Regelkreise.
- Verlangen die Achsgrenzwerte mehr von einem Motor, als die Antriebsdaten zulassen, geben Befehle, die unmittelbar eine Simulation starten (`run`), eine Warnung auf der Fehlerausgabe aus und laufen weiter:

  ```text
  $ sim-cli run t-gantry --set axis.x.max_velocity_m_s=2.0 --time 0.01 --out x.csv
  Die Achsgrenzwerte verlangen mehr Motordrehzahl, als der Antrieb zulässt: Motor A: 603.1848 > 542.7680
  Die Achsgrenzwerte verlangen mehr Motordrehzahl, als der Antrieb zulässt: Motor B: 603.1848 > 542.7680
  ```

  Verglichen wird die Motordrehzahl bei den höchsten Achsgeschwindigkeiten mit der Höchstdrehzahl des Motors `drive.max_speed_rad_s` und das Drehmoment des Starrkörpermodells bei den höchsten Achsbeschleunigungen mit dem Moment, das Motor und Antrieb bei dieser Drehzahl geben, jeweils für jede Kombination der Achsrichtungen.

### Woher kommt dieses Ergebnis?

Nach einem halben Jahr weiß niemand mehr, aus welcher Konfiguration eine Tabelle stammt. Deshalb schreibt das Programm es auf:

- Neben `--out ergebnis.csv` liegt `ergebnis.csv.source.toml`: Version und Git-Commit des Programms (`modified = true`, wenn der Quelltext seitdem
  geändert war), der Befehl, die SHA-256-Prüfsumme der Konfigurationswerte und des Katalogs, wie viele Zahlen der
  Konfiguration welche Quelle haben (`[sources]`: catalogue, derived, chosen, estimate, ...), jeder geschätzte oder nur vorläufige Wert und die
  ausgeschalteten Effekte. Im Bericht steht dasselbe auf einer eigenen Seite.
- `sim-cli --version` nennt den Commit. Ein ohne Git gebautes Programm sagt das.
- `sim-cli bundle ergebnis.zip verdicts t-gantry --config meine.toml` führt einen Befehl aus und packt alles in eine Zip-Datei (oder einen Ordner): die gelesenen
  Dateien, die Konfiguration mit den eingesetzten Katalogteilen, die benutzten Katalogzeilen und die Ergebnisse.
- `sim-cli rerun ergebnis.zip` rechnet es noch einmal und sagt zu jedem Ergebnis, ob die Zahlen gleich sind: Beendigungscode 1, wenn eines abweicht,
  dazu wie viele Werte und um wie viel höchstens. Ist das Programm oder der Katalog ein anderer als damals, sagt es das. Der Lauf
  bleibt im Ordner des Pakets: Ein vollständiger Pfad, ein Laufwerk, ein Netzwerkpfad, ein `..` nach draußen oder eine Verknüpfung wird abgelehnt,
  bevor etwas geöffnet wird, egal wo der Name steht. Ebenso ein Paket mit einer `.toml`- oder `.json`-Datei, die sich nicht lesen lässt.
- `bundle` nennt jede Datei, die es aufnimmt. Sehen Sie die Liste durch, bevor Sie das Paket weitergeben, vor allem bei einer fremden Konfiguration:
  Eine Datei, die sie nennt, geht mit.
- Eine von der Konfiguration genannte Datei über 100 MB, oder etwas anderes als eine gewöhnliche Datei, bekommt keine Prüfsumme; das Ergebnis sagt es
  (`not_hashed`).

### Eine ältere Konfigurationsdatei

Eine Datei einer älteren Version wird so gelesen, wie die heutige sie schreiben würde. Jede Änderung wird genannt, zum Beispiel
`Ältere Datei, ein Wert heißt jetzt anders: meine.toml: tool_gearbox -> gearbox.4`. Effekte und Werte, die es noch nicht gab, werden so gesetzt,
dass die Simulation rechnet wie vorher. `sim-cli upgrade meine.toml` schreibt die Datei in der neuen Form mit deinen Kommentaren, `--out ANDERE` in eine
andere Datei. Das gilt für Konfigurationen, Maschinendateien, Aufgaben, Projekte, Linien und die Einstellungen der App. Eine Datei aus einer
neueren Version wird abgelehnt: Dann das Programm aktualisieren.

## Einen Motor für einen Zyklus auslegen

Der Zyklus ist die Liste der `[[cycle.segment]]` in der Konfiguration: Zielpose, Verweilzeit und ob die Nutzlast bei der Ankunft angehängt ist. Um ihn zu ändern, bearbeiten Sie eine Kopie der Konfiguration; mit `--set` lässt sich der Zyklus nicht ändern.

```text
$ sim-cli analyze t-gantry
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,belt_tension_min_n,belt_tension_max_n,rms_current_a,winding_rise_k,energy_in_j,energy_regenerated_j,peak_regenerated_power_w,largest_regeneration_j,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,dwell_error_peak_m,path_angle_error_peak_rad,path_angle_error_rms_rad,tracking_angle_error_peak_rad,dwell_angle_error_peak_rad,cubic_mean_torque_nm,braking_resistor_energy_j,braking_resistor_mean_power_w,dc_link_peak_voltage_v,belt_slack_time_s,radial_load_peak_n,guide_load_peak_n,guide_life_km,mains_energy_j,guide_life_h,pulley_bearing_life_h,gearbox_life_h,belt_tooth_utilisation,gearbox_gearing_life_h,motor_bearing_life_h,housing_rise_k,drive_overload,torque_unit,speed_unit
a,6.080000,0.783081,0.285983,201.3754,0.2090,0.2252,156.28,282.08,0.2684,3.71,233.700,2.293,25.83,1.341,1.276e-4,6.899e-5,1.936e-4,8.174e-5,0.000e0,0.000e0,0.000e0,0.000e0,0.346461,0.000,0.000,572.60,0.0000e0,5.4369e2,1.8794e2,4.8945e8,0.000,5.1588e8,3.3234e4,3.9083e11,1.8834e-1,,,0.00,0.0000,N m,rad/s
b,6.080000,0.697947,0.269102,201.3875,0.1862,0.2119,156.28,282.08,0.2525,3.28,214.714,2.989,33.76,1.993,1.276e-4,6.899e-5,1.936e-4,8.174e-5,0.000e0,0.000e0,0.000e0,0.000e0,0.320162,0.000,0.000,587.77,0.0000e0,5.4369e2,1.8794e2,4.8945e8,0.000,5.1588e8,3.3168e4,6.0082e11,1.5704e-1,,,0.00,0.0000,N m,rad/s
```

Der Simulator startet den Zyklus, lässt den ersten Durchlauf verstreichen und misst den zweiten. Je Motor entsteht eine Zeile. Spalten, die die ganze Maschine beschreiben und nicht einen Motor, wiederholen sich in jeder Zeile.

| Spalte | Einheit | Bedeutung |
| --- | --- | --- |
| `cycle_s` | s | Dauer des gemessenen Durchlaufs (Zykluszeit) |
| `peak_torque_nm` | N m | Spitzenmoment: größter Betrag des Motormoments (aus dem Wicklungsstrom, an der Motorwelle) |
| `rms_torque_nm` | N m | Effektivmoment des Motors über den Durchlauf |
| `peak_speed_rad_s` | rad/s | Größter Betrag der Motordrehzahl |
| `utilisation` | Anteil | Genutzter Anteil der Drehmoment-Drehzahl-Kennlinie: größtes Verhältnis zwischen dem Moment, das der Drehzahlregler verlangt (vor der Momentengrenze), und dem Moment, das die Kennlinie bei dieser Drehzahl hergibt. Über 1 verlangt der Zyklus mehr, als die Kennlinie hergibt: Der Antrieb fährt an seiner Momentengrenze, und die Achse bleibt zurück |
| `thermal_utilisation` | Anteil | Effektivmoment geteilt durch `drive.rated_torque_nm`. Nur zur Information; die Prüfung `motor-thermal` beurteilt die Übertemperatur der Wicklung, und die beruht auf `motor.rated_current_a` |
| `belt_tension_min_n`, `_max_n` | N | Kleinste und größte Riemenkraft in einem beliebigen Riementrum, einmal je Millisekunde betrachtet. Gilt für die ganze Maschine |
| `rms_current_a` | A | Effektivwert des Wicklungsstroms |
| `winding_rise_k` | K | Übertemperatur der Wicklung, eingeschwungen: der Wert, auf den sie sich einstellt, wenn sich dieser Zyklus lange wiederholt |
| `energy_in_j` | J | Aufgenommene Energie: elektrische Energie, die die Wicklung bei positiver Leistung aufgenommen hat |
| `energy_regenerated_j` | J | Rückgespeiste Energie beim Bremsen |
| `peak_regenerated_power_w` | W | Höchste rückgespeiste Leistung |
| `largest_regeneration_j` | J | Größte Energie, die in einer einzelnen Bremsung zurückgespeist wurde (ein ununterbrochener Abschnitt negativer Leistung) |
| `path_error_peak_m`, `_rms_m` | m | Bahnfehler: Abstand des Werkzeugs von der Bahn, die sein Sollwert gezeichnet hat, in den Achsen in m (sein Ort). Gilt für die ganze Maschine |
| `tracking_error_peak_m` | m | Größter [Lagefehler des Werkzeugs](modellreferenz.md#lagefehler-des-werkzeugs): Abstand des Werkzeugs von der Stelle, an der sein Plan im selben Augenblick war, in den Achsen in m. Gilt für die ganze Maschine |
| `dwell_error_peak_m` | m | Größter Abstand vom Ziel beim Verweilen, gemessen in der zweiten Hälfte einer Verweilzeit, in den Achsen in m. Gilt für die ganze Maschine |
| `path_angle_error_peak_rad`, `_rms_rad`, `tracking_angle_error_peak_rad`, `dwell_angle_error_peak_rad` | rad | Dieselben drei für die Achsen in rad (die Drehung des Werkzeugs: c des D4 und des SCARA, die Orientierung eines Arms oder seine Gelenke, der Rundtisch), getrennt: Meter und Radiant werden nie addiert. 0 bei einer Maschine ohne solche Achse. Gilt für die ganze Maschine |
| `cubic_mean_torque_nm` | N m | Kubisches Mittel des Moments: dritte Wurzel aus dem Mittelwert der dritten Potenz des Moments, gewichtet mit der Drehzahl, und zwar des Motormoments. Die Prüfung `gearbox-continuous` bildet dasselbe Mittel aus dem Getriebe-Abtriebsmoment |
| `braking_resistor_energy_j` | J | Energie, die der simulierte Bremswiderstand in Wärme umgesetzt hat. 0 ohne `effects.dc_link` |
| `braking_resistor_mean_power_w` | W | Diese Energie geteilt durch die Zykluszeit |
| `dc_link_peak_voltage_v` | V | Höchste Zwischenkreisspannung. Bleibt ohne `effects.dc_link` bei `drive.bus_voltage_v` |
| `belt_slack_time_s` | s | Zeit, in der irgendein Riementrum ohne Riemenkraft war. Gilt für die ganze Maschine |
| `radial_load_peak_n` | N | Größte Radialkraft des Riemens auf eine Scheibenwelle. Gilt für die ganze Maschine |
| `guide_load_peak_n` | N | Größte Führungsbelastung, und zwar der Führung mit der höchsten äquivalenten Belastung. Gilt für die ganze Maschine. Leer, mit den drei Führungsspalten, wo das Modell keine Last quer auf eine Führung legt (eine senkrechte Achse ohne Überhang wie der Induktionslift: bis zum 14. Dezember 2026 stand dort 0 und beide Lebensdauern `inf`); der Fehlerkanal sagt es, und `guide-load` und `guide-life` werden nicht bewertet |
| `guide_life_km` | km | L10 = (C / P)³ · 50 km für diese Führung. Leer ohne `ratings.guide_dynamic_load_rating_n` |
| `mains_energy_j` | J | Mit `effects.regenerative_supply`: Energie, die das Line Module über den Durchlauf ins Netz zurückgespeist hat (nach seinem Wirkungsgrad); die Aufnahme steht nicht darin (`energy_in_j`). Ohne 0 |
| `guide_life_h` | h | `guide_life_km` geteilt durch die mittlere Geschwindigkeit der Achse dieser Führung. Für die ganze Maschine |
| `pulley_bearing_life_h` | h | Nominelle Lebensdauer des Lagers, das den Riemenzug an der Scheibenwelle dieses Motors trägt: (C / P)³ · 10⁶ / (60 n), C = `ratings.pulley_bearing_load_rating_n`, P das mit der Drehzahl gewichtete kubische Mittel der Radialkraft, n die mittlere Drehzahl der Scheibe in 1/min; mal dem a_ISO der ISO 281 für Schmierung und Verschmutzung, wo die Konfiguration die vier Werte dafür hat |
| `gearbox_life_h` | h | Lebensdauer der Planetenlager des Getriebes nach der Formel von Siemens, 20000 h · (n2B / n2) · (M2N / M2eq)^(10/3). Leer ohne `ratings.gearbox_rated_torque_nm` und `gearbox_reference_speed_rpm` (die EXCT-30 hat kein Getriebe) |
| `belt_tooth_utilisation` | Anteil | Zahnbelastung des Riemens an der Scheibe dieses Motors geteilt durch das, was seine Zähne bei der Drehzahl der Scheibe zulassen (Verfahren von Megadyne, mit `ratings.belt_service_factor`), das Höchste im Zyklus. Keine Lebensdauer: kein Riemenhersteller veröffentlicht eine |
| `gearbox_gearing_life_h` | h | Lebensdauer der Verzahnung des Getriebes aus dem Moment über seinem Nennmoment (Palmgren–Miner mit den zwei Momentangaben von Siemens). Leer, wo der Zyklus das Getriebe nie über `ratings.gearbox_rated_torque_nm` bringt |
| `motor_bearing_life_h` | h | Lebensdauer der Motorlager unter dem Riemenzug. Nur wo die Scheibe auf der Motorwelle sitzt (`ratings.motor_bearing_load_rating_n` gesetzt, kein Getriebe); von den mitgelieferten Konfigurationen nur bei der EXCT-30 |
| `housing_rise_k` | K | Mit `effects.motor_thermal_nodes`: die Übertemperatur, auf der Ständer und Gehäuse des Motors einschwingen, die der Wicklung mal dem Anteil des Gehäuses am Wärmewiderstand; ohne 0 |
| `drive_overload` | 1 = Bemessungsstrom dauernd | Mit `effects.drive_overload`: das Höchste, was das thermische Abbild (i²t) des Antriebs erreicht, wenn sich der Zyklus lange wiederholt; ohne 0 |
| `torque_unit`, `speed_unit` | | Die Einheit der Moment- und Drehzahlspalten: `N m` und `rad/s`, an einem Linearmotor `N` und `m/s` |

Die genauen Definitionen stehen in der [Modellreferenz](modellreferenz.md#größen-der-analyse).

`--points FILE` schreibt zusätzlich die Betriebspunkte, einen je Millisekunde und Motor (`motor,speed_rad_s,torque_nm`), um sie über der Drehmoment-Drehzahl-Kennlinie aufzutragen.

Danach beurteilen Sie den Zyklus:

```text
$ sim-cli verdicts t-gantry
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result,unit,source,note
motor-peak,a,0.2090,1.000,ok,1,derived,
motor-thermal,a,3.712,100.0,ok,K,catalogue,
motor-s1,a,0.2860,1.270,ok,N m,catalogue,
motor-speed,a,201.4,542.8,ok,rad/s,derived,
drive-current,a,0.2684,1.200,ok,A,catalogue,
drive-peak-current,a,0.7380,4.200,ok,A,catalogue,
gearbox-radial-load,a,536.5,1600,ok,N,catalogue,
gearbox-continuous,a,0.7969,110.0,ok,N m,catalogue,
gearbox-input-speed,a,1923,7000,ok,rpm,catalogue,
gearbox-peak,a,2.132,176.0,ok,N m,catalogue,
pulley-bearing-life,a,33234,20000,ok,h,catalogue,
gearbox-life,a,390827677228,20000,ok,h,catalogue,life-above-1e6-h
belt-tooth-load,a,0.1883,1.000,ok,1,catalogue,
dc-link-energy,a,1.342,11.15,ok,J,estimate,
dc-link-overvoltage,a,572.6,820.0,ok,V,catalogue,
...
settling,,0.00008174,0.0001000,ok,m,fixed,
brake-reserve,a,0.1391,2.031,ok,N m,catalogue,
brake-reserve,b,0.1391,2.031,ok,N m,catalogue,
belt-tension,,282.1,1805,ok,N,catalogue,
belt-least-tension,,156.3,0,ok,N,chosen,
self-collision,,0.02499,0,ok,m,chosen,
guide-load,,187.9,23470,ok,N,catalogue,
guide-life,,515883141,20000,ok,h,catalogue,life-above-1e6-h
thermal-warm-start,,0.00002383,0.1000,ok,K,fixed,
These checks rest on a limit that is an estimate, a placeholder or a value no tag names: dc-link-energy. Run with --bands to see whether they hold with the uncertain values at their bounds; a value without bounds in [bounds] is tested at its own value only.
```

Die letzten drei Spalten (seit dem 13. Dezember 2026, hinter den fünf, die ein Skript vielleicht schon liest) sagen, worauf
eine Zeile beruht:

- `unit`: Einheit von Wert und Grenze (Tabelle unten; `1` ist ein Anteil oder eine Anzahl). Eine eigene Prüfung der
  Maschine hat die Einheit ihres Signals.
- `source`: woher die Grenze stammt, die schwächste der Angaben dahinter (bei einer Lebensdauer die Tragzahl, aus der
  sie berechnet wird; die geforderte Lebensdauer selbst ist eine Anforderung), so wie die Kommentare der Konfiguration
  sie kennzeichnen: `catalogue` (ein Herstellerdokument oder von einem in `[parts]` genannten Teil mitgebracht), `cad`,
  `derived` (aus gedruckten Werten berechnet, etwa die Wicklung eines 1FK2),
  `fixed` (durch die Prüfung selbst festgelegt: der Anteil 1 der Kennlinie, kein Zahnsprung; oder eine Anforderung,
  `[requirement]`: die geforderte Lebensdauer), `chosen` (eine Entscheidung der Konstruktion: Geometrie, Aufgabe,
  Verstärkungen), `set` (`--set`), `not-stated` (ohne Kennzeichen), `estimate` (auch ein
  Kommentar, der Katalog und Schätzung nennt) oder `placeholder` (ein Kommentar nennt sie Platzhalter). Eine
  Getriebe-Nenngröße, die ein in `[parts]` genanntes Katalog-Getriebe nicht mitbringt, wird aus der Datei behalten und
  beurteilt das neue Getriebe: `estimate`. Ein Bestehen mit `estimate` oder `placeholder` ist kein Bestehen auf
  Katalogdaten.
- `note`: Kennungen, mit `;` getrennt. `life-above-1e6-h`: eine Lebensdauer über 10^6 h (114 Jahre). Die Zahl bleibt
  in der CSV, sagt aber nur, dass das Teil auf diesem Zyklus nicht verschleißt: Die Formeln der Tragzahlen sind so weit
  draußen nicht angepasst, darum zeigen Bericht, App und Browser "> 1e6" und keine Reserve. `link-full`:
  `dc-link-energy` an seiner Grenze, mit einem Bremswiderstand, der den Rest nimmt; das ist kein Wert "an der Grenze".
  `within-numerical-error`: siehe `--numerics` unten. `fails-within-bounds` und `only-at-bounds`: siehe die Fehlerbänder
  unten. `check-note-<check>`: die eigenen Worte der
  Maschine, z. B. beim Kran `rope-min-tension`, dessen Wert der Fehlbetrag unter der kleinsten Seilkraft in N ist, nicht
  die Seilkraft.

Auf dem Fehlerkanal stehen die Prüfungen, nach denen die Konfiguration fragt, die aber nicht bewertet wurden, jeweils
mit Grund: eine Nenngröße fehlt neben anderen derselben Prüfung (eine Konfiguration mit `required_life_h` und dem
Nennmoment eines Getriebes, aber ohne `gearbox_reference_speed_rpm`, wie die des Wicklers bis zum 14. Dezember 2026:
`gearbox-life (unwind): not judged: needs ratings.gearbox_reference_speed_rpm`), keine Achse dieser Art (`settling` beim sechsachsigen Arm, der keine Achse in m
hat), keine Verweilzeit im Durchlauf (`settling` in einer Förderband-Konfiguration, deren Griff dem Band folgt: bis zum
14. Dezember 2026 stand dort 0 gegen die Toleranz, bestanden), keine Bewegung des Sollwerts (`tracking`),
oder nur von `sim-cli stop` bewertet (`stopping-distance`, `brake-work` und, mit
simuliertem Zwischenkreis, `stop-dc-link`, wo die Konfiguration den Halt bewertet). `self-collision: cannot happen: ...`
ist eine Antwort, keine Lücke: Die Maschine kann nach ihrer Bauart nicht mit sich selbst zusammenstoßen (ein Schlitten auf
einer geraden Führung, ein Teil auf einer Achse), und die Zeile sagt, warum. Eine Prüfung, von deren Nenngrößen
die Konfiguration keine hat, wird nicht gefragt und nicht genannt; ebenso wenig `gearbox-life` bei einem
Wellgetriebe, das `strain-wave-life` bewertet. Eine nicht bewertete Prüfung ist kein Fehlschlag: Der Exit-Code bleibt
dafür 0, und wo sie hier bewertet werden könnte und es nicht wird (eine Kennzahl fehlt, oder nur `sim-cli stop` bewertet sie), meldet `report` „keine Prüfung durchgefallen, N nicht bewertet“ statt „alle Prüfungen bestanden“; eine Prüfung, für die Maschine oder Zyklus nichts zu bewerten haben, steht in der Liste, zählt aber nicht. Danach, ohne `--bands`, die Prüfungen, deren Grenze eine
Schätzung, ein Platzhalter oder ein Wert ohne Kennzeichnung ist; ein Lauf mit `--bands` prüft sie an ihren Grenzen
(ein Wert ohne Grenzen in `[bounds]` nur an seinem eigenen Wert).

Zuletzt stehen die Effekte der wirklichen Maschine, die das Ergebnis weglässt, weil die Konfiguration sie abgeschaltet hat, mit
der Größe derer, die sich in Ruhe ausrechnen lassen: am Werkzeug gegen die Toleranz des Einschwingens (die Durchbiegung des Balkens,
das halbe Spiel, der halbe Leerweg), am Motor gegen sein Bemessungsmoment (das Schleppmoment des Getriebes, das Losbrechen der
Welle). Die anderen werden ohne Größe genannt: `sim-cli full-physics` lässt den Zyklus mit ihnen laufen. `analyze` sagt dasselbe; im
Bericht steht es nach den Prüfungen, in der App in der Tabelle des Zyklus, in Python als `left_out`, über MCP in `check_sizing`.

Die Namen der Prüfungen sind Bezeichner. In der App heißt jede Prüfung so, wie in der zweiten Spalte angegeben.

| Prüfung | Name in der App | Wert | Grenze | Einheit |
| --- | --- | --- | --- | --- |
| `motor-peak` | Genutzter Anteil der Drehmoment-Drehzahl-Kennlinie | `utilisation` (das verlangte Moment, nicht das abgegebene) | 1 | Anteil |
| `motor-thermal` | Übertemperatur der Wicklung, eingeschwungen | `winding_rise_k` (mit `effects.motor_thermal_nodes` die des Wicklungsknotens, die dort einschwingt, wo der eine Knoten es tut) | `motor.rated_temperature_rise_k` | K |
| `motor-s1` | Effektivmoment bei mittlerer Drehzahl gegen die S1-Kennlinie | `rms_torque_nm` bei der mittleren Drehzahl des Zyklus, wie Siemens einen Zyklus auslegt | die S1-Kennlinie dort: die Kennlinie des Herstellers (`motor.s1_curve_*`, die ein benannter S210-Motor mitbringt), sonst das Stillstandsmoment k_t `motor.stall_current_a` im Stillstand, gerade bis `drive.rated_torque_nm` bei Bemessungsdrehzahl | N m |
| `motor-speed` | Motordrehzahl, Spitze | `peak_speed_rad_s`, wo die Konfiguration `drive.max_speed_rad_s` angibt (ein Katalogmotor setzt sie) | `drive.max_speed_rad_s` | rad/s |
| `drive-overload` | Thermisches Abbild des Antriebs, Spitze, gegen seine Auslöseschwelle | `drive_overload`, nur mit `effects.drive_overload` | die Auslöseschwelle des Abbilds, r² − (r² − 1) exp(−`ratings.drive_max_current_time_s` / `drive_overload_time_constant_s`), r = Maximal- durch Bemessungsstrom | 1 = Bemessungsstrom dauernd |
| `pulley-torque` | Moment an der Riemenscheibe | Spitze des Getriebe-Abtriebsmoments (Signal `gearbox.<motor id>.output_torque`) | `ratings.pulley_max_torque_nm` | N m |
| `gearbox-continuous` | Getriebe-Abtriebsmoment, kubisches Mittel | kubisches Mittel des Getriebe-Abtriebsmoments, gewichtet mit der Drehzahl | `ratings.gearbox_rated_torque_nm` | N m |
| `gearbox-input-speed` | Getriebe-Antriebsdrehzahl, Spitze | höchste Motordrehzahl | `ratings.gearbox_max_input_speed_rpm` | 1/min |
| `gearbox-thermal-speed` | Getriebe-Antriebsdrehzahl, wärmegleiches Mittel über den Zyklus | (Mittel von \|n1\|^(5/3), Pausen eingeschlossen)^(3/5): die stetige Drehzahl, bei der das Schleppmoment des Getriebes (∝ n^(2/3), Palmgren) dieselbe Wärme macht; mindestens das zeitliche Mittel der Hersteller. n1N gilt bei T2N und 20 °C Umgebung, in der Betriebsart, für die sein Hersteller es angibt (zyklisch S5 bei WITTENSTEIN, S1 bei Neugart; siehe den Katalog-Leitfaden); eine wärmere Umgebung wird nicht angerechnet | `ratings.gearbox_rated_input_speed_rpm` (n1N) | 1/min |
| `gearbox-peak` | Getriebe-Abtriebsmoment, Spitze | Spitze des Getriebe-Abtriebsmoments, in jedem Simulationsschritt betrachtet | `ratings.gearbox_max_torque_nm` | N m |
| `dc-link-energy` | Größte Bremsenergie in den Zwischenkreis | Energie in die Zwischenkreiskondensatoren | Raum zwischen der Zwischenkreisspannung (`drive.bus_voltage_v`) und der Einschaltspannung des Bremswiderstands | J |
| `braking-resistor-continuous` | Bremswiderstand, mittlere Leistung | mittlere Leistung am Bremswiderstand | `ratings.braking_resistor_continuous_w` | W |
| `braking-resistor-peak` | Bremswiderstand, Spitzenleistung | Spitzenleistung am Bremswiderstand | `ratings.braking_resistor_peak_w` | W |
| `dc-link-overvoltage` | Höchste Zwischenkreisspannung | höchste Zwischenkreisspannung (nur mit `effects.dc_link`) | `ratings.dc_link_overvoltage_v` | V |
| `drive-trip` | Antrieb durch die Überwachung ausgelöst | ein Antrieb hat durch seine Überwachung ausgelöst (nur mit `effects.drive_monitoring`): der Lauf endet am Auslösen; die Zeile gibt es nur nach einem solchen Auslösen, und sie besteht nicht | keine | |
| `settling` | Abstand vom Ziel beim Verweilen | `dwell_error_peak_m` | `ratings.settling_tolerance_m` | m |
| `settling-angle` | Verdrehung gegen das Ziel beim Verweilen | `dwell_angle_error_peak_rad` | `ratings.settling_tolerance_rad` | rad |
| `tracking` | Abstand vom Sollwert in der Bewegung | `tracking_error_peak_m` | `ratings.tracking_tolerance_m` (keine mitgelieferte Konfiguration setzt ihn) | m |
| `tracking-angle` | Verdrehung gegen den Sollwert in der Bewegung | `tracking_angle_error_peak_rad` | `ratings.tracking_tolerance_rad` (keine mitgelieferte Konfiguration setzt ihn) | rad |
| `part-slip` | Rutschweg des Teils im Griff | größter Rutschweg des Teils im Griff (mit `effects.gripper_dynamics`; 1000: verloren) | `ratings.part_slip_tolerance_m` | m |
| `part-placed` | Abstand des Teils von seinem Platz beim Ablegen | wie weit das Teil beim Ablegen neben seinem Platz im Griff stand (mit `effects.gripper_dynamics`) | `ratings.part_place_tolerance_m` | m |
| `brake-reserve` | Moment, das die Haltebremse gegen die Schwerkraft hält | Moment in Ruhe in der ungünstigsten Pose mit Nutzlast (mit `effects.holding_brake`) | das untere Ende des Bremsmoments durch `safety.brake_reserve` | N m |
| `gripper-hold` | Kraft, die das gehaltene Teil vom Sauggreifer verlangt | das Meiste von m (a_z + g) + m \|a_xy\| / μ (mit einem Sauggreifer in `[gripper]`) | seine Haltekraft A p_hold durch `ratings.gripper_safety_factor` | N |
| `belt-tension` | Größte Riemenkraft | größte Riemenkraft | `ratings.belt_max_tension_n` | N |
| `belt-least-tension` | Kleinste Riemenkraft | kleinste Riemenkraft | `ratings.belt_min_tension_n` | N |
| `gearbox-radial-load` | Radialkraft auf eine Scheibenwelle, Spitze | `radial_load_peak_n` | `ratings.shaft_max_radial_load_n` | N |
| `guide-load` | Größte Führungsbelastung | `guide_load_peak_n` | `ratings.guide_max_load_n` | N |
| `pulley-bearing-life` | Lebensdauer des Lagers der Scheibenwelle | `pulley_bearing_life_h` | `ratings.required_life_h` | h |
| `gearbox-life` | Lebensdauer der Planetenlager des Getriebes | `gearbox_life_h` | `ratings.required_life_h` | h |
| `gearbox-gearing-life` | Lebensdauer der Verzahnung des Getriebes | `gearbox_gearing_life_h` (nur wo der Zyklus das Nennmoment überschreitet) | `ratings.required_life_h` | h |
| `motor-bearing-life` | Lebensdauer der Motorlager | `motor_bearing_life_h` | `ratings.required_life_h` | h |
| `guide-life` | Lebensdauer der Führung | `guide_life_h` | `ratings.required_life_h` | h |
| `belt-tooth-load` | Zahnbelastung des Riemens | `belt_tooth_utilisation` | 1 | Anteil |
| `gearbox-thermal` | Übertemperatur des Getriebes, eingeschwungen | Endwert des wärmsten Getriebes im Zyklus (nur mit `effects.part_heating`; keine bei Direktantrieb) | `thermal.gearbox_max_rise_k` | K |
| `guide-thermal` | Übertemperatur der Führung, eingeschwungen | Endwert der wärmsten Führung im Zyklus (nur mit `effects.part_heating`) | `thermal.guide_max_rise_k` | K |
| `belt-tooth-jump` | Zahnsprünge des Riemens im Zyklus | wie oft die Zähne des Riemens über eine angetriebene Scheibe gesprungen sind (nur mit `effects.belt_tooth_jump`) | 0 | Anzahl |
| `belt-span-resonance` | Erste Eigenform eines Riementrums, Abstand von einer Anregung bei konstanter Geschwindigkeit (Anteil) | wie nahe die erste Quereigenfrequenz eines freien Trums dem kam, was der Antrieb anregt, bei konstanter Geschwindigkeit, als Anteil der Eigenfrequenz (nur mit `effects.belt_span_vibration`); besteht ab dem Grenzwert | `ratings.belt_span_resonance_band` | Anteil |
| `thermal-warm-start` | Warmstart: eingeschwungene gegen anfängliche Übertemperatur des Durchlaufs, größter Unterschied; schwingt kein Durchlauf dort ein, wo er beginnt: der Anfang gegen die Übertemperatur, die die Durchläufe im Mittel halten | wie weit die Übertemperaturen am Anfang des gemessenen Durchlaufs von den eingeschwungenen abliegen oder, wo kein Durchlauf dort einschwingt, wo er beginnt, von denen, die die Durchläufe im Mittel halten (nur mit `effects.thermal_warm_start`, wo etwas, das sich erwärmt, auf den Lauf zurückwirkt) | 0,1 | K |
| `thermal-cycle-repeat` | Warmstart nicht konvergiert: zwei Durchläufe, bei denselben Übertemperaturen begonnen, wie weit sie auseinander einschwingen | nur wo der Warmstart weder je Durchlauf noch über eine Periode konvergierte; über dem Grenzwert wiederholt sich die Bewegung des Zyklus nicht (eine Last, die vom Durchlauf davor noch pendelt), was keine Starttemperatur einschwingen lässt | 0,1 | K |

Grenzen bei dieser Aufgabe:

- Welcher thermische Start verwendet wurde, steht im Fehlerstrom (`Thermischer Start: kalt` oder `warm`) und in der Zeile `thermal-warm-start`. Mit `effects.thermal_warm_start` (in den mitgelieferten Konfigurationen an) läuft der gemessene Durchlauf mit den Wicklungen und, mit `effects.thermal_feedback`, den Getrieben und Führungen bei den Übertemperaturen, auf die sie bei lange wiederholtem Zyklus einschwingen; sie werden durch Wiederholen des Zyklus gefunden (höchstens 4 Warmdurchläufe, auf 0,1 K, dann eine Periode von 2 oder 3 Durchläufen oder ein weiterer Durchlauf, der sagt, ob sich der Zyklus überhaupt wiederholt: `thermal-cycle-repeat`). Aus, beginnt die Analyse kalt, und ein Zyklus von Sekunden sieht jedes Bauteil bei Umgebungstemperatur. Mit der Rückwirkung schwingt die X-Führung des EXCT-30 warm gestartet auf 15,9 K ein, kalt beurteilt auf 23,7 K (ihr Öl wird mit der Wärme dünner). `thermal-warm-start` prüft, wie weit die Übertemperaturen am Anfang des gemessenen Durchlaufs von den eingeschwungenen abliegen, gegen 0,1 K. Siehe die [Modellreferenz](modellreferenz.md#thermischer-warmstart).
- Ein Grenzwert, den die Konfiguration nicht angibt, wird nicht geprüft. Eine fehlende Zeile heißt nicht „bestanden“. Ebenso werden `gearbox-thermal` und `guide-thermal` bei ausgeschaltetem `effects.part_heating` und `effects.thermal_feedback` nicht geprüft, `belt-tooth-jump` ohne `effects.belt_tooth_jump` und `belt-span-resonance` ohne `effects.belt_span_vibration`. Ist der Effekt an, erreicht die X-Führung des EXCT-30 im eingeschwungenen Zustand 23,7 K von 40 K und fällt im ungünstigsten Fall von `--bands` durch (47,4 K an der oberen Grenze ihres Wärmewiderstands); die Wärmewiderstände sind Schätzungen (siehe Konfigurationsreferenz).
- `belt-least-tension` und die Lebensdauern sind die Prüfungen, bei denen der Wert über der Grenze bleiben muss. `belt-least-tension` fällt auch dann durch, wenn irgendein Trum irgendwann ohne Riemenkraft war.
- Die Lebensdauern sind die Formeln der Hersteller mit Tragzahlen, die zum Teil Schätzungen sind; was sie auslassen, steht in der [Modellreferenz](modellreferenz.md#größen-der-analyse). Die Lager der Motoren selbst haben nur dort einen Wert, wo die Scheibe auf der Motorwelle sitzt, wie bei der EXCT-30 (`motor-bearing-life`); in den Standardkonfigurationen zieht der Riemen an keiner Motorwelle.
- `dc-link-energy` ist immer `ok`, wenn die Konfiguration einen Bremswiderstand hat, der einspringen kann, auch wenn der Wert die Grenze erreicht oder überschreitet. Die beiden Zeilen zum Bremswiderstand erscheinen nur, wenn er gebraucht wird. Alle drei Standardkonfigurationen simulieren den Zwischenkreis (`effects.dc_link = true`); ist er abgeschaltet, sind die Zeilen zum Bremsen Schätzungen aus dem, was der Motor zurückspeist.
- Eine Einschaltspannung des Bremswiderstands, die nicht über `drive.bus_voltage_v` liegt, wird abgelehnt (`Konfigurationswert liegt außerhalb des gültigen Bereichs: ratings.braking_threshold_v`), ob simuliert oder nicht: Sie ist ein Grenzwert für eine andere Zwischenkreisspannung.
- Werte werden mit vier signifikanten Stellen und ohne Exponent ausgegeben; deshalb erscheint `settling` als `0.00008174`.
- `motor-peak` beurteilt, was der Drehzahlregler vor der Momentengrenze verlangt. Ein Zyklus, der an der Momentengrenze fährt, besteht die Prüfung nicht; das abgegebene Moment, das die Kennlinie nie überschreitet, ist `peak_torque_nm` aus `analyze`.
- Mit Input Shaping warten eine Verweilzeit und der Greifer, bis der geformte Sollwert angekommen ist, also eine Periode des Shapers nach dem Plan. `settling` wird dann ab diesem Zeitpunkt beurteilt.
- Die Momente an Getriebe und Riemenscheibe sind das Getriebe-Abtriebsmoment, das Signal `gearbox.<motor id>.output_torque`. Im elastischen Modell ist das, was die Feder des Getriebes an die Riemenscheibe weitergibt, mit dem Wirkungsgrad (mit `effects.gearbox_mesh_friction`, eingeschaltet im Gelenkbaukasten und an den Seilrobotern, ist der Verlust des Wirkungsgrads eine Reibung im Zahneingriff: Sie hält eine Last im Stillstand überall zwischen den Momenten, die sie absenken und heben, und ein rückwärts getriebenes Getriebe gibt 1 / (2 − η) der Leistung weiter statt η); im Starrkörpermodell ist es der Wert, den der Löser dafür ermittelt. Das Moment, das den Rotor selbst beschleunigt, zählt also nicht gegen das Getriebe, und eine Last, die das Getriebe rückwärts treibt (Bremsen, Absenken), zählt mit dem, was sie auf den Abtrieb bringt. `cubic_mean_torque_nm` aus `analyze` ist weiterhin das des Motors.
- Motor, Getriebe und Antrieb der Standardkonfigurationen sind Katalogteile; Reibung, Dämpfung und die Zwischenkreiskapazität sind Schätzungen mit Grenzen. Worauf die absoluten Zahlen beruhen, steht im README.

**Die Zeit des Greifers, und ob ein Sauggreifer hält.** Ohne Weiteres greift der Greifer bei Ankunft sofort und lässt sofort los. Mit `effects.gripper_time` und einer Tabelle `[gripper]` (siehe die [Konfigurationsreferenz](../config-reference.md#gripper)) brauchen Backen `close_s` und `open_s`, ein Sauggreifer die Zeit, in der sein Vakuumerzeuger den Sauger bis zur Schaltschwelle evakuiert, und die Zeit des Belüftens (ein Aufbau erster Ordnung aus Saugervolumen und Saugleistung). Das Verweilen an Aufnahme und Ablage dauert mindestens so lange, und die Maschine übernimmt die Masse der Last über diese Zeit linear (beim Greifen von keiner bis zur ganzen, beim Loslassen zurück zu keiner) statt in einem Schritt; ein kurzes Verweilen verlängert den Zyklus: an der Linearachse verlängern Backen von 0,3 s und 0,25 s gegen Verweilzeiten von 0,1 s ihn um 0,35 s. Mit einem Sauggreifer und `ratings.gripper_safety_factor` beurteilt das Urteil `gripper-hold` das Meiste, was das gehaltene Teil vom Sauger verlangt, m (a_z + g) + m |a_xy| / μ aus der Beschleunigung des Werkzeugs, gegen die Haltekraft A p_hold durch den Faktor: an der starren Linearachse (10 m/s², 2 kg, μ 0,5) 61,46 N, die ein Sauger von 70 N hält und einer von 55 N nicht. Ein schnellerer Zyklus erhöht den Wert, und `optimise` hört auf, wo der Sauger noch hält. Von den mitgelieferten Konfigurationen hat der Scherenhubtisch sie eingeschaltet: seine 200 kg werden über je 0,3 s (eine Schätzung) auf die Plattform abgesetzt und von ihr abgehoben, und die Spitze seines Getriebes hängt nicht mehr vom Basisschritt ab (33,08 N m bei 62,5 µs, 33,09 N m bei 31,25 µs; 35,46 und 36,13 N m, wenn die Last in einem Schritt kommt).

**Ein Greifer, der sich bewegt, und ein Teil, das in ihm schwingt.** `effects.gripper_dynamics` simuliert den Greifer
selbst: Backen mit Druckluft oder elektrischem Antrieb oder Sauger an einem Ejektor, deren Kraft sich beim Schließen
aufbaut; und das Teil auf der Nachgiebigkeit der Finger oder Sauger. Es schwingt mit den Bewegungen, rutscht, wo die
Reibung nicht reicht, und drückt die Maschine zurück.

```text
$ sim-cli verdicts --machine-file machines/gripper-portal.toml
$ sim-cli verdicts --machine-file machines/gripper-portal.toml --set gripper.friction_coefficient=0.05
$ sim-cli run --machine-file machines/gripper-portal.toml --cycle --time 4 --out grip.csv
```

`part-slip` sagt, wie weit das Teil gerutscht ist, `part-placed`, wie weit es beim Ablegen neben seinem Platz war. In der
zweiten Zeile sind die Backen zu glatt: Das Teil fällt heraus, und `part-slip` meldet 1000. Die Signale `gripper.*` zeigen die
Kraft, das Vakuum oder den Weg der Backe und das Schwingen des Teils. Ist `part-placed` zu groß, das Teil ausschwingen
lassen (längeres Verweilen, weniger Ruck) oder steifere Finger nehmen; rutscht es, fester greifen oder griffigere
Beläge nehmen. Für eine andere Maschine die Tabelle [`[gripper]`](../config-reference.md#gripper) übernehmen und
`gripper_time` und `gripper_dynamics` einschalten.

**Ein Zwischenkreis für alle Antriebe.** `effects.shared_dc_link` (Gemeinsamer Zwischenkreis aller Antriebe; abgeschaltet, braucht `effects.dc_link`) gibt den Antrieben einer Maschine einen gemeinsamen Zwischenkreis, wie an einem Line Module eines SINAMICS S120. Was ein bremsender Motor zurückspeist, nimmt ein treibender auf; nur die Summe der Leistungen lädt die Kondensatoren. Der Zwischenkreis hat die Kapazität aller Antriebe zusammen (jeder bringt `ratings.dc_link_capacitance_uf` mit), einen Bremschopper mit einem Bremswiderstand der Leistungen aus `[ratings]` und eine Abschaltung. Jeder Motor zeigt dann dieselbe Zwischenkreisspannung und dieselbe Leistung am Bremswiderstand, und die Prüfungen zum Bremsen erscheinen einmal je Motor mit denselben gemeinsamen Werten. An einer Maschine mit einem Antrieb ändert der Schalter nichts.

```text
$ sim-cli verdicts t-gantry --set effects.shared_dc_link=true
...
dc-link-energy,a,0.6926,11.15,ok,J,estimate,
dc-link-overvoltage,a,557.1,820.0,ok,V,catalogue,
...
dc-link-energy,b,0.6926,11.15,ok,J,estimate,
dc-link-overvoltage,b,557.1,820.0,ok,V,catalogue,
...
```

Im Standardzyklus steigen die eigenen Zwischenkreise der Motoren von 540 V auf 572,6 V (A) und 587,8 V (B), der gemeinsame nur auf 557,1 V, weil der eine Motor aufnimmt, was der andere zurückgibt. Keiner erreicht die Einschaltspannung des Bremschoppers, 770 V; wo einer sie erreicht, steht bei `dc-link-energy` `link-full`, und zwei Zeilen beurteilen den Bremswiderstand.

**Ins Netz zurückspeisen.** `effects.regenerative_supply` (standardmäßig aus, braucht `effects.dc_link`) setzt an die Stelle des einfachen Gleichrichters ein rückspeisefähiges Line Module, wie ein Active Line Module an einer SINAMICS S120: Es hält den Zwischenkreis auch von oben auf dem Netzniveau und speist, was die Motoren zurückgeben, ins Netz zurück, bis `ratings.line_module_max_power_w`, wovon `ratings.line_module_efficiency` dort ankommt. Der Bremswiderstand nimmt dann nur, was über die Leistung des Line Modules hinausgeht. `analyze` gibt die zurückgespeiste Energie je Motor aus (Spalte `mains_energy_j`), die Energiebilanz bekommt die Zeilen `mains` und `line_module` (dessen Verlust), die App zeigt beides, und zwei Prüfungen beurteilen das Line Module: `line-module-continuous` (seine mittlere Leistung, bezogen und zurückgespeist, gegen `line_module_rated_power_w`) und `line-module-peak` (seine höchste Leistung gegen `line_module_max_power_w`). Die mitgelieferten Werte sind das kleinste Active Line Module der S120, 16 kW Bemessungs- und 35 kW Maximalleistung, weit über dem, was diese Maschinen brauchen. Beim Standard-T-Portal gehen von den 5,28 J, die die Motoren je Zyklus zurückgeben, 5,18 J ins Netz; der Bremswiderstand verbrennt nichts, und der Zwischenkreis bleibt bei 540 V.

## Eine reale Katalogmaschine prüfen

Eine Konfiguration kann eine reale Maschine mit Werten aus dem Katalog beschreiben. [`exct-30.toml`](../../crates/machine-t-gantry/exct-30.toml) tut das für eine Festo EXCT-30 mit zwei Motoren Siemens 1FK2205-4AF an Umrichtern S210 bei 400 V. Jeder Wert darin ist mit `[catalogue]` (Katalog) oder `[estimate]` (Schätzung) gekennzeichnet.

```text
$ sim-cli analyze t-gantry --config crates/machine-t-gantry/exct-30.toml
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,belt_tension_min_n,belt_tension_max_n,rms_current_a,winding_rise_k,...
a,2.048000,3.787129,1.525919,156.9741,0.3057,0.3317,255.09,555.79,1.2028,9.33,...
b,2.048000,3.152214,1.460168,156.9647,0.2548,0.3174,255.09,555.79,1.1494,8.90,...
```

Fünf Werte dieser Konfiguration hat der Konstrukteur so gewählt, dass die Prüfungen auch im ungünstigsten Fall der Fehlerbänder besteht ([unten](#einfluss-unsicherer-parameter-erkennen-und-mit-fehlerbändern-beurteilen)): eine Vorspannung des Riemens von 450 N, einen Ruckgrenzwert in X von 150 m/s³, Input Shaping mit festen 25 Hz und einem zweiten Shaper bei 17,5 Hz und das Überschleifen. Die Gründe stehen in den Kommentaren der Datei.

Wie die Standardkonfigurationen hat auch diese `effects.dc_link = true`. Die Zeilen zum Bremsen in `verdicts` sind also simuliert, nicht geschätzt: Die Zwischenkreisspannung steigt auf 756 V und bleibt unter der Einschaltspannung des Bremschoppers von 770 V; der Bremswiderstand bleibt also kalt.

```text
dc-link-energy,a,26.18,41.88,ok,J,estimate,
dc-link-overvoltage,a,692.8,820.0,ok,V,catalogue,
dc-link-energy,b,38.99,41.88,ok,J,estimate,
dc-link-overvoltage,b,756.4,820.0,ok,V,catalogue,
```

**Bauteile nach Namen.** `[parts]` in einer Konfiguration oder `--motor`, `--supply`, `--gearbox`, `--drive`, `--belt` und `--axis` auf der Befehlszeile benennen einen Motor, ein Getriebe, einen Antrieb, einen Riemen und eine Achse aus dem Katalog. Deren Katalogwerte ersetzen dann die Zahlen der Konfiguration. Sie werden in der Reihenfolge Achse, Riemen, Getriebe, Motor, Antrieb eingesetzt; ein neben einer Achse benannter Riemen ersetzt also den Riemen der Achse:

| Bauteil | Was es setzt |
| --- | --- |
| Motor | `motor.rotor_inertia_kgm2`, `motor.torque_constant_nm_a` (Stillstandsmoment geteilt durch Stillstandsstrom), `motor.max_current_a`, `motor.torque_constant_at_max_current_nm_a`, `motor.rated_current_a` (der Wert des Katalogs, höchstens das 1,05-Fache des Stillstandsstroms), `motor.thermal_time_constant_s` (wo das Projektierungshandbuch sie nennt), `drive.peak_torque_nm` (begrenzt auf `ratings.pulley_max_torque_nm` geteilt durch die Getriebeübersetzung), `drive.rated_torque_nm`, `drive.rated_speed_rad_s`, `drive.bus_voltage_v` (die Zwischenkreisspannung: 540 V bei `400v`, 325 V bei `230v`), `drive.no_load_speed_rad_s` (sqrt(3/2) × Zwischenkreisspannung geteilt durch die Drehmomentkonstante) sowie `ratings.braking_threshold_v` und `ratings.dc_link_overvoltage_v`, beide mit der Zwischenkreisspannung skaliert |
| Motor am S120 (`--supply s120`) | Dieselben Schlüssel aus den S120-Daten: für einen 1FK7 oder 1FT7 aus [`motors_s120.csv`](../../catalog/siemens/motors_s120.csv) und seinem Datenblatt (Maximalmoment und -strom, thermische Zeitkonstante), für einen 1FK2 oder 1FT2 aus seinem S120-Projektierungshandbuch. Ein 1FK7 oder 1FT7 bringt auch seine Wicklung mit: `motor.resistance_ohm` und `motor.inductance_h` sind das Dreifache der Strangwerte des Datenblatts (die eine Wicklung des Modells führt den Strangstrom bei dreifacher Strangspannung), und der Stromregler wird damit neu eingestellt, `drive.current_kp_v_a` = L / T mit der Zeitkonstante T des Stromkreises der Konfiguration (ihre Induktivität geteilt durch ihre Verstärkung) und `drive.current_tn_s` = L / R. Der Zwischenkreis hat 540 V |
| Getriebe | `gearbox.ratio`, `gearbox.efficiency`, `gearbox.stiffness_nm_rad`, `gearbox.backlash_rad` und `gearbox.inertia_at_input_kgm2` (die beiden letzten, wo das Handbuch sie nennt), `ratings.gearbox_rated_torque_nm` und `ratings.gearbox_max_torque_nm` (wo die Konfiguration sie hat) |
| Antrieb | Ein S210-Umrichter ([`converters_s210.csv`](../../catalog/siemens/converters_s210.csv)) oder ein S120 Motor Module ([`motor_modules_s120.csv`](../../catalog/siemens/motor_modules_s120.csv)) mit seiner Artikelnummer: `ratings.drive_rated_current_a` und `ratings.drive_max_current_a`, sein Bemessungs- und sein Maximalausgangsstrom (bei einem Double Motor Module je Achse). Gibt die Konfiguration die Einbaubedingungen des Antriebs an (`ratings.drive_ambient_c`, die Luft im Schaltschrank, nicht das `ambient_c` der Maschine; `drive_altitude_m`; `drive_pulse_frequency_hz`; eine Konfigurationsdatei darf sie ergänzen, fehlend heißt die Bemessungsbedingung 40 °C, 1000 m und die Bemessungs-Pulsfrequenz), werden Bemessungs- und Grundlaststrom nach Siemens' Tabellen gemindert ([`derating_s210.csv`](../../catalog/siemens/derating_s210.csv), [`derating_s120.csv`](../../catalog/siemens/derating_s120.csv)); eine Bedingung außerhalb wird mit dem Namen des Schlüssels abgelehnt, und beim S120 werden die Faktoren multipliziert (eine Annahme auf der sicheren Seite: Siemens sagt nicht, wie sie zusammenwirken). Der Maximalstrom wird nicht gemindert (Siemens sagt nicht, ob er es wird); die Suche nennt `drive-derating` unter `estimated`. Eine Konfiguration, die kein Antriebsteil nennt, hat ihren Antrieb von Hand, den die Bedingungen nicht mindern können: `sim-cli` lehnt sie dort mit dem Namen des Schlüssels ab (außer bei `search`, deren Kandidaten ihre Antriebe mitbringen). `verdicts` beurteilt den Effektivwert des Motorstroms im Zyklus gegen den ersten (`drive-current`) und seine Spitze gegen den zweiten (`drive-peak-current`). Mit `effects.drive_current_limit` (in den mitgelieferten Konfigurationen an) begrenzt der Maximalstrom des Antriebs auch den simulierten Strom: Ein Zyklus, der mehr verlangt, bleibt hinter seiner Planung zurück, und `drive-peak-current` beurteilt den verlangten Strom. Der Zwischenkreis: Ein S210-Umrichter bringt seinen internen Bremswiderstand und seine Abschaltschwelle mit ([`braking_s210.csv`](../../catalog/siemens/braking_s210.csv)); ein S120 Motor Module seine Zwischenkreiskapazität (bei einem Double die Hälfte je Achse) und, da es keinen eigenen Widerstand hat, die des Braking Module aus [`braking_s120.csv`](../../catalog/siemens/braking_s120.csv): `braking_resistor_continuous_w` 1,5 kW, `_peak_w` 100 kW, `braking_threshold_v` 770 V, und `dc_link_overvoltage_v` 820 V, die Abschaltschwelle der Booksize-Geräte. Ein Braking Module dient dem ganzen Verband, deshalb beurteilt `verdicts` mit einem S120 Motor Module (`drive.braking_module` an) die Bremsleistung der Achsen zusammen, einmal für die Maschine: den Mittelwert ihrer Summe gegen 1,5 kW und die Spitze ihrer summierten Leistung gegen 100 kW. Ein S210 mit eigenem Widerstand wird je Achse beurteilt |
| Riemen | Als Profil-Breite, z. B. `AT5-25`: ein Riemen MEGALINEAR von Megadyne mit Standard-Stahlcord ([`megadyne/belts.csv`](../../catalog/megadyne/belts.csv); T5, AT3, AT5, AT10 und die HTD-kompatiblen MTD3, MTD5, MTD8). `belt.stiffness_ea_n` (die zulässige Zugkraft geteilt durch die Dehnung bei ihr, 4 mm/m), `belt.mass_kg_m`, `belt.tooth_pitch_m` und, wo die Konfiguration sie hat, `ratings.belt_max_tension_n` (die zulässige Zugkraft, ein Viertel der Bruchkraft), `ratings.belt_width_mm` und die Zahnbelastungstabelle `ratings.belt_tooth_load_rpm` und `_n_cm`. Eine Breite zwischen zwei Standardbreiten wird interpoliert, eine außerhalb im Verhältnis zur nächsten genommen |
| Achse | Mit Namen: `EXCT-15`, `EXCT-30`, `EXCT-100` (Festo, [`festo/belt_axes.csv`](../../catalog/festo/belt_axes.csv)) und die Achsen und X/Z-Portale von Bahr als Baureihe-Größe, z. B. `ELZI-40` oder `ELZ-60S` ([`bahr/belt_axes.csv`](../../catalog/bahr/belt_axes.csv)). Ein X/Z-Portal gehört zu einer Konfiguration mit Z-Hub, eine Einzelachse zu einer mit einem Hub; umgekehrt, und ein Hub, den die Achse nicht hat, wird abgelehnt. Setzt `geometry.pulley_radius_m`, den Riemen (wie oben, für Profil und Breite der Achse: die EXCT von Festo als AT, die HTD-Riemen von Bahr als MTD; die Dehnsteifigkeit der EXCT aus Festos angegebener Dehnung), `ratings.belt_teeth_in_mesh` (die Hälfte der Zähne der Scheibe), `ratings.pulley_max_torque_nm`, wo die Konfiguration es hat (Festos Maximalmoment; Bahrs Spitzenvorschubkraft mal Radius), und die bewegten Massen: Die Portal-Datenblätter von Bahr nennen sie je Achse (Z-Achse, und der Schlitten als X weniger Z); Festo nennt die Z-Masse seiner Momentformel, und der Schlitten wird so angepasst, dass die Maschine bei 45 Grad Festos Moment braucht, wie `exct-30.toml` geschrieben wurde. Die Hübe bleiben; eine EXCT erhält den kürzesten Z-Hub, den Festo anbietet und der den der Konfiguration fasst. Eine Einzelachse bringt ihre bewegte Masse als Schlitten (Festo EGC und ELGA, Rexroth CKR; die Einzelachsen von Bahr nennen keine, also bleibt der Schlitten der Konfiguration) und ihr Leerlaufdrehmoment über dem Radius der Scheibe als Gleitreibung der Führung, die Losbrechreibung um ebenso viel verschoben; viskoser Anteil, Vorspannung und lastabhängige Reibung bleiben die der Konfiguration. Ein Portal behält die Reibung der Konfiguration |
| Schritt- oder Asynchronmotor | In einer Konfiguration mit `motor.kind` `"stepper"` oder `"induction"`, gleich bei welcher Netzspannung: Festo EMMT-ST und EMMS-ST (`EMMT-ST-57-M`), Siemens 1LE1003 (`1LE1003-0EB4`). Die Werte des Motors und beim EMMT-ST die Drehmomentkurve des Herstellers |
| Kupplung, Bremse, Ritzel, Zahnstange, Ventil, Sauger, Ejektor, Lager, Kette, Längenmessgerät, Energiekette, Stoßdämpfer, Spindellager, Drahtseil, Zahnriemenscheibe, Schutzeinrichtung, Sicherheitsschaltgerät | `--coupling ROBA-ES-24-98ShA`, `--brake ROBA-stop-M-8-891.10`, `--pinion PK1-2-22H-090`, `--rack NRS20-6B1000-R1`, `--valve VUVS-L20-M52-MD-G18-F7`, `--cup VAS-30-1/8-NBRx4` (vier Stück), `--ejector VN-07-H`, `--bearing 6205-C`, `--chain 08B-1`, `--scale LIC-4113-3UM`, `--cable-chain 2400.02.250.0`, `--buffer MC3325EUM-1`, `--screw-bearing "BEAS 020052-2RS"`, `--rope S14-6-1770`, `--pulley ZRS-26-5M-25`, `--safety-device C4P-SA06011A00+C4P-EA06011C00`, `--safety-relay 3SK1121-1AB40`. Was jedes setzt und welche Maschine einen Platz dafür hat: [der Katalog](../catalogue.md#couplings-brakes-pinions-valves-and-the-rest) (englisch) |
| Alle außer dem Antrieb | `drive.velocity_kp_nm_s_rad`, für das Bauteil nachgeführt (siehe unten) |

**Mechanik anderer Hersteller** (seit 14. November 2026, siehe [den Katalog](../catalogue.md#mechanics-gearboxes-screws-guides-linear-motors-belts-belt-axes)): ein Getriebe mit Namen auch von WITTENSTEIN (`SP+100MF-19-20`, Baugröße-Klemmnabe-Übersetzung), Neugart, Apex und Harmonic Drive, mit `-r` dahinter für das reduzierte Verdrehspiel (`SP100-05-20-r`); eine Achse mit Namen auch ein Kugelgewindetrieb von HIWIN (`25-20K4-FDC`, in die Spindeltabellen der Konfiguration), ein Führungssatz aus vier Wagen von HIWIN, Bosch Rexroth oder THK (`HGH25CAx4`, `FNS25x4`, `SHS25Cx4`, die Führungs-Grenzwerte, jede auf der Bezugsstrecke ihres Herstellers von 50 oder 100 km), beide mit `+` verbunden, und die Zahnriemen-Einzelachsen von Festo und Rexroth (`EGC-TB-KF-70`, `CKR-110`); ein Motor mit Namen auch ein Linearmotor (`1FN3050-2WC00-0xAx` an `s120`, `AL8024-0G` an `beckhoff-400v`). `search --gearboxes` nimmt einen Hersteller oder eine Baureihe (`wittenstein-sp`, `neugart-ple`), und `search --axes` probiert an Spindel-, Zahnstangen- und Linearmotorachse die Spindeln, Führungen und Linearmotoren.

Was ein Bauteil nach Namen **nicht** setzt und was daraus folgt:

- **Wicklungswiderstand und Wicklungsinduktivität.** Siemens veröffentlicht sie für 1FK2 und 1FT2 nicht. Ein mit Namen genannter Motor bekommt beide und seine Spannungskonstante, errechnet aus Siemens' Tabelle der Kurzschlussbremsung (`siemens/winding_derived.csv`, als `[derived]` gekennzeichnet): An 40 Motoren 1FK7, für die Siemens den Widerstand auch druckt, trifft dieselbe Rechnung ihn auf das 0,86- bis 1,09-Fache. Der Stromregler wird darauf neu eingestellt, und `[bounds]` hält diese Streuung. Die Suche nennt sie `motor-winding-derived`. (Für 1FK7 und 1FT7 am S120 werden beide aus dem Datenblatt gesetzt, siehe oben.)
- **Bremse und Geber.** `parts.motor_brake = true` nimmt Trägheit und Gewicht des Motors mit Haltebremse (auch die Suche wiegt ihn so); `parts.motor_encoder` nennt den Geber (`AS22DQC`, `AM22DQC`, für einen 1FT2 auch die 26-Bit-Geber `AS26DQC`, `AM26DQC`) und setzt `drive.encoder_counts_per_rev`.
- **Der Antrieb zum Motor.** Einen Motor zu benennen benennt nicht seinen Antrieb; die Antriebs-Grenzwerte der Konfiguration bleiben. Die Suche ordnet jedem Motor seinen Antrieb zu (unten).
- **Die Zwischenkreiskapazität und die Leistungen des Bremswiderstands.** Sie bleiben, wie die Konfiguration sie hat. Die Einschaltspannung des Bremswiderstands und die Abschaltspannung behalten ihr Verhältnis zur Zwischenkreisspannung. Das muss nicht zum realen Antrieb passen: Setzen Sie alle fünf Zwischenkreis-Grenzwerte für den realen Antrieb, bevor Sie den Zeilen zum Bremsen trauen.
- **Antriebsdrehzahl, Radialkraft und Lebensdauer des Getriebes.** Die Dateien von Apex, Harmonic Drive, Neugart und WITTENSTEIN geben die höchste Antriebsdrehzahl und die Radialkraft an (Harmonic Drive: nur die Drehzahl) und setzen `ratings.gearbox_max_input_speed_rpm` und `ratings.shaft_max_radial_load_n`, wo die Konfiguration sie hat und die Zeile den Wert kennt; ein Harmonic-Drive-Wellgetriebe setzt außerdem `strain_wave.rated_torque_nm` und `strain_wave.rated_life_h` (CSF 7000 h, CSG und SHG 10000 h). Die Siemens-Getriebedateien haben sie nicht; `ratings.pulley_bearing_load_rating_n` und `ratings.gearbox_reference_speed_rpm` (Referenzdrehzahl der Planetenlager, Siemens' eigener Wert) bleiben, wie die Konfiguration sie hat.

**Die Drehzahlverstärkung wird nachgeführt.** Ein Motor mit deutlich leichterem Rotor schwingt mit einer Verstärkung, die für einen schwereren eingestellt wurde. Das ist ein Fehler der Reglereinstellung, nicht des Motors. Überall, wo ein Bauteil benannt wird (`[parts]`, `--motor`, `--gearbox`, die Suche), wird `drive.velocity_kp_nm_s_rad` deshalb skaliert: mit der Quadratwurzel aus (Verhältnis der Trägheiten, die die Motoren drehen) × (Verhältnis der Rotorträgheiten, die Trägheit des Getriebes eingeschlossen). Bezugspunkt sind die Zahlen der Konfiguration, wie die Datei sie nennt, bevor das Bauteil eingesetzt wird: Die Verstärkung in einer Konfiguration gilt als eingestellt für den Rotor, das Getriebe und die Massen, die in dieser Konfiguration stehen. Wo die kleinere Verstärkung den Lageregelkreis zu nahe an seine Stabilitätsgrenze brächte, wird `drive.kv_1_s` mit ihr gesenkt: Ein P-Lageregler auf einem PI-Drehzahlregler an einer Trägheit J ist stabil, solange (Kp / J) (Tn + 1/Kv) > 1 ist, und die Nachführung hält diese Zahl bei mindestens 1,25, oder bei der der Konfiguration, wo diese kleiner ist (`velocity_tn_s` bleibt: Der I-Anteil hält die Achse in der Verweilzeit gegen die Reibung). Ein Bauteil, das die Zahl darüber lässt, behält das Kv der Konfiguration. `--set drive.velocity_kp_nm_s_rad=...` (oder `drive.kv_1_s`) auf der Befehlszeile wird nach den Bauteilen angewendet und überschreibt den nachgeführten Wert.

```text
$ sim-cli verdicts t-gantry --config crates/machine-t-gantry/exct-30.toml --motor 1FK2204-6AF
motor-peak,a,0.3636,1.000,ok,1,derived,
motor-thermal,a,12.53,100.0,ok,K,catalogue,
...
settling,,0.00005522,0.0001000,ok,m,fixed,
...
belt-least-tension,,244.5,0,ok,N,chosen,
...
```

Der Rotor des 1FK2204-6AF hat 28 % der Trägheit des 1FK2205-4AF aus der Konfiguration, beide mit Haltebremse; die Verstärkung geht von 0,45 auf 0,13 N m s/rad. (Für diesen Motor ist zufällig auch 0,45 ruhig.) Der 1FK2104-5AF hat ein Neuntel der Trägheit: Bleibt die Verstärkung bei 0,45, schwingt er, und seine Wicklung kommt nie zur Ruhe. Auf 0,049 angepasst und mit Kv bei 50 (`--set drive.kv_1_s=50`) ist sein Lageregelkreis instabil (die Zahl von oben ist 0,71): Er kommt in den Verweilzeiten nicht zur Ruhe (24 mm neben dem Ziel), ein Riementrum wird schlaff, und die Übertemperatur seiner Wicklung schwingt nicht ein; Kv 49,9 und 50,1 geben dasselbe. Die Anpassung senkt Kv mit der Verstärkung, auf 23, und dann fährt er den Zyklus ruhig mit 1,24 N m Effektivmoment und verfehlt `settling` (0,23 mm gegen 0,1 mm): Seine Verstärkung, am Rotor begrenzt, ist zu klein, um in der Verweilzeit zur Ruhe zu kommen.

Eine unbekannte Artikelnummer wird abgelehnt: `Der Katalog kennt dieses Bauteil nicht: Motor 1FK9`. Ebenso ein Motor, den der Katalog für die gewählte Netzspannung nicht anbietet, und unbekannte Antriebe, Riemen und Achsen.

Die Achse von `exct-30.toml` mit Namen einzusetzen gibt deren eigene Zahlen zurück (der Test `an_axis_by_name_gives_the_numbers_of_the_hand_written_exct_30`): Der neu angepasste Schlitten hat 7,302 kg gegen 7,30 kg in der Datei, die Riemenmasse aus der AT5-Tabelle 97,9 g/m gegen den Schätzwert 0,1 kg/m der Datei.

### Woher die Zahl einer Prüfung kommt

`verdicts --explain` hängt an die Tabelle die Formeln jeder Prüfung an, mit den Zahlen dieses Zyklus und der Herkunft jeder Zahl:

```console
$ sim-cli verdicts single-axis --explain --lang de
...
Effektivmoment bei mittlerer Drehzahl gegen die S1-Kennlinie [N m], Motor
Wert: sqrt(A / T) = sqrt(0.3514 / 2.202) = 0.3995 N m
  A = 0.3514 N^2 m^2 s (Moment zum Quadrat, über den Zyklus aufsummiert)
  T = 2.202 s (Zykluszeit)
Grenze: 1.270 N m (Moment, das Motor und Antrieb bei der Drehzahl geben)
docs/model-reference.md#torque-speed-curve
```

Ein Wert ohne Formel, der am simulierten Zyklus abgelesen wurde, sagt das; die Lebensdauer der Verzahnung, eine Summe über das
Lastkollektiv, hat noch keine. Die App klappt dasselbe unter der oben gewählten Prüfung auf, der Auslegungsbericht führt es auf,
Python hat es als `explain`, MCP als `explain_checks`.

## Den leichtesten Motor finden

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 28 candidates
Search time on 16: 31.3 s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k
,1FK2204-5AF,,6SL3210-5HE10-8UF0,siemens,400v,3.75,7.50,ok,dc-link-energy,0.7936,3.4691,21.76
,1FK2204-5AK,,6SL3210-5HE11-5UF0,siemens,400v,3.75,7.50,ok,dc-link-energy,0.7782,3.4692,25.60
,1FK2204-6AF,,6SL3210-5HE11-0UF0,siemens,400v,4.40,8.80,ok,dc-link-energy,0.8100,3.4497,12.53
,1FK2205-2AF,,6SL3210-5HE11-0UF0,siemens,400v,4.75,9.50,ok,dc-link-energy,0.8865,3.5993,15.03
...
,1FK2208-3AC,,6SL3210-5HE13-5UF0,siemens,400v,14.60,29.20,ok,motor-peak,0.5784,7.1500,9.22
...
,1FK2104-6AF,,6SL3210-5HE11-0UF0,siemens,400v,4.25,8.50,FAIL,settling,1.0218,3.2531,11.71
,1FK2104-5AK,,6SL3210-5HE11-5UF0,siemens,400v,3.70,7.40,FAIL,settling,2.2600,3.2125,23.29
,1FK2104-5AF,,6SL3210-5HE10-8UF0,siemens,400v,3.70,7.40,FAIL,settling,2.2623,3.2125,21.11
,1FK2203-4AK,,6SL3210-5HE10-8UF0,siemens,400v,1.97,3.94,FAIL,settling,4.1496,3.5804,105.67
,1FK2104-4AF,,6SL3210-5HE10-4UF0,siemens,400v,2.90,5.80,FAIL,settling,5.8592,3.5224,102.81
...
,1FK2203-2AK,,6SL3210-5HE10-4UF0,siemens,400v,1.53,3.06,FAIL,motor-thermal,inf,1.8513,inf
,1FK2103-2AH,,6SL3210-5HE10-4UF0,siemens,400v,1.55,3.10,FAIL,motor-thermal,inf,1.9508,inf
,1FK2210-4AB,,6SL3210-5HE15-0UF0,siemens,400v,31.00,62.00,FAIL,belt-least-tension,inf,12.8590,21.86
,1FK2210-4AC,,6SL3210-5HE17-0UF0,siemens,400v,31.00,62.00,FAIL,belt-least-tension,inf,13.1658,23.15
```

An der EXCT-30 ist der leichteste Motor, der besteht, der 1FK2204-5AF (3,75 kg mit Haltebremse), und seine Wicklung wird eingeschwungen 21,8 K warm. Seine knappste Prüfung ist die Bremsenergie, die 0,79 des Raums in den Kondensatoren des Zwischenkreises füllt; so ist es bei allen, die bestehen, außer den drei 1FK2208, deren knappste `motor-peak` ist. Danach kommt beim 1FK2204-5AF und -5AK (0,60 der Toleranz) und beim 1FK2204-6AF (0,55) das Verweilen, bei den schwereren der Zug des Riemens an einer Scheibenwelle (1000 N von 2000 N), der kaum vom Motor abhängt: Vergleichen Sie die Motoren nach `winding_rise_k` und `peak_torque_nm`. Die Lager der Scheibenwellen halten etwa 325000 h, bei 20000 h gefordert. Die 1FK2104 fallen durch: Der 6AF verfehlt `settling` knapp (0,102 mm gegen 0,1 mm: Seine kleine Verstärkung lässt den Schlitten über den Halt hinauslaufen, wo die Reibung der Führung umkehrt und die Reibungsvorsteuerung nicht), der 5AF ebenso (0,23 mm, siehe die angepasste Verstärkung [oben](#eine-reale-katalogmaschine-prüfen)), der 4AF auch (0,59 mm), seine Wicklung schwingt bei 102,8 K ein, wo 100 K erlaubt sind, und sein Antrieb führt etwas mehr als seinen Nennstrom. Vor dem 14. November schlossen die gemeinsame Bemessungsdrehzahl und das gemeinsame Maximalmoment den 1FK2208-3AC ohne Simulation aus (13 der 28; siehe unten), obwohl er jede Prüfung besteht.

Die Suche fährt den Zyklus der Konfiguration mit jedem Motor des Katalogs, der für die Netzspannung angeboten wird, jeden mit dem Antrieb, den der Katalog ihm zuordnet, auf allen Prozessorkernen. Zuerst kommen die Motoren, die bestehen, der günstigste voran. Danach folgen die, die nicht bestehen, der knappste voran. Ein Kandidat, dessen Antriebe wegen Überspannung im Zwischenkreis abschalten, steht hinter allen diesen, mit `inf` als `tightest_utilisation`: Seine Werte enden mit dem Abschalten.

**Kosten.** Keine Katalogdatei enthält einen Preis, und Siemens veröffentlicht keine Listenpreise auf einem Server, der sich automatisch lesen lässt (die Industry Mall lehnt solche Zugriffe ab). Für den Preis steht die eingebaute Masse: `cost_kg` ist Motor und Getriebe mal der Zahl der Motoren, die den Kandidaten bekommen (nicht die mit einem eigenen Motor, `[motor.<id>]` oder `[parts.<id>]`), dazu die Achse, wo eine des Katalogs probiert wird (`--axes`). Bestandene Kandidaten werden danach geordnet, dann nach `mass_kg`. Bei einer Motorsuche an einer festen Maschine ergeben beide dieselbe Reihenfolge.

**Stückliste.** `sim-cli parts MASCHINE` listet, was die Konfiguration aus dem Katalog nennt, eine Zeile je Bauteil: `part,part_number,count,maker,mass_kg,table,estimated`. `estimated` nennt, was der Hersteller nicht angibt und der Lauf aus einer Schätzung oder der Konfiguration nimmt. Gewicht und Preis gelten für alle Stück zusammen; das Gewicht ist leer, wo der Katalog keines hat (Antriebe, und Riemen, deren Länge keine Konfiguration kennt). `--prices DATEI` fügt den Preis jeder Zeile hinzu und nennt die Summe oder die Bauteile, die in Ihrer Liste fehlen; stehen CO2-Werte in der Liste, auch diese (siehe „Eigene Preise“ unten). Dieselbe Tabelle steht im Auslegungsbericht und in der App unter Konfigurationsdatei (beide ohne Preise). `--report DATEI.pdf` (oder .html) schreibt die Liste als Bericht; in Python ist es `parts`, über MCP `parts_list`. Ein Antrieb für zwei Achsen zählt je Motor einmal. Die meisten ausgelieferten Konfigurationen nennen kein Bauteil, ihre Liste ist leer; die EXCT-30, die Arme und SCARAs aus einer URDF-Datei, das Regalbediengerät und einige Maschinendateien nennen ihre.

**Eigene Bauteile.** Bauteile, die der Katalog nicht hat oder zu denen Sie bessere Daten haben, kommen in einen Ordner, der wie der Katalog aufgebaut ist und nur die Tabellen enthält, die Sie ergänzen:

```text
teile/
  acme/motors_xm.csv      ein Hersteller, den der Katalog nicht hat
  acme/drives_xd.csv
  neugart/gearbox_ple.csv Zeilen anstelle der des Katalogs oder daneben
  prices.csv
$ sim-cli search t-gantry --catalog-extra teile --supply acme-400v
```

- Eine neue Tabelle ist von einer dieser Arten, erkennbar am Dateinamen: `motors_*.csv`, `drives_*.csv`, `gearbox_*.csv`, `belt_axes_*.csv`, `linear_motors_*.csv`, `motor_shafts.csv`, `ball_screws.csv`, `linear_guides.csv`, `couplings.csv`, `holding_brakes.csv`, `pinions_*.csv`, `racks.csv`, `valves.csv`, `suction_cups.csv`, `vacuum_generators.csv`, `deep_groove_bearings.csv`, `roller_chains.csv`, `linear_encoders.csv`, `cable_chains.csv`, `shock_absorbers.csv`, `screw_bearings.csv`, `wire_ropes.csv`, `electric_cylinders.csv`, `safety_devices.csv`, `safety_relays.csv`, `timing_pulleys.csv`, `worm_gearboxes.csv`, `stepper_motors.csv`, `induction_motors_*.csv`. Die Spalten sind die des Katalogs ([Schema](../../catalog/README.md#schema-1), SI-Einheiten); nötig sind nur die, die die Zeile benennen, bei einem Motor außerdem Trägheit, Masse, höchstes Moment, höchster Strom und höchste Drehzahl. Zeilen lassen sich auch zu jeder Motor-, Umrichter-, Getriebe-, Riemen-, Achs- oder Profiltabelle des Katalogs ergänzen.
- Eine Zeile mit dem Schlüssel einer Katalogzeile (Artikelnummer und Netzspannung; Größe, Flansch und Übersetzung eines Getriebes) tritt an deren Stelle.
- Ein Hersteller mit Motoren ist ein eigener Anschluss, `acme-400v`, überall, wo nach einem gefragt wird.
- Jede Zeile wird am Schema des Katalogs und an dessen Prüfungen gemessen: Eine Nennleistung, die nicht Moment mal Drehzahl ist, ein Maximalmoment unter dem Stillstandsmoment oder ein zugeordneter Umrichter, den keine Tabelle hat, wird mit Datei und Zeile abgelehnt.
- Stückliste und Bericht kennzeichnen ein solches Bauteil als eigene Daten. `prices.csv` ist die Preisliste, die `parts` nimmt, wenn `--prices` keine nennt.
- Die App kennt dieselbe Option; Python hat `use_catalog(extra=...)`, der MCP-Server die Umgebungsvariable `KINEMATICS_SIM_MCP_CATALOG_EXTRA`.

**Eigene Preise.** Das Gewicht ist ein Ersatz; eine eigene Preisliste ersetzt es ([warum keine mitgelieferte Tabelle Preise hat](../catalogue.md#what-stands-in-for-the-price)). Schreiben Sie eine CSV mit der Kopfzeile `part_number,price`, ein Teil je Zeile, `#`-Anmerkungen und Leerzeilen erlaubt, und geben Sie sie als `--prices DATEI` an. Die Artikelnummern sind die Texte, die die Tabelle in den Spalten `motor`, `gearbox`, `drive` und `axis` ausgibt; der Preis ist eine positive Zahl in der Währung Ihrer Wahl (diese Datei trägt keine, das Programm gibt keine aus; die Kopfzeile `part_number,price,currency,date` hat eine Währung für die ganze Liste und den Tag jedes Preises, `2026-12-01`). Die Liste kann auch CO2 enthalten: Am Ende der Kopfzeile steht dann `co2_kg` (kg CO2-Äquivalent je Stück) oder `co2_kg,co2_kg_per_kg` (die zweite Spalte je kg Gewicht des Bauteils; je Zeile eine von beiden), zum Beispiel `part_number,price,co2_kg,co2_kg_per_kg`. Eine Zeile mit CO2-Wert darf den Preis leer lassen. `sim-cli parts` hat dann eine Spalte `co2_kg` und nennt die Summe oder die Bauteile ohne Wert, die nie als 0 zählen. Der Katalog hat keine CO2-Werte: Nehmen Sie sie aus den Produktdeklarationen der Hersteller und schreiben Sie die Quelle in eine `#`-Anmerkung. Der `price` eines Kandidaten ist die Summe über Motor, Getriebe, Antrieb und Achse, jedes mal der Zahl, die die Maschine davon nimmt (drei Motoren kaufen dreimal Motor, Getriebe und Antrieb; ein Motor mit eigenem `[parts.<id>]` kauft seine eigenen, einer mit Werten von Hand keine; die beibehaltene Achse und der Riemen der Konfiguration zählen mit; eine mechanische Achse wie `25-10K3-FDC+FNS25x4` ist ihre Spindel und ihre vier Wagen `FNS25`; mit `--motor-id` nur die Teile dieses Motors), und er besteht nur, wo jedes Teil in Ihrer Liste steht. Mit `--prices` ist die Vorgabe `--rank-by price` (bestandene Kandidaten mit Preis zuerst, billigster zuerst, bei Gleichstand in der Gewichtsreihenfolge; die ohne Preis danach), die Tabelle bekommt neben `cost_kg` die Spalte `price` (leer, wo es keinen gibt), und der Fehlerstrom nennt, wie viele Kandidaten keinen Preis haben, und bis zu zehn Artikelnummern zum Ergänzen. Eine doppelte Artikelnummer, ein Preis, der keine positive Zahl ist, oder eine fehlende Kopfzeile wird mit Datei und Zeile abgelehnt. `--rank-by price` ist auch ein Kriterium für Mischungen (`price=1,energy=0.5`), aber eine Mischung kann einen Kandidaten ohne Preis nicht einordnen, daher wird sie abgelehnt, solange ein bestandener keinen hat; ohne `--prices` wird sie ebenfalls abgelehnt.

```text
$ cat prices.csv
part_number,price
# EUR, Angebot vom März
1FK2104-6AF,900
6SL3210-5HE11-0UF0,200
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2104-6AF --prices prices.csv
```

(Die EXCT-30 hat zwei Motoren mit je einem Antrieb: 2 × 900 + 2 × 200 = 2200 in der Spalte `price` der Zeile des 1FK2104-6AF, neben seinen 8,50 in `cost_kg`.)

| Option | Wirkung |
| --- | --- |
| `--series PREFIX` | Nur Artikelnummern, die so beginnen, z. B. `1FK2`, `1FT2105`, `1FK7`, `AM804` oder `AKM2G` |
| `--vendor NAME` | Die Netzspannungen dieses Herstellers, alle, wenn `--supply` keine nennt: `siemens`, `beckhoff`, `br`, `kollmorgen`, `lenze`, `mitsubishi`, `rexroth`, `sew`, `yaskawa`, oder `all` für jede Netzspannung jedes Herstellers. Die Kandidaten aller werden zusammen geordnet; die Spalten `vendor` und `supply` sagen, wessen jeder ist. Z. B. `--vendor beckhoff --series AM804` |
| `--supply 230v`, `400v` oder `s120` | `230v` und `400v`: die Motoren des S210 ([`motors_s210.csv`](../../catalog/siemens/motors_s210.csv)) bei dieser Netzspannung, jeder mit dem S210-Umrichter, den der Katalog D 32 neben ihm nennt (bei 230 V der einphasige, wo es einen gibt). `s120`: die Motoren an einem SINAMICS S120 an 400 V, die 1FK7 und 1FT7 aus [`motors_s120.csv`](../../catalog/siemens/motors_s120.csv) mit Datenblatt und die 1FK2 und 1FT2 aus ihren S120-Handbüchern, jeder mit seinem Single Motor Module (siehe [Bauteile nach Namen](#eine-reale-katalogmaschine-prüfen)). `s210new-230v`, `s210new-400v`: die Motoren des S210 mit den neuen Umrichtern 6SL5310, die D 32 neben ihnen nennt. `<hersteller>-<volt>v` (z. B. `beckhoff-400v`, `kollmorgen-240v`): die Motoren eines anderen Herstellers bei dieser Netzspannung, jeder mit dem Antrieb, den der Hersteller ihm zuordnet, oder, wo er keine Zuordnung veröffentlicht, dem kleinsten seiner Antriebe, der den Stillstandsstrom des Motors trägt ([der Katalog](../catalogue.md#other-makers)). Standard `400v` |
| `--gearboxes SERIES` | Jeden Motor zusätzlich mit jedem Getriebe dieser Baureihe probieren (`NRB`, `NRK`, `NLC` oder eine Baugröße wie `NRK070`), das an seinen Flansch passt und dessen Übersetzung zwischen der Hälfte und dem Doppelten der Übersetzung der Konfiguration liegt; bei einem Direktantrieb (Übersetzung 1) zwischen der Hälfte und dem Doppelten des klassischen Optimums für diesen Motor, neben dem Motor ohne Getriebe (siehe [welcher Antrieb passt am besten](#welcher-antrieb-passt-am-besten-rangfolge-lastmix-übersetzung-und-kinematikvergleich)). Nur für die Motoren, für die die Baureihe gebaut ist |
| `--axes` | Zusätzlich jede Achse des Katalogs probieren, die zur Art der Maschine passt (siehe unten) |
| `--prices DATEI` | Ihre Preisliste, `part_number,price` (siehe „Eigene Preise“ oben): fügt die Spalte `price` hinzu, ordnet vorgabemäßig danach und erlaubt `--rank-by price` |
| `--motor-id ID` | Einen Motor einer Maschine mit mehreren auslegen, den Motor `ID` einer Maschinendatei: jeder Kandidat wird `[parts.ID]`, die anderen Motoren bleiben, wie die Datei sie hat, die eigene Drehzahlverstärkung dieses Motors wird nachgestellt, `--gearboxes` passt zu seiner eigenen Übersetzung, und `cost_kg` ist das Gewicht dieses einen Motors (siehe [Maschinendateien](maschinendateien.md#motoren-die-sich-unterscheiden)). Nicht mit `--axes` |

| Spalte | Bedeutung |
| --- | --- |
| `axis` | Die Achse des Katalogs, auf der der Motor probiert wurde; leer für die eigene der Konfiguration |
| `motor`, `gearbox` | Der Kandidat. `gearbox` ist leer, wo das Getriebe der Konfiguration geblieben ist |
| `drive` | Der Antrieb, den der Katalog dem Motor zuordnet; der Zyklus wird gegen seine Ströme beurteilt (`drive-current`, `drive-peak-current`) |
| `vendor`, `supply` | Hersteller und Netzspannung, mit denen der Motor probiert wurde (`siemens` für `230v`, `400v`, `s120`, `s210new-*`) |
| `mass_kg` | Masse des Motors, mit Haltebremse, wo `parts.motor_brake` an ist und der Hersteller sie druckt, und seines Getriebes (Projektierungshandbuch von Siemens 01/2023, siehe [den Katalog](../catalogue.md)) |
| `cost_kg` | Was für den Preis steht: die eingebaute Masse, siehe oben |
| `price` | Nur mit `--prices`: Ihr Preis für die Teile des Kandidaten, leer, wo eines nicht in Ihrer Liste steht |
| `result` | `ok`, wenn jede Prüfung bestanden ist |
| `tightest_check` | Die Prüfung, die ihrer Grenze am nächsten kommt oder sie am weitesten überschreitet. Zwei Zwischenkreisprüfungen bleiben außen vor, solange sie bestehen, weil ihr Verhältnis nichts über die Reserve sagt: `dc-link-energy`, wenn ein Bremswiderstand arbeitet (die Kondensatoren füllen sich dann planmäßig bis zur Grenze), und `dc-link-overvoltage` (die Spannung liegt nie unter dem Ruhewert des Zwischenkreises). Der Durchhang des Riemens zählt, sobald er nicht besteht (ein gedrückter Abschnitt: `inf`). Mit `--motor-id` zählen nur die Prüfungen dieses Motors, und die der ganzen Maschine, wo sie nicht bestehen. Bei einem Kandidaten, der nicht simuliert wurde: der Grund (`config`, ein Fehler des Zyklus, `axis-stroke`, `axis-payload`, `axis-speed`) |
| `tightest_utilisation` | Wert geteilt durch Grenze dieser Prüfung |
| `peak_torque_nm` | Höchstes Spitzenmoment aller Motoren der Maschine; mit `--motor-id` das dieses Motors |
| `winding_rise_k` | Höchste eingeschwungene Übertemperatur der Wicklung über alle Motoren; mit `--motor-id` die dieses Motors |

**Andere Hersteller.** Seit dem 14. November 2026 hat der Katalog neben Siemens die Servomotoren und Antriebe von acht weiteren Herstellern, jeden Wert aus einem öffentlichen Dokument des Herstellers (Seite oder Tabelle in den Metadaten der Tabelle, keine Schätzungen). `--vendor all` probiert sie alle zusammen; die Spalten `vendor` und `supply` sagen, wessen ein Kandidat ist.

| Hersteller | Motoren, Antriebe | Netzspannungen | Zuordnung Motor–Antrieb |
| --- | --- | --- | --- |
| Beckhoff | AM8000/AM8500, AX8000 und AX5000 | `beckhoff-400v`, `beckhoff-480v` | Nicht veröffentlicht: der kleinste Antrieb, der den Stillstandsstrom trägt |
| B&R | 8LSA..-3, ACOPOS P3 | `br-400v` | Aus dem 8LS-Handbuch |
| Kollmorgen | AKM, AKM2G, AKD | `kollmorgen-240v`, `kollmorgen-400v` | AKM2G aus dem Auswahlhandbuch; AKM nach Stillstandsstrom |
| Lenze | MCS, m850, i950 | `lenze-400v` | Aus den Auswahltabellen |
| Mitsubishi | HK-KT, HK-ST, MR-J5 | `mitsubishi-200v`, `mitsubishi-400v` | Kombinationstabelle (Standarddrehmoment) |
| Rexroth | MS2N, ctrlX DRIVE | `rexroth-400v` | Nicht veröffentlicht: nach Stillstandsstrom |
| SEW | CMP, MOVIDRIVE system/modular | `sew-400v` | Motor-Umrichter-Zuordnung von MOVIDRIVE system |
| Yaskawa | SGM7J, SGM7A, SGD7S | `yaskawa-200v`, `yaskawa-400v` | Kombinationstabellen |

Was fehlt und wie der Simulator die Lücken füllt (Bemessungswerte, die SEW und Kollmorgen nicht drucken, Stillstandswerte, die Yaskawa und Mitsubishi nicht drucken, der Spitzenstrom der Mitsubishi-Verstärker, Zwischenkreisdaten), die Quellen und die Plausibilitätsprüfungen stehen im [Katalog](../catalogue.md#other-makers) (englisch).

Jeder Kandidat wird simuliert. Vor dem 14. November waren die Katalogwerte erst ein Sieb: die Motordrehzahl bei den höchsten Achsgeschwindigkeiten gegen die gemeinsame Bemessungsdrehzahl, das Starrkörpermoment bei den höchsten Beschleunigungen gegen das gemeinsame Maximalmoment, jede Achse zugleich an ihren Grenzen. Das schloss Motoren aus, die jede Prüfung bestehen (an der EXCT-30 bei 400 V 32 von 84, an der CoreXY 21); nun urteilen die Prüfungen: `motor-peak` gegen die Drehmoment-Drehzahl-Kennlinie, `motor-speed` gegen die Höchstdrehzahl. Ein Kandidat, der nicht laufen kann (ein Teil, das die Konfiguration nicht aufnimmt, ein abgelehnter Zyklus), steht mit `NaN` und dem Grund da. Der Fehlerkanal nennt, wie viele Kandidaten das waren, mit `--gearboxes` wie viele Motoren kein Getriebe der Baureihe passt (sie werden mit dem Getriebe der Konfiguration versucht, `gearbox` leer), und wie lange die Suche auf wie vielen Kernen gedauert hat.

Die Drehzahlverstärkung jedes Kandidaten wird nach der Regel aus [Bauteile nach Namen](#eine-reale-katalogmaschine-prüfen) nachgeführt: Quadratwurzel aus (Verhältnis der Trägheiten, die die Motoren drehen) × (Verhältnis der Rotorträgheiten), bezogen auf die Zahlen der Konfiguration. `--gearbox NAME` für die ganze Suche und `--gearboxes SERIES` liefern für dasselbe Paar dasselbe Ergebnis: Die Trägheit des Getriebes hat einen eigenen Schlüssel (`gearbox.inertia_at_input_kgm2`) und bleibt, wenn ein Motor eingesetzt wird.

Mit Getrieben, an der Einzelachse:

```text
$ sim-cli search single-axis --series 1FK2104 --gearboxes NRK070
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 35 candidates
No gearbox of the series fits, so tried with the config's own gearbox (gearbox empty in the table): 0 candidates
Search time on 16: 1.8 s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k
,1FK2104-4AF,NRK070-04-10,6SL3210-5HE10-4UF0,siemens,400v,4.30,4.30,ok,gearbox-input-speed,0.6859,0.7370,10.02
,1FK2104-4AF,NRK070-04-3,6SL3210-5HE10-4UF0,siemens,400v,4.30,4.30,ok,settling,0.5156,0.8449,8.03
,1FK2104-4AF,NRK070-04-4,6SL3210-5HE10-4UF0,siemens,400v,4.30,4.30,ok,settling,0.5108,0.7358,7.06
,1FK2104-4AF,NRK070-04-5,6SL3210-5HE10-4UF0,siemens,400v,4.30,4.30,ok,settling,0.4769,0.6916,6.96
...
```

Die Motoren des S120 an der EXCT-30:

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --supply s120 --series 1FK7
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 61 candidates
Search time on 16: 97.7 s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k
,1FK7040-2AK7,,6SL3120-1TE13-0AD0,siemens,s120,3.20,6.40,ok,motor-s1,0.8365,3.4591,60.32
,1FK7042-2AC7,,6SL3120-1TE13-0AD0,siemens,s120,4.60,9.20,ok,gearbox-radial-load,0.5012,3.4791,17.22
,1FK7042-2AF7,,6SL3120-1TE13-0AD0,siemens,s120,4.60,9.20,ok,gearbox-radial-load,0.5012,3.4794,17.99
,1FK7042-2AK7,,6SL3120-1TE15-0AD0,siemens,s120,4.60,9.20,ok,gearbox-radial-load,0.5012,3.4788,18.87
...
,1FK7034-2AK7,,6SL3120-1TE13-0AD0,siemens,s120,3.50,7.00,FAIL,settling,1.1471,3.3166,56.34
...
```

**Achskombinationen.** `--axes` behält Zyklus, Nutzlast und Hübe der Konfiguration und probiert jeden Motor auf jeder Achse des Katalogs, die zur Art der Maschine passt: beim T-Portal die Festo EXCT-15, -30 und -100 und die X/Z-Portale ELZI 30, 40 und 60 von Bahr; bei der Einzelachse die 56 Einzelachsen von Bahr. Jede Achse wird eingesetzt wie mit `[parts] axis` ([Bauteile nach Namen](#eine-reale-katalogmaschine-prüfen)). Bevor ein Motor probiert wird, schließen die Katalogwerte der Achse sie aus, wenn der Hub länger ist, als sie hat (`axis-stroke`; eine EXCT erhält den kürzesten Z-Hub, den Festo anbietet und der den der Konfiguration fasst), die Nutzlast über ihrer Nennlast liegt (`axis-payload`; Festos Nennlast, bei Bahr die dynamische Vertikallast des Schlittens gegen Z-Achse und Nutzlast) oder ein Achsgrenzwert der Konfiguration über ihrer Geschwindigkeit oder Beschleunigung liegt (`axis-speed`). Eine solche Achse hat eine Zeile ohne Motor. Auf dem Zyklus der EXCT-30, alle Motoren des S210 an 400 V:

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --axes
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 2 / 338 candidates
Search time on 16: 111.5 s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k
ELZI-40,1FK2205-2AF,,6SL3210-5HE11-0UF0,siemens,400v,4.75,28.55,ok,settling,0.6022,4.0878,14.90
ELZI-40,1FT2205-2AC,,6SL3210-5HE10-8UF0,siemens,400v,4.80,28.65,ok,settling,0.5931,4.0800,14.56
ELZI-40,1FT2205-2AF,,6SL3210-5HE11-0UF0,siemens,400v,4.80,28.65,ok,settling,0.5925,4.0894,14.96
...
EXCT-30,1FK2204-5AF,,6SL3210-5HE10-8UF0,siemens,400v,3.75,48.60,ok,dc-link-energy,0.7836,3.4353,21.36
...
EXCT-100,1FK2204-6AF,,6SL3210-5HE11-0UF0,siemens,400v,4.40,60.03,ok,settling,0.9970,4.8801,29.36
...
ELZI-40,1FK2204-6AF,,6SL3210-5HE11-0UF0,siemens,400v,4.40,27.85,FAIL,settling,1.1495,4.0196,15.18
...
ELZI-30,,,,,,NaN,NaN,FAIL,axis-speed,NaN,NaN,NaN
EXCT-15,,,,,,NaN,NaN,FAIL,axis-stroke,NaN,NaN,NaN
```

Das ELZI 40 von Bahr ist die leichteste Achse, die diesen Zyklus trägt (19,05 kg bei 1 m mal 0,25 m, gegen 41,1 kg für die EXCT-30), und steht deshalb vorn. Die EXCT-15 hat keinen Z-Hub von 250 mm; das ELZI 30 erlaubt 2 m/s, die Konfiguration verlangt 2,5 m/s. Lesen Sie die ELZI-Zeilen mit Vorsicht: Input Shaper, Riemenvorspannung, Reibung, Rahmen und Werkzeug sind Schätzwerte für die EXCT-30, und Bahr veröffentlicht weder die Nennlast des Portals noch die Dehnung des Riemens (der Riemen ist Megadynes HTD-kompatibler MTD5 in der Breite des Datenblatts).

Grenzen bei dieser Aufgabe:

- **Das Gewicht steht für den Preis.** Siehe oben. Das Gewicht des Antriebs zählt nicht mit: Die Umrichterdateien enthalten keines.
- Das Nachführen der Verstärkung ist eine Faustregel, keine Reglereinstellung nach dem Frequenzgang der Maschine. Ein Kandidat kann immer noch an seiner Verstärkung scheitern. Prüfen Sie einen gewählten Motor mit `tuning`.
- Die Achssuche behält alles von der Konfiguration, was die Achse nicht setzt: Getriebe, Rahmen, Input Shaper und Verstärkungen, den viskosen Anteil der Reibung und die ganze Reibung eines Portals (`estimated`: `axis-friction`). Die Einzelachsen von Bahr nennen keine bewegte Masse, also bleibt bei ihnen der Schlitten der Konfiguration (`axis-mass`); die maximalen Längen von Bahr gelten als längster Hub.
- Riemen werden nicht variiert; ein Riemen wird mit `--belt` benannt. Kombinationen verschiedener Motoren je Achse werden nicht gesucht.
- Die Zwischenkreiskapazität und der Bremswiderstand bleiben, wie die Konfiguration sie hat; die Einschaltspannung des Bremswiderstands und die Abschaltspannung werden auf die Zwischenkreisspannung des Motors skaliert (siehe den vorigen Abschnitt). Die Zeilen zum Bremsen eines Kandidaten mit anderem Antrieb beruhen also auf dem Zwischenkreis der Konfiguration.

## Welcher Antrieb passt am besten: Rangfolge, Lastmix, Übersetzung und Kinematikvergleich

Die Suche oben beantwortet „welcher ist der leichteste Motor, der besteht“. Mit diesen Optionen beantwortet dieselbe Suche mehr; die Tabelle hat dieselben Zeilen und mehr Spalten.

**Die breite Tabelle.** Nach `winding_rise_k` hat jede Zeile:

| Spalte | Bedeutung |
| --- | --- |
| `rank` | Der Platz der Zeile in der Rangfolge (`--rank-by`, unten) |
| `front` | `true` für einen bestandenen Kandidaten, den kein anderer bestandener in Kosten, Antriebsgröße (sein Nennstrom), Reserve (`tightest_utilisation`), Energie, Schleppfehler und Zykluszeit zugleich schlägt: die Kandidaten, die einen Blick wert sind, was auch immer am meisten zählt |
| `cycle_s` | Zykluszeit (mit Lastmix das gewichtete Mittel je Zyklus) |
| `unslowed_cycle_s` | Nur wo ein zeitoptimaler Zyklus für den Kandidaten verlangsamt wurde (`profile.time_optimal_cycle_limits`): die Zykluszeit, die sein Moment zuließe. Er besteht, aber nicht in dieser Zeit; vergleichen Sie `cycle_s` mit den anderen Zeilen oder ordnen Sie mit `--rank-by time`. Leer: nichts wurde verlangsamt |
| `energy_j` | Energie aus dem Netz je Zyklus, J: was die Antriebe aufnahmen, weniger was sie zurückspeisten, plus was der Bremswiderstand verheizte (wie die Front des Optimierers sie zählt), und was die Elektronik der Antriebe selbst in Wärme umsetzt |
| `thermal_utilisation` | Effektivmoment über dem Dauermoment des Motors, das höchste der Motoren |
| `drive_current_utilisation` | Effektivstrom des Antriebs über seinem Nennstrom (die Prüfung `drive-current`) |
| `following_error_m`, `settling_error_m` | Wie weit das Werkzeug seinem Sollwert höchstens nachlief, und wie weit es spät in einer Verweilzeit höchstens neben seinem Ziel stand, m |
| `inertia_ratio` | Last- über Motorträgheit in der Mitte des Verfahrwegs: was der Motor außer seinem Läufer dreht (die Last und das Getriebe selbst), auf seine Welle bezogen, über der Trägheit des Läufers; die höchste der Motoren (mit `--motor-id` die dieses Motors). Je Achse ist sie das Moment der starren Maschine je Beschleunigung dieser Achse über der Motorbeschleunigung, die das braucht, im Stand |
| `failing` | Jede Prüfung, die nicht besteht, getrennt durch `;` |
| `estimated` | Was Motor und Antrieb den Schätzwerten der Konfiguration überlassen (leer: alles aus dem Katalog): `motor-winding` (kein Wicklungswiderstand und keine Induktivität), `motor-winding-derived` (beide aus der Bremstabelle des Herstellers errechnet: 1FK2 und 1FT2 von Siemens), `motor-thermal-time`, `motor-pole-pairs`, `motor-brake` (eine Bremse ist gewählt, der Hersteller druckt Trägheit und Gewicht damit nicht), `motor-standstill` und `motor-rated` (ein anderer Hersteller druckt keine Stillstands- oder keine Bemessungswerte; die jeweils anderen stehen dafür), `drive-max-current` (kein Spitzenstrom gedruckt: Mitsubishi), `drive-base-load` (kein Grundlaststrom: jeder Antrieb außer den S120 Motor Modules), `drive-derating` (die Ströme des Antriebs durch Einbaubedingungen gemindert, die nicht die Bemessungsbedingungen sind) |
| `u_<prüfung>` | Eine Spalte je Prüfung irgendeines Kandidaten: ihre Auslastung, Wert über Grenze (bei einer Lebensdauer Grenze über Wert), die höchste der Motoren. Leer, wo ein Kandidat diese Prüfung nicht hat |

**Nach dem ordnen, was zählt.** `--rank-by` ordnet die bestandenen Kandidaten nach `cost` (Vorgabe), `margin` (Auslastung der knappsten Prüfung), `energy`, `error` (Schleppfehler), `thermal`, `inertia` (Trägheitsverhältnis), `drive` (Nennstrom des Antriebs), `time` (Zykluszeit, die sich bei einem zeitoptimalen Zyklus von Motor zu Motor unterscheidet) oder `price` (Ihre Preisliste, `--prices`; mit ihr die Vorgabe), oder nach einer gewichteten Mischung wie `--rank-by cost=1,energy=0.5`: jede Größe über der besten aller bestandenen Kandidaten, mal ihr Gewicht, summiert, sodass Kilogramm und Joule so zählen, wie die Gewichte sagen. Die nicht bestandenen folgen wie bisher.

**Der Antrieb als Suchdimension.** `--drives neighbours` probiert jeden Motor mit dem Antrieb, den der Katalog ihm zuordnet, und mit der nächstkleineren und nächstgrößeren Baugröße nach Nennausgangsstrom: unter den S210-Umrichtern der Netzspannung (bei 230 V die 1 AC und 3 AC, bei 400 V die 3 AC), den S120 Single Motor Modules oder den Antrieben des Herstellers bei dieser Netzspannung. `--drives all` probiert jeden Antrieb der Netzspannung. Ein kleinerer Antrieb wird gegen seine eigenen Ströme beurteilt (`drive-current`, `drive-peak-current`) und begrenzt mit effects.drive_current_limit den simulierten Strom. Am EXCT-30 läuft der 1FK2204-5AF am 6SL3210-5HE10-4UF0 (1,2 A) mit 0,990 seines Nennstroms, an seinem zugeordneten 5HE10-8UF0 (2,3 A) mit 0,52:

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2 --drives neighbours
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 77 candidates
Search time on 16: 47.4 s
motor,drive,cost_kg,result,tightest_check,tightest_utilisation,rank,front,cycle_s,energy_j,thermal_utilisation,drive_current_utilisation,inertia_ratio,estimated
1FK2204-5AF,6SL3210-5HE10-4UF0,7.50,ok,drive-current,0.9901,1,true,2.0480,489.21,0.5253,0.9901,15.293,motor-winding-derived;motor-pole-pairs;drive-base-load
1FK2204-5AF,6SL3210-5HE10-8UF0,7.50,ok,dc-link-energy,0.7936,2,true,2.0480,538.37,0.5253,0.5166,15.293,motor-winding-derived;motor-pole-pairs;drive-base-load
1FK2204-5AF,6SL3210-5HE11-0UF0,7.50,ok,dc-link-energy,0.7936,3,false,2.0480,591.61,0.5253,0.3960,15.293,motor-winding-derived;motor-pole-pairs;drive-base-load
1FK2204-5AK,6SL3210-5HE11-0UF0,7.50,ok,dc-link-energy,0.7782,4,true,2.0480,588.73,1.4007,0.7756,15.293,motor-winding-derived;motor-pole-pairs;drive-base-load
...
```

(Spalten aus der Tabelle ausgewählt.) Der Katalog kennt kein Gewicht eines Antriebs, daher lässt `cost_kg` den Antrieb aus; die Front und `--rank-by drive` zählen stattdessen seine Größe.

**Lastmix.** Eine Maschine fährt selten nur einen Zyklus. Jeden Zyklus als eigene Konfiguration angeben, mehrere `--config DATEI`, und mit `--weights G1,G2,...`, wie oft jeder läuft (ohne: je 1): Gewicht 3 gegen 1 sind drei Zyklen des ersten auf einen des zweiten. Jeder Kandidat fährt jeden Zyklus mit denselben Teilen und wird nach dem schlechtesten Ergebnis je Prüfung beurteilt (eine Spitze, eine Drehzahl, eine Lebensdauer), die Wärme aber über den Mix, da die Zyklen sich abwechseln, jeder w-mal hintereinander, in der angegebenen Reihenfolge, immer wieder: das Höchste, was das Temperaturmodell der Wicklung in diesem periodischen Zustand erreicht (ihr einer Knoten, oder zwei mit `effects.motor_thermal_nodes`, ihr Widerstand mit der Temperatur steigend), getrieben von der Wärme jedes Zyklus; der Effektivstrom des Antriebs über das thermische Abbild des Antriebs (`ratings.drive_overload_time_constant_s`, mit den Chips, wo die Konfiguration `drive_chip_share` hat; ohne Zeitkonstante sqrt(Σ w I² t / Σ w t) der Effektivströme I der Zyklen); `motor-s1` und `thermal_utilisation` als Anteil jedes Zyklus an seiner Grenze, quadriert in den einen Knoten des Motors. Zyklen, viel kürzer als die Zeitkonstanten (Minuten), ergeben die Wärme des Mittels, viel längere die des schlechtesten Zyklus selbst. `energy_j` und `cycle_s` sind das gewichtete Mittel je Zyklus. Die Teile und `--set` der Kommandozeile gehen in jede Konfiguration; auf der ersten wird die Suche aufgesetzt. Jede Konfiguration darf ihre eigene Bahn oder Zeitplanung haben. Am EXCT-30 mit drei Zyklen leerem Greifer auf einen mit 3 kg Nutzlast (`exct-30-empty.toml`, nicht im Repository: `exct-30.toml` mit `effects.payload = false`) sinkt die thermische Auslastung des 1FK2204-5AF von 0,53 auf 0,47, und seine knappste Prüfung bleibt die Bremsenergie des beladenen Zyklus; die 1FK2104 scheitern am beladenen Zyklus an `settling`, wie allein (27. Dezember 2026):

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --config exct-30-empty.toml --weights 1,3 --series 1FK2 --rank-by cost=1,energy=1
motor,drive,cost_kg,result,tightest_check,tightest_utilisation,rank,front,cycle_s,energy_j,thermal_utilisation,drive_current_utilisation
1FK2204-5AF,6SL3210-5HE10-8UF0,7.50,ok,dc-link-energy,0.7936,1,true,2.0480,526.56,0.4696,0.4798
1FK2204-6AF,6SL3210-5HE11-0UF0,8.80,ok,dc-link-energy,0.8100,2,true,2.0480,564.32,0.3601,0.3769
1FK2204-5AK,6SL3210-5HE11-5UF0,7.50,ok,dc-link-energy,0.7782,3,true,2.0480,658.88,1.2522,0.4322
...
```

**Andere Bauteile als Motoren.** `search MASCHINE --part ART` probiert statt der Motoren jedes Bauteil einer Art: `coupling` (Kupplung), `brake` (Bremse), `pinion` (Ritzel), `rack` (Zahnstange), `valve` (Ventil), `cup` (Sauger), `ejector` (Ejektor), `bearing` (Lager), `chain` (Kette), `scale` (Längenmessgerät), `cable_chain` (Energiekette), `buffer` (Stoßdämpfer), `screw_bearing` (Spindellager), `rope` (Drahtseil), `pulley` (Zahnriemenscheibe), `safety_device` (Schutzeinrichtung) oder `safety_relay` (Sicherheitsschaltgerät). Der Motor und alles andere bleiben, wie sie sind. Eine Zeile je Bauteil: `part,part_number,maker,mass_kg,result,tightest_check,tightest_utilisation,refused,estimated`, zuerst die bestandenen, das leichteste oben. `refused` sagt, warum die Maschine ein Bauteil nicht nimmt, `estimated`, was der Hersteller nicht angibt. Sauger werden in der Stückzahl der Konfiguration probiert (`parts.cup = "...x4"`), ohne Namen einer. Ein Bauteil, das keine Prüfung beurteilt, besteht bei jedem Zyklus: `tightest_check` zeigt, ob das Bauteil überhaupt die Grenze setzt. Die Optionen der Motorsuche (`--gearboxes`, `--vendor`, ...) gehen nicht zusammen mit `--part`. In der App steht das unter „Andere Bauteile“ auf der Seite der Suche, in Python heißt es `search_parts(config, kind)`, für einen Assistenten ist es das Werkzeug `find_part`.

**Robuste Rangfolge.** `--robust N` beurteilt die ersten N bestandenen Kandidaten noch einmal, jeden an der ungünstigsten Ecke der Grenzen seiner eigenen Konfiguration (`verdicts --bands --worst`; die Grenzen folgen einem eingesetzten Teil wie bei `verdicts`), und fügt die Spalten `robust_rank`, `robust_result`, `robust_check` und `robust_utilisation` hinzu; die Fehlerausgabe sagt, ob sich die Reihenfolge der N ändert (wer an der ungünstigsten Ecke besteht, zuerst). Das kostet je Kandidat eine Suche nach der ungünstigsten Ecke, einige hundert Zyklen bei einer Konfiguration mit vielen Grenzen: am EXCT-30 brauchten vier Kandidaten 14 Minuten auf 16 Threads. In diesem Lauf vom 25. Dezember 2026 mit einer früheren Konfiguration fielen alle vier an ihrer ungünstigsten Ecke durch, der erste an `thermal-warm-start` (sein Warmstart schwang dort nicht ein), der zweite an `settling` (Auslastung 3,82), die anderen an `pulley-bearing-life` (beide 2,01), und die Reihenfolge blieb (`search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2 --robust 4`). Mit Lastmix wird jede Konfiguration an ihrer eigenen ungünstigsten Ecke beurteilt, und diese Urteile werden gemischt, wie die Suche die Zyklen mischt (die Wärme über den Mix).

**Übersetzung und Riemenscheibenradius.** `sim-cli transmission MASCHINE` fährt die Getriebeübersetzung (`--key gearbox.ratio`, Vorgabe) oder den Riemenscheibenradius (`--key geometry.pulley_radius_m`) von `--from` bis `--to` in `--count` logarithmisch gleich verteilten Werten durch (ohne Angabe die Hälfte bis das Doppelte des Werts der Konfiguration, 9 Werte), jeden auf dem Zyklus mit dafür nachgestellter Drehzahlverstärkung, und fügt das klassische Optimum hinzu: den Wert, bei dem die Motoren das kleinste Moment je Beschleunigung brauchen (bei reiner Trägheit ist J_m i + J_L / i bei i = sqrt(J_L / J_m) am kleinsten). Ein durchfahrener Riemenscheibenradius nimmt die Trägheit der Scheibe `pulley.inertia_kgm2` als Scheibe gleicher Breite und gleichen Werkstoffs mit, mit r⁴. Jede Zeile hat das Moment je Beschleunigung (jeder Achse nacheinander, summiert), das Trägheitsverhältnis, die Zykluszeit und das Ergebnis mit der knappsten Prüfung; die Fehlerausgabe nennt das klassische Optimum und den besten Wert für den Zyklus (die bestandene Zeile mit der meisten Reserve). Mit `--gearboxes BAUREIHE` und einem Motor (`--motor` oder `[parts] motor` der Konfiguration) laufen zusätzlich die Getriebe der Baureihe, die zwischen der Hälfte und dem Doppelten der besten Übersetzung an den Motor passen, als Zeilen `catalogue`. Das EXCT-30 ist ein Direktantrieb (Übersetzung 1):

```text
$ sim-cli transmission t-gantry --config crates/machine-t-gantry/exct-30.toml --motor 1FK2104-5AF --from 1 --to 20 --count 7 --gearboxes NRK
Classic optimum (least torque per unit acceleration) and best value for the cycle of gearbox.ratio: 4.8212, 2.7144
kind,value,gearbox,torque_per_acceleration,inertia_ratio,cycle_s,result,tightest_check,tightest_utilisation,torque_unit
sweep,1.000000,,0.396192,30.5862,2.0480,FAIL,settling,2.2623,N m
sweep,1.647549,,0.257479,11.2680,2.0480,FAIL,settling,1.0413,N m
sweep,2.714418,,0.184297,4.1512,2.0480,ok,dc-link-energy,0.8145,N m
sweep,4.472136,,0.158020,1.5293,2.0480,FAIL,motor-speed,1.0007,N m
classic,4.821192,,0.157575,1.3159,2.0480,FAIL,motor-speed,1.0778,N m
...
catalogue,3.000000,NRK070-04-3,0.190350,3.6985,2.0480,ok,dc-link-energy,0.8683,N m
catalogue,4.000000,NRK070-04-4,0.174208,2.1239,2.0480,ok,motor-speed,0.8950,N m
catalogue,5.000000,NRK070-04-5,0.172262,1.4019,2.0480,FAIL,motor-speed,1.1177,N m
...
```

Das klassische Optimum (4,8) braucht das kleinste Moment, besteht aber nicht: Der Motor müsste das 1,08-Fache seiner Höchstdrehzahl drehen. Auch der Direktantrieb (Übersetzung 1) und die Übersetzung 1,65 bestehen nicht, an `settling` (siehe [Bauteile über den Namen](#eine-reale-katalogmaschine-prüfen)). Bei 2,7 besteht der Zyklus; bei 4,5 ist die Höchstdrehzahl des Motors knapp überschritten. Am besten für diesen Zyklus ist 2,71; die NRK-Getriebe mit den Übersetzungen 3 und 4, die an den Flansch passen, bestehen, die mit 5 nicht. `search --gearboxes BAUREIHE` macht dasselbe bei einem Direktantrieb: es probiert jeden Motor ohne Getriebe und mit den Getrieben der Baureihe um sein eigenes klassisches Optimum (die Wurzel aus Last- über Läuferträgheit); bei einer Maschine mit Getriebe wie bisher um die Übersetzung der Konfiguration.

**Querkraft am Getriebe je Motor.** `gearbox-radial-load` wird je Motor beurteilt: die höchste Querkraft jeder Welle gegen das eigene `ratings.shaft_max_radial_load_n` dieses Motors (ein kleineres Z-Getriebe hat sein eigenes, `[ratings.<id>]`). Vor dem 14. November wurde sie einmal für die Maschine beurteilt, die höchste Welle gegen das gemeinsame Rating; bei einer Maschine, die keine Welle ihrer eigenen Motoren meldet, ist das weiterhin so.

### Welche Kinematik für eine Aufgabe

`sim-cli compare-kinematics AUFGABE.toml --machines ID,ID,...` fährt eine Aufgabe auf mehreren Kinematiken und gibt je Maschine die beste Kombination von Teilen nebeneinander aus. Die Aufgabendatei ([`examples/pick-place-task.toml`](../../examples/pick-place-task.toml)) steht im Werkzeugraum:

| Schlüssel | Bedeutung |
| --- | --- |
| `pick`, `place` | x, y, z in m vom Ursprung jeder Maschine aus, z nach oben |
| `lift_m` | Wie weit das Werkzeug über Aufnahme und Ablage hebt |
| `dwell_s` | Wie lange der Greifer bei Aufnahme und Ablage wirkt |
| `pick_deg`, `place_deg` | Wie das Teil bei der Aufnahme um z gedreht liegt und bei der Ablage liegen soll, in Grad; auch je `[[job]]`. Das Werkzeug dreht, während es fährt, auf dem kürzesten Weg, den die Grenzen der Drehachse lassen. Eine Maschine ohne Drehachse wird abgelehnt (`task-turn-missing`). Ohne Angabe wird nicht gedreht |
| `payload_inertia_kgm2` | Das Trägheitsmoment des Teils um die Drehachse, in das der Nutzlast in der Konfiguration. Bei einem Arm gilt es um den eigenen Schwerpunkt des Teils |
| `payload_kg` | Die Nutzlast, in `mass.payload_kg` jeder Konfiguration (abgelehnt bei einer Maschine, deren Konfiguration keine hat) |
| `cycle_time_s` oder `rate_per_min` | Das Ziel: eine Aufnahme und eine Ablage in dieser Zeit; `meets` sagt, ob der beste Kandidat besteht und so schnell ist |
| `via` | Wahlweise Punkte, durch die der Weg hinüber führt (das `via` von `[[cycle.segment]]`) |
| `set` | Wahlweise Einstellungen für die Konfiguration jeder Maschine, z. B. `['profile.cycle_timing = "time_optimal"']` |
| `[origin]` | Wahlweise je Maschinen-ID ihr Ursprung in ihren eigenen Werkzeugkoordinaten (ein Wert je Achse); ohne Angabe die Mitte ihrer Achsbereiche |

Jede Maschine bekommt den Zyklus: Start über der Aufnahme, hinab (der Greifer schließt und verweilt), hoch, hinüber durch die Via-Punkte, hinab zur Ablage (er öffnet), hoch, zurück. Eine Position der Aufgabe geht an die Achse der Maschine mit der ID `x`, `y` oder `z` (in m); ihre anderen Achsen bleiben am Ursprung. Eine Maschine, auf die die Aufgabe nicht passt, steht mit dem Grund in der Liste: `task-axis-missing` (die Aufgabe bewegt längs einer Achse, die die Maschine nicht hat, z. B. z beim H-Bot), `task-out-of-range` (eine Pose jenseits eines Achsbereichs), der eigene Grund der Maschine für eine Pose, die sie nicht erreicht (z. B. außerhalb des Arbeitsraums eines Deltas), `task-payload`, `task-origin` oder `task-set`. Dann läuft auf jeder die Katalogsuche, bei der eigenen Netzspannung jeder Maschine, wenn `--supply` oder `--vendor` keine nennt, mit `--series`, `--gearboxes`, `--drives` und `--rank-by` wie bei `search`. Maschinen nach ID und zusätzlich jede `--machine-file DATEI`, jede mit ihrer Vorgabekonfiguration und `--set`.

```text
$ sim-cli compare-kinematics examples/pick-place-task.toml --machines t-gantry,delta-d3,delta-d2 --machine-file machines/h-bot.toml --series 1FK2
machine,result,refused,motor,gearbox,drive,supply,cost_kg,cycle_s,target_s,meets,energy_j,tightest_check,tightest_utilisation,thermal_utilisation,following_error_m,inertia_ratio,passing,tried,estimated
t-gantry,ok,,1FK2203-2AK,,6SL3210-5HE10-4UF0,400v,3.06,2.0720,1.5000,false,415.24,settling,0.9950,0.6766,4.0277e-4,5.770,26,28,motor-winding-derived;motor-pole-pairs;drive-base-load
delta-d3,ok,,1FK2104-5AF,,6SL3210-5HE10-8UF0,400v,11.10,0.7620,1.5000,true,244.12,settling,0.7674,0.7462,1.4442e-3,34.063,22,28,motor-winding-derived;motor-pole-pairs;drive-base-load
delta-d2,ok,,1FK2104-5AF,,6SL3210-5HE10-8UF0,400v,7.40,0.7620,1.5000,true,181.75,motor-s1,0.6310,0.6311,8.8504e-4,18.963,22,28,motor-winding-derived;motor-pole-pairs;drive-base-load
h-bot,refused,task-axis-missing z,,,,,,,1.5000,false,,,,,,,0,0,
```

Der leichteste Motor des Portals besteht, sein Zyklus dauert bei den eigenen Achsgrenzen des Portals aber 2,07 s statt der verlangten 1,5 s; beide Deltas schaffen ihn in 0,76 s. Der Zyklus ist so geplant, wie jede Konfiguration ihn plant; für einen Vergleich an den Grenzen der Motoren die Zeitplanung in `set` setzen.

Die Python-Funktion `sizing` gibt dieselben Spalten aus ([Python](python.md)).

## Von der Aufgabe zur Maschine, und warum ein Zyklus so lange dauert

Vier Befehle legen aus, statt Vorhandenes zu prüfen. In der App stehen sie im Reiter **Auslegung**, im einfachen Modus als **Ich
habe eine Aufgabe** über den Maschinenkarten und **Warum dauert das so lange?** unter einem Ergebnis.

### Eine Maschine für eine Aufgabe

`sim-cli design AUFGABE.toml` sucht Maße, Lage, Achsgrenzen, Motoren, Getriebe und Antriebe zusammen und schlägt drei Maschinen
vor: die leichteste (mit `--prices DATEI` die günstigste), die schnellste und die sparsamste. Alle drei schaffen die Aufgabe und
bestehen jede Prüfung. `--write PREFIX` schreibt sie als Konfigurationen.

```text
$ sim-cli design examples/design-task.toml --quick --series 1FK2 --write picker
```

Die Aufgabendatei ist die von `compare-kinematics` mit weiteren Schlüsseln:

| Schlüssel | Bedeutung |
| --- | --- |
| `[[job]]` mit `pick`, `place`, `pick_deg`, `place_deg` | Mehrere Aufträge nacheinander, statt `pick` und `place` |
| `accuracy_m` | Wie nah am Ziel das Werkzeug sein muss, wenn eine Verweilzeit beginnt (`settling`) |
| `life_h` | Die Lebensdauer, die Führungen, Getriebe und Lager erreichen müssen |
| `max_power_w` | Die höchste mittlere Leistung aus dem Netz (`supply-power`) |
| `[space]` mit `centre_m`, `size_m` | Der Raum, in dem die ganze Maschine über den Zyklus bleiben muss (`fits-space`) |
| `[[forbidden]]` mit `name`, `centre_m`, `size_m` | Kästen, die sie meiden muss (`collision`) |
| `mount = "free"` oder `[mount]` mit `at_m`, `turn_deg` | Wo die Maschine steht: gesucht; oder an einem Ort, in Vierteldrehungen um z gedreht. Ohne Angabe liegt die Aufgabe in der Mitte der Achsbereiche |
| `[sizes]` | Maße, die eingehalten werden, nach Konfigurationsschlüssel: ein Wert oder `[kleinstes, größtes]` |

So sucht es: Ein lateinischer Hyperwürfel aus `--sets` Sätzen von Maßen und Lagen (2000, mit `--quick` 400) wird an der starren
Maschine gewogen, was keine Simulation kostet: Erreicht sie jeden Punkt, passt sie in den Raum, wie stark sind die Motoren
belastet? Die besten `--simulated` (50, mit `--quick` 5) und einige zufällig gezogene werden mit jedem passenden Motor simuliert,
danach die besten in kleinen Schritten verfeinert und so lange beschleunigt, bis eine Prüfung fällt. Alles Vorgeschlagene wurde
simuliert und geprüft. Die volle Suche prüft die Vorschläge auch in den Fehlerbändern. Das Ergebnis ist das beste gefundene, nicht
bewiesen das beste überhaupt; derselbe `--seed` gibt dasselbe Ergebnis. Schafft nichts die Aufgabe, sagt es, was am nächsten
kommt und woran es scheitert, und endet mit Code 1.

Welche Maße sich ändern dürfen, steht in der `design.toml` der Maschine
([Konfigurationsreferenz](../config-reference.md#designtoml)). Ohne `--machines` wird jede Maschine probiert, die eine hat; das dauert einige Minuten (`--quick`: unter einer Minute je Maschine).
`--machine-file` nimmt eine Maschinendatei dazu. Das Gewicht ist das der Motoren, Getriebe und bewegten Teile, ohne Gestell.
`examples/design-task.toml` zeigt jeden Schlüssel.

### Gestell, Träger und Gegengewicht

`sim-cli stand <maschine> --table 1.4x0.6x0.8 --profile "8 80x80" --write aus.toml` stellt eine Maschine auf einen Tisch aus
Aluminiumprofil; es gibt Gewicht und Spannung jedes Stabs und die tiefsten Eigenfrequenzen aus. `--choose stand` probiert dort
jedes Profil von item und Bosch Rexroth, `--choose beam` als Träger des T-Portals, und nennt das leichteste, das die Grenzen in
`[ratings]` hält. In der App: **Auslegung**, Abschnitt *Gestell und Träger*. Ohne `stand.joint_stiffness_nm_rad` gelten die Ecken
als vollkommen steif; ein echtes Gestell ist also weicher.

Ein Gegengewicht, eine Gasfeder oder eine Feder, die einer Hubachse hilft, ist ein `[[balancer]]` in der Konfiguration
([Konfigurationsreferenz](../config-reference.md#balancer)), mit `effects.balancer = true`:

```toml
[[balancer]]
axis = "z"
kind = "counterweight"
mass_kg = 5.0
carried_by = ["x"]
```

Die Prüfurteile sagen dann auch, ob das Seil straff bleibt, ob der Hub der Feder reicht und ob die Bremse die Last allein hält, wenn
der Ausgleich ausfällt.

`[payload.product]` sagt, wie hoch und breit das Produkt ist; `product-tip` und `product-slip` sagen, ob es stehen bleibt.

### Halten Stäbe, Schweißnähte und Schrauben?

In der Konfiguration steht, welches Signal welches Teil belastet; dann beurteilt jeder Lauf es mit:

```toml
[strength]
fatigue_safety_factor = 1.35         # [estimate]

[[strength.weld]]
id = "bracket"
force = "axis.x.guide_load"              # ein Signal Ihrer Maschine
area_m2 = 4.0e-4
detail_category_pa = 40e6            # [estimate] aus der Tabelle Ihrer Norm

[[strength.bolt]]
id = "gearbox flange"
size = "M8"
grade = "8.8"
count = 4
axial = "axis.x.guide_load"
thread_friction = 0.12               # [estimate]
tightening_factor = 1.6
load_factor = 0.2                    # [estimate]
settling_loss_n = 1500.0             # [estimate]
```

`sim-cli strength MASCHINE --config DATEI` listet jeden Stab, jede Naht und Schraube und die Stäbe eines `[stand]`: Knicken, Fließen,
Ermüdung über `ratings.required_life_h`, Klaffen und Rutschen der Verbindung. Jede Zahl ist der Anteil dessen, was das Teil aushält;
über 1 ist es durchgefallen. Ein Anteil von 0 bei der Ermüdung heißt, dass keine Schwingung des Zyklus groß genug ist, um zu zählen.

```text
$ sim-cli strength single-axis --config meine.toml
quantity,of,value,standard_error,unit,limit,result,low,high
weld-fatigue,Konsole,0.000000e0,,,1.000000e0,ok,,
bolt-stress,Getriebeflansch,8.226566e-1,,,1.000000e0,ok,,
bolt-opening,Getriebeflansch,1.160313e-3,,,1.000000e0,ok,,
bolt-fatigue,Getriebeflansch,2.471777e-4,,,1.000000e0,ok,,
```

`verdicts`, der Bericht und die Prüfungen der App zeigen jeweils das schlechteste Teil. Alle Schlüssel
stehen in der [Konfigurationsreferenz](../config-reference.md#strength), die Formeln und was sie weglassen in der
[Modellreferenz](modellreferenz.md#festigkeit). In der App: Reiter Inbetriebnahme; in Python `strength`, über MCP
`strength_of_parts`. Es ist eine Auslegungsprüfung: Ein Nachweis hat Bedingungen, die ein Programm nicht sieht, etwa wie die Naht
gemacht und geprüft wird.

### Ein Kundenprojekt und das Angebot

Ein Projekt ist ein Ordner mit einer `project.toml`: was der Kunde fordert, die Maschinen, die dafür probiert wurden, wie weit jede ist, und was
das Angebot braucht. [`examples/project`](../../examples/project/project.toml) ist eines.

```text
$ sim-cli project new zelle-7 --name "Zelle 7"
$ sim-cli project add zelle-7 t-gantry --config meine.toml --motor 1FK2205-4AF --name "Portal"
$ sim-cli project check zelle-7
$ sim-cli project status zelle-7 "Portal" chosen
$ sim-cli project offer zelle-7 --out angebot.pdf --lang de
```

`add` kopiert die Konfigurationsdatei mit ihren Kommentaren in den Ordner und schreibt, was die Kommandozeile darüber setzt, als `set` der
Variante. `check` lässt jede Variante laufen und gibt eine Tabelle aus, eine Zeile je Variante, mit Wert und Ergebnis zu jeder Anforderung; der
Rückgabewert ist 1, wenn keine Variante alle erfüllt. Eine Anforderung betrifft eine dieser Größen (`of`), zwischen `min` und `max`:

| `of` | Was |
| --- | --- |
| `cycle_time_s`, `energy_j`, `power_w` | Eines Durchlaufs: Zeit, Energie aus dem Netz, eins durchs andere |
| `path_error_m`, `tracking_error_m`, `dwell_error_m` | Wie weit das Werkzeug von seiner Bahn, von seinem Sollwert und beim Verweilen vom Ziel war |
| `parts_mass_kg`, `price` | Die in `[parts]` genannten Bauteile, beim Preis samt den eigenen Positionen des Angebots; offen, wo Katalog oder Preisliste eines nicht haben |
| `checks` | Wie viele Prüfungen der Simulation durchfallen (ohne Grenze `max = 0`) |
| eine Prüfung, `motor-thermal` | Ihr Wert am Motor, der seiner Grenze am nächsten ist; ohne `min` und `max` gilt ihre eigene Grenze |
| ein Konfigurationswert, `mass.payload_kg` | Der Wert selbst |

Das Angebot hat das Logo (PNG, JPEG oder SVG; ein PDF nimmt ein JPEG oder ein PNG ohne Transparenz), die Firma, die Leistungsdaten gegen
das Geforderte, die Bauteile mit Preisen und die Annahmen: eigene Hinweise, die Prüfungen, die auf Schätzungen beruhen, und die nicht
beurteilten. `markup = 0.25` verkauft die Bauteile zum 1,25-Fachen der Listenpreise; das Angebot sagt das nicht. Ein Bauteil ohne Preis bleibt
im Angebot sichtbar offen, und die Summe heißt dann unvollständig.

In der App steht das alles im Reiter Projekt: die Varianten nebeneinander, die gezeigte Maschine per Knopf hinzugefügt, eine Variante geöffnet,
das Angebot geschrieben. In Python ist es `project_check`, über MCP `check_project`. Kundennamen und Preise bleiben in Ihrem Ordner: Keine
Fehlermeldung wiederholt sie.

### Die Maschine als CAD-Datei

`sim-cli cad delta-d3 --out delta.step` schreibt die Körper, die die 3D-Ansicht zeichnet: Quader und Zylinder mit Namen, Lage und Farbe, als
STEP-Baugruppe in mm (AP214, z nach oben); `--out delta.glb` schreibt dasselbe als GLB in m, `--out delta.3mf`
als 3MF in mm mit geschlossenen Netzen, Namen und Farben. `--pose 0,0.1,-0.8` stellt das Werkzeug woanders hin
als an den Start. Der Knopf CAD-Datei… der App (Reiter Konfigurationsdatei) schreibt die Maschine, wie sie auf dem Schirm steht; in Python ist es `cad`, über
MCP `export_cad`. Die Körper sind Hüllen für den Einbauraum, **keine Fertigungszeichnung**; das steht auch in der Datei. Zahnriemen und
Bahnen sind Streifen von 4 mm Dicke, Seile und Stangen sind rund.

### Die Maschine und ihr Zyklus für andere Programme

`sim-cli export MASCHINE --out DATEI` schreibt die Datei, die ihre Endung nennt. `--path DATEI` setzt einen Weg oder ein Programm an die Stelle
des Zyklus. Eine Maschine oder Bewegung, die das Format nicht fasst, wird mit dem Grund abgelehnt. In der App ist es der Knopf Für andere
Programme… (Reiter Konfigurationsdatei; ohne die Arbeitsmappe), in Python `export`, über MCP `export_for`.

| Endung | Für | Was darin steht |
|---|---|---|
| `.xlsx` | Excel, LibreOffice | Die Tabellen von `analyze`, `verdicts`, `parts` und `run` (`--time`, `--every`), je ein Blatt: echte Zahlen, Einheiten in der fixierten Kopfzeile. `--out DATEI.xlsx` eines anderen Befehls schreibt dessen eine Tabelle |
| `.3mf` | 3D-Druck, CAD | Die Körper der 3D-Ansicht, wie `cad` sie schreibt |
| `.xml` | MuJoCo (MJCF) | Körper mit Masse, Schwerpunkt und Trägheit, Gelenke mit Grenzen, Motoren mit Übersetzung und Momentgrenze, Dämpfung, trockene Reibung und Rotorträgheit |
| `.urdf`, `.zip` | ROS 2 | Dasselbe als URDF mit `ros2_control`-Block; das Paket fügt `package.xml`, eine Startdatei, Gelenkgrenzen und Regler hinzu |
| `.yaml` | ROS 2 | Zyklus oder Weg als JointTrajectory, alle 10 ms ein Punkt mit Positionen und Geschwindigkeiten |
| `.src`, `.mod`, `.nc` (`.ngc`, `.gcode`) | KUKA KRL, ABB RAPID, G-Code | Punkte, Geschwindigkeiten, Überschleifen, Wartezeiten und Greiferausgänge; der Kopf nennt Einheiten, Bezugssystem und was zu prüfen ist |

Was Sie vorher wissen sollten:

- **Testen Sie ein Roboterprogramm zuerst langsam an der echten Zelle, mit dort eingestelltem Werkzeug, Basis und Last.** Die Steuerung plant
  ihre Beschleunigungen selbst, ihre Zeit weicht also von der simulierten ab. Der Roboter selbst steht nicht in der Datei, und ob er die
  Punkte und Geschwindigkeiten erreicht, ist nicht geprüft: Eine KUKA hält bei einem `$VEL.CP` über ihrem eigenen `$VEL_MA.CP` an.
- MuJoCo und ROS bekommen starre Körper. Nachgiebigkeit von Riemen und Getriebe, Spiel, Regelkreise und Versorgung bleiben hier.
- Ein Delta hat geschlossene Ketten. MuJoCo bekommt sie als `equality`-Bedingungen; ein URDF ist ein Baum und fasst sie nicht, daher wird es
  abgelehnt. Jede Maschine ohne starres Modell ihrer Körper (Hexapod, Tripod, Seilroboter und andere) lehnen beide ab. Eine
  Maschinendatei wird geschrieben, wenn ihre Achsen aufeinander stehen (die Portale, ein H-Bot, einzelne Achsen); eine mit Drehachsen,
  gierender Brücke, Gegengewicht oder Umlenkrollen, die zwei Achsen koppeln (der CoreXY), wird abgelehnt.
- Ein Roboterprogramm braucht ein Werkzeug, das in x, y, z fährt. Aufträge mit Bandverfolgung, Kurvenscheiben, Splines, Pressen oder
  Warten auf Signale werden abgelehnt.
- Am 27. Dezember 2026 haben wir jede Datei der mitgelieferten Maschinen geöffnet: MJCF und URDF in MuJoCo 4.2, das URDF auch in yourdfpy,
  3MF in lib3mf im strengen Modus, die Arbeitsmappen in openpyxl, alles ohne Warnung. In Excel, ROS 2, einem Slicer, einer KUKA-, ABB- oder
  CNC-Steuerung haben wir die Dateien nicht geöffnet.

### Die Maschine als Verwaltungsschale

`sim-cli aas t-gantry --config meine.toml --shell shell.toml --out maschine.aasx --lang de` schreibt ein Paket, das andere Programme der
Industrie 4.0 lesen (AASX Package Explorer, BaSyx): Typenschild, technische Daten, Stückliste und Simulationsmodell mit FMU, jeweils nach
der Teilmodell-Vorlage der IDTA (02006 4.0, 02003 2.0, 02011 1.1, 02005 1.1). [`examples/shell.toml`](../../examples/shell.toml) zeigt, was von
Ihnen kommt: eine eigene Adresse, mit der jede Kennung beginnt, wer die Maschine wo baut, Name und Nummern des Produkts und die Version des
Modells. Nichts wird erfunden: Was fehlt, wird mit seinem Schlüssel abgelehnt oder bleibt weg. Die Stückliste hat, was `[parts]` nennt, und
fehlt, wo die Konfiguration nichts nennt. Mit `serial_number` gilt die Schale einer einzelnen Maschine, ohne einem Typ. Die Werte sind die der
Simulation, und die Schale sagt das. `tools/aas/check_shell.py` prüft ein Paket mit dem Testwerkzeug der IDTA und gegen die Vorlagen.
Nicht abgedeckt: das Signieren des Pakets und ältere Fassungen der Vorlagen.

### Eine Maschine aus einer CAD-Datei

Der Reiter **Aus CAD** der App macht aus einer STEP-Datei eine Maschine, also der umgekehrte Weg zum Export oben:

1. Datei einlesen. Die 3D-Ansicht zeigt ihre Körper statt der Maschine; angeben, welche Achse der Datei nach oben zeigt.
2. Eine runde Fläche (Bohrung, Welle, Lagersitz) anklicken und zum Drehgelenk machen, oder eine ebene zum Schubgelenk, vom Gestell nach
   außen. Grenzen setzen; der Schieber daneben bewegt, was das Gelenk trägt, eine falsche Achse fällt also sofort auf.
3. Jeden Körper dem Gestell oder einem Gelenk zuordnen und das Material wählen. Masse, Schwerpunkt und Trägheit folgen aus Volumen und
   Dichte. Ein Motor oder Kaufteil ist innen nicht voll: dort **Masse** wählen und das Gewicht eingeben.
4. Eine Fläche für den Werkzeugpunkt anklicken, dann **Maschine erzeugen**: eine Maschinendatei mit einem Netz je Glied daneben, gleich geöffnet.

**Auswahl speichern** hält Gelenke, Körper und Massen als kleine TOML-Datei fest, für eine geänderte CAD-Datei. `sim-cli from-cad roboter.step` listet die
Körper, `--faces` die wählbaren Achsen, und `--plan auswahl.toml --out roboter.toml` schreibt die Maschine ohne die App; in Python sind es
`cad_solids` und `from_cad`.

Gut zu wissen: nur serielle Ketten (Arme, Portale), keine Deltas oder andere geschlossene Ketten. Motoren, Getriebe und Reglerwerte der neuen
Maschine sind Platzhalter, bis Sie sie wählen, und sie trägt keine Nutzlast, bis Sie eine eintragen (`arm.payload_kg`). Die Netze werden nur gezeichnet: Kollisionsprüfungen rechnen weiter mit den Gliedern als Linien. Ein Körper mit Lücken in der Oberfläche
ist markiert und braucht eine eingegebene Masse. Gelesen wurden Dateien aus OpenCascade und von Hand gemachte; ein Export aus SolidWorks, NX oder
Inventor wurde noch nicht probiert. Was nicht lesbar war, wird aufgelistet. Die Einheit ist die der Datei, auch Zoll; eine Datei ohne
Längeneinheit wird als mm gelesen, und App, Kommandozeile und Python (als Warnung) sagen das: vor dem Weitermachen ein Maß nachprüfen.

### Warum dauert der Zyklus so lange?

`sim-cli why <maschine>` teilt die Zykluszeit nach Ursachen auf: eine Achse an ihrer Geschwindigkeits-, Beschleunigungs- oder
Ruckgrenze, ein Motor an seinem Moment, Verweilzeiten, Greifer, Warten auf Sensor oder Teil, Ausschwingen. Dann probiert es
einzelne Änderungen, jede in einem eigenen Lauf, und sagt, was sie an Zeit, Energie und Reserve bringt: eine Grenze 20 % höher,
ein Maß 10 % größer oder kleiner, ein Zehntel weniger Verweilzeit, der nächste Motor, ein Schalter wie die Reibungsvorsteuerung.
Fällt eine Prüfung, kommen zuerst die Änderungen, mit denen sie besteht oder näher herankommt. Zwei Änderungen zusammen addieren
sich nicht; dafür gibt es `optimise` und `design`. In der App hat jede einen Knopf **Übernehmen**, den Rückgängig wieder
zurücknimmt. Der Auslegungsbericht hat die Antwort vor den Prüfurteilen.

### Beste Reihenfolge und beste Lage

`sim-cli order <maschine>` bringt die Aufträge eines Zyklus in die Reihenfolge mit den kürzesten Wegen dazwischen: bis zwölf
Aufträge bewiesen, darüber durch Tauschen. `sim-cli place <maschine> --goal cycle|energy|reserve` verschiebt und dreht die ganze
Aufgabe im Arbeitsraum und simuliert die besten Lagen; die Tabelle hat jede probierte Lage, für eine Karte. `--write DATEI`
schreibt die Konfiguration mit dem Gefundenen.

## Sehen, wie weit die Numerik daneben liegen kann

```text
sim-cli numerics delta-d3
sim-cli verdicts delta-d3 --numerics
```

`numerics` fährt den Zyklus noch einmal mit der halben und der viertel Schrittweite der Integration und gibt für jede Größe (Spitzen- und Effektivmoment, Ströme, Temperaturen, der Fehler am Werkzeug, ...) und jede Prüfung an, wie weit der Wert daneben liegen kann: `error` in der Einheit des Werts, den Teil davon, der vom Ablesen nur an jedem Schritt kommt (`sampling_error`), und die Ordnung `order`, mit der er zulief (4 ist die des Verfahrens; leer, wo Kontakte oder Haftgleiten ihn nicht gleichmäßig zulaufen lassen). `verdicts --numerics` ergänzt seine Tabelle um `numerical_error` und `numerical_order`. Eine Prüfung, die um weniger als ihren Fehler besteht, ist `undecided` (unentschieden) und führt zu Code 1. `report --numerics` nimmt die Tabelle in den Bericht auf; in der App „numerischer Fehler“ neben „Zyklus prüfen“ ankreuzen, auf der [Seite im Browser](web.md) neben „Auslegung prüfen“. Ohne das sagt jede von ihnen, dass der numerische Fehler nicht geprüft wurde. [Wie er berechnet wird](modellreferenz.md#wie-weit-die-numerik-eine-größe-verfälscht-haben-kann).

## Einfluss unsicherer Parameter erkennen und mit Fehlerbändern beurteilen

Eine Konfiguration gibt jedem unsicheren Wert eine untere und eine obere Grenze. Sie stehen in `[bounds]`, einer Tabelle, die die Konfiguration spiegelt:

```toml
[bounds]
belt.pretension_n = [350.0, 550.0]
friction_x.coulomb_n = [12.0, 26.0]
```

Ein Bauteil, das `[parts]` oder `--motor`, `--supply`, `--drive`, ... benennt, bringt seine eigenen Werte mit, und die Grenzen dieser Werte folgen ihm: Sie werden mit dem Verhältnis des Bauteilwerts zum eigenen Wert der Konfiguration skaliert, so behält ein Band seine Breite im Verhältnis zum Wert. Die Grenzen der Bremsschwelle der EXCT-30, 750 bis 790 V um 770 V am Zwischenkreis von 540 V, gehen für einen Motor und Antrieb an 230 V mit der Schwelle mit, die dem Zwischenkreis von 325 V folgt.

**Empfindlichkeit.** Der Zyklus wird mit jedem Parameter an seinem unteren und an seinem oberen Wert gefahren, immer einer allein. Die Zeilen sind danach sortiert, wie stark sich die Ergebnisse ändern. `ratings.bearing_reliability_percent` bleibt außen vor: Es ist eine Wahl, wie beurteilt wird, und 20 % nach beiden Seiten verlassen seinen Bereich von 90 bis 99,95 %:

```text
$ sim-cli sensitivity t-gantry --config crates/machine-t-gantry/exct-30.toml --group mass --group friction_x --group belt
parameter,value,low,high,peak_torque_low,peak_torque_high,rms_torque_low,rms_torque_high,cycle_time_low,cycle_time_high,belt_tension_min_low_n,belt_tension_min_high_n
friction_x.viscous_n_s_m,20.0,10.0,40.0,-0.0416,+0.0833,-0.0157,+0.0429,+0.0000,+0.0000,262.96,239.35
mass.z_axis_kg,4.7,3.7600000000000002,5.64,-0.0622,+0.0628,-0.0643,+0.0657,+0.0000,+0.0000,266.02,244.18
mass.carriage_kg,7.3,5.84,8.76,-0.0570,+0.0577,-0.0463,+0.0478,+0.0000,+0.0000,269.11,240.75
mass.payload_kg,3.0,2.4000000000000004,3.5999999999999996,-0.0335,+0.0338,-0.0264,+0.0268,+0.0000,+0.0000,262.30,247.83
friction_x.coulomb_n,20.0,12.0,26.0,-0.0200,+0.0153,-0.0086,+0.0073,+0.0000,+0.0000,260.49,251.06
...
belt.pretension_n,450.0,350.0,550.0,+0.0001,+0.0001,+0.0000,-0.0000,+0.0000,+0.0000,155.09,355.09
belt.damping_n_s_m,100.0,50.0,200.0,+0.0001,-0.0001,-0.0001,+0.0000,+0.0000,+0.0000,255.11,255.03
```

| Spalte | Bedeutung |
| --- | --- |
| `parameter`, `value` | Pfad in der Konfiguration und sein Wert dort |
| `low`, `high` | Unterer und oberer Wert, mit denen der Zyklus gefahren wurde: die Grenzen der Konfiguration oder, wo es keine gibt, der Wert mal (1 − delta) und (1 + delta) |
| `peak_torque_low`, `_high` | Relative Änderung des Spitzenmoments (ein Anteil: `+0.0833` sind +8,33 %), und zwar des Motors, bei dem es sich am stärksten ändert |
| `rms_torque_low`, `_high` | Dasselbe für das Effektivmoment |
| `cycle_time_low`, `_high` | Relative Änderung der Zykluszeit |
| `belt_tension_min_low_n`, `_high_n` | Kleinste Riemenkraft in N beim unteren und beim oberen Wert. Ein absoluter Wert, keine Änderung |

| Option | Wirkung |
| --- | --- |
| `--group TABLE` | Nur diese Tabelle der Konfiguration variieren. Mehrfach möglich. Ohne die Option wird jede Tabelle variiert außer `sim`, `effects`, `drive`, `profile`, `start`, `axis` und `temperature` |
| `--delta FRACTION` | Breite für Werte ohne Grenzen. Standard 0,2 |

Die Massen im Beispiel haben in der Konfiguration keine Grenzen und wurden deshalb um 20 % variiert. Ein Parameter, dessen geänderten Wert die Maschine ablehnt, fehlt in der Tabelle. Die Vorspannung ändert die Momente kaum und steht deshalb weit unten, sie bestimmt aber die kleinste Riemenkraft: 155 N an ihrer unteren Grenze. Ein Parameter, den nur ein abgeschalteter Effekt nutzt, würde nichts ändern und fehlt deshalb ebenfalls.

**Fehlerbänder zu den Prüfungen.**

```text
$ sim-cli verdicts t-gantry --config crates/machine-t-gantry/exct-30.toml --bands
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result,low,high,worst_case,limit_low,limit_high,unit,source,note
motor-peak,a,0.3057,1.000,ok,0.2950,0.3275,ok,1.000,1.000,1,derived,
motor-thermal,a,9.335,100.0,ok,9.172,9.787,ok,100.0,100.0,K,catalogue,
motor-s1,a,1.526,5.836,ok,1.502,1.591,ok,5.836,5.836,N m,catalogue,
motor-speed,a,157.0,628.3,ok,157.0,157.0,ok,628.3,628.3,rad/s,catalogue,
drive-current,a,1.203,5.000,ok,1.183,1.256,ok,5.000,5.000,A,catalogue,
drive-peak-current,a,3.002,19.00,ok,2.896,3.217,ok,19.00,19.00,A,catalogue,
pulley-torque,a,3.179,12.50,ok,3.046,3.446,ok,12.50,12.50,N m,catalogue,
gearbox-radial-load,a,984.7,2000,ok,784.7,1185,ok,1500,3000,N,estimate,
pulley-bearing-life,a,326114,20000,ok,73226,1196053,ok,20000,20000,h,estimate,
...
belt-tooth-load,a,0.3591,1.000,ok,0.2992,0.5130,ok,1.000,1.000,1,chosen,
dc-link-energy,a,26.18,41.88,ok,20.02,30.45,ok,20.94,83.76,J,estimate,
dc-link-overvoltage,a,692.8,820.0,ok,621.1,770.0,ok,820.0,820.0,V,catalogue,
...
settling,,0.00004027,0.0001000,ok,0.00003574,0.00004392,ok,0.0001000,0.0001000,m,fixed,
...
belt-tension,,555.8,2140,ok,455.8,655.8,ok,1434,3210,N,estimate,
belt-least-tension,,255.1,0,ok,155.1,355.1,ok,0,0,N,chosen,
...
guide-load,,185.4,2000,ok,177.6,279.7,ok,1000,4000,N,estimate,
guide-life,,3656884,20000,ok,457110,29255070,ok,20000,20000,h,estimate,life-above-1e6-h
thermal-warm-start,,0.00007058,0.1000,ok,0.00004013,0.0001242,ok,0.1000,0.1000,K,fixed,
...
braking-resistor-continuous,a,,,,2.556,2.556,ok,100.0,100.0,W,catalogue,only-at-bounds
braking-resistor-peak,a,,,,108.9,108.9,ok,5700,5700,W,catalogue,only-at-bounds
```

`low` und `high` sind der kleinste und der größte Wert, den die Prüfung über alle Läufe angenommen hat: die Konfiguration, wie sie ist, und jeder Parameter mit Grenzen an seiner unteren und an seiner oberen Grenze. `worst_case` ist nur dann `ok`, wenn die Prüfung in jedem Lauf bestanden wurde. Hier besteht jede Prüfung in jedem Lauf: Mit der Vorspannung an ihrer unteren Grenze von 350 N behält das schlaffste Trum 155 N Riemenkraft, das Werkzeug steht beim Verweilen höchstens 0,044 mm neben seinem Ziel, und der Riemen zieht mit höchstens 1202 N an einer Scheibenwelle. Die Lager der Scheibenwellen halten 324600 h wie geschrieben und mindestens 72900 h, bei 20000 h gefordert (die von Motor B, die kürzeren). Ihre Tragzahl und die Schmierwerte hinter a_ISO sind Schätzungen (Festo veröffentlicht keine; siehe die Kommentare in der Konfiguration). Dieser Lauf hat 133 Zyklen simuliert (66 Werte mit Grenzen, 2 · 66 + 1, wie die Fehlerbänder des Optimierers unten sie zählen), auf allen Prozessorkernen.

`limit_low` und `limit_high` sind die kleinste und die größte Grenze über die Läufe: Eine Grenze mit eigenen Grenzen
(der Platz im Zwischenkreis, eine Nenngröße mit `[bounds]`) wandert mit, und ein ungünstigster Fall kann allein an der
Grenze scheitern (`mover-guide-load` der Mover-Strecke). Eine Zeile, die wie geschrieben besteht, an einer Grenze aber
scheitert, hat die Notiz `fails-within-bounds` (Bericht und App sagen "ok, fällt innerhalb der Grenzen durch", und die
Zusammenfassung der App wird gelb). Eine Zeile, die erst ein Lauf an einer Grenze hervorgebracht hat (beim Kran
`thermal-cycle-repeat`, wo der Warmstart einer Grenze nicht konvergierte; ein Bremswiderstand, den erst eine Grenze
braucht), hat leere Spalten `value`, `limit` und `result`, die die der Konfiguration, wie sie ist, sind, und die Notiz
`only-at-bounds`.

Ein früherer Stand dieser Konfiguration fiel hier durch: Mit 300 N Vorspannung wurde ein auf 200 N eingestellter Riemen schlaff, und am weichen Ende der Grenzen für das Gestell stand das Werkzeug beim Verweilen 0,16 mm neben seinem Ziel, bei einer Toleranz von 0,1 mm (die Werkzeugposition enthält das Schwanken des Gestells). Die Vorspannung wurde auf 450 N erhöht, der Ruckgrenzwert in X von 500 auf 150 m/s³ gesenkt, und Input Shaping und das Überschleifen wurden eingeschaltet; später kam für die ungünstigste Ecke (unten) ein zweiter Shaper bei 17,5 Hz hinzu. Der Zyklus dauert jetzt 2,048 s, vorher 2,136 s. Die Werkzeugposition enthält auch den Durchhang des X-Balkens: Mit einer auf 8,4e4 N m² geschätzten Steifigkeit und der Hälfte davon an der unteren Grenze stand das Werkzeug 0,109 mm daneben; aus dem Umriss in Festos CAD-Modell und dem Gewicht der Achse berechnet sind es 7,3e5 N m² (mindestens 4,7e5), und `settling` besteht an jeder Grenze (24. Dezember 2026).

**Alle Werte mit Grenzen zugleich.** Mit `--samples N` (Stichproben) wird der Zyklus N-mal gefahren, jedes Mal mit allen Werten mit Grenzen zwischen ihren Grenzen:

```text
$ sim-cli verdicts t-gantry --config crates/machine-t-gantry/exct-30.toml --bands --samples 200
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result,low,high,worst_case,pass_share,limit_low,limit_high,unit,source,note
motor-peak,a,0.3057,1.000,ok,0.2885,0.3542,ok,1.000,1.000,1.000,1,derived,
motor-thermal,a,9.335,100.0,ok,9.023,10.25,ok,1.000,100.0,100.0,K,catalogue,
motor-s1,a,1.526,5.836,ok,1.483,1.660,ok,1.000,5.836,5.836,N m,catalogue,
motor-speed,a,157.0,628.3,ok,156.9,157.0,ok,1.000,628.3,628.3,rad/s,catalogue,
drive-current,a,1.203,5.000,ok,1.165,1.309,ok,1.000,5.000,5.000,A,catalogue,
drive-peak-current,a,3.002,19.00,ok,2.832,3.480,ok,1.000,19.00,19.00,A,catalogue,
pulley-torque,a,3.179,12.50,ok,2.957,3.746,ok,1.000,12.50,12.50,N m,catalogue,
gearbox-radial-load,a,984.7,2000,ok,785.4,1191,ok,1.000,1502,2996,N,estimate,
pulley-bearing-life,a,326114,20000,ok,25340,4032567,ok,1.000,20000,20000,h,estimate,
...
belt-tooth-load,a,0.3591,1.000,ok,0.2902,0.5542,ok,1.000,1.000,1.000,1,chosen,
dc-link-energy,a,26.18,41.88,ok,16.12,32.92,ok,1.000,19.68,88.68,J,estimate,
dc-link-overvoltage,a,692.8,820.0,ok,604.6,786.9,ok,1.000,820.0,820.0,V,catalogue,
...
settling,,0.00004027,0.0001000,ok,0.00002822,0.00004610,ok,1.000,0.0001000,0.0001000,m,fixed,
...
belt-tension,,555.8,2140,ok,454.6,659.0,ok,1.000,1438,3207,N,estimate,
belt-least-tension,,255.1,0,ok,139.9,356.9,ok,1.000,0,0,N,chosen,
...
guide-load,,185.4,2000,ok,171.4,320.7,ok,1.000,1005,3993,N,estimate,
guide-life,,3656884,20000,ok,213655,24862067,ok,1.000,20000,20000,h,estimate,life-above-1e6-h
thermal-warm-start,,0.00007058,0.1000,ok,0.00002548,0.0002381,ok,1.000,0.1000,0.1000,K,fixed,
braking-resistor-continuous,a,,,,0.05652,5.398,ok,1.000,100.0,100.0,W,catalogue,only-at-bounds
braking-resistor-peak,a,,,,9.056,220.7,ok,1.000,5700,5700,W,catalogue,only-at-bounds
...
```

Die Werte werden als lateinischer Hyperwürfel gezogen: Der Bereich jedes Werts wird in N gleiche Teile geschnitten, jeder Teil kommt in genau einem Lauf vor, und die Reihenfolge der Teile ist je Wert zufällig. Die Zufallszahlen stammen aus `--seed S` (Standard 1); derselbe Aufruf ergibt also dieselbe Tabelle. `low`, `high` und `worst_case` sind die Hüllkurve dieser Läufe und der Konfiguration, wie sie ist. `pass_share` ist der Anteil der Läufe, die Konfiguration, wie sie ist, eingeschlossen, in denen die Prüfung bestanden wurde. Hier sind die Bänder breiter als mit einem Wert allein (140 N statt 155 N im schlaffsten Trum, 0,046 mm statt 0,044 mm neben dem Ziel beim Verweilen, 1209 N statt 1202 N an einer Scheibenwelle), und jede Prüfung besteht in allen 201 Läufen. Die Lager der Scheibenwellen halten mindestens 25250 h, nahe an den geforderten 20000 h.

`--samples` ohne `--bands`, 0 Stichproben, eine gebrochene Zahl und `--seed` ohne `--samples` werden abgelehnt (Code 2). Die Läufe beider Arten nutzen alle Prozessorkerne.

**Die ungünstigste Ecke.** Mit `--worst` suchen die Fehlerbänder je Prüfung die Kombination der Grenzen, die sie am ungünstigsten macht:

```text
$ sim-cli verdicts t-gantry --config crates/machine-t-gantry/exct-30.toml --bands --worst
Cycles simulated in the search for the worst corners: 3461
check,motor,worst,limit,worst_case,at_high_bound,at_low_bound,unit,source,note
motor-peak,a,0.4114,1.000,ok,beam.bending_stiffness_nm2;beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.damping_n_s_m;belt.mass_kg_m;belt.tooth_force_n;drive.current_noise_a;drive.encoder_noise_counts;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;geometry.span_min_m;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.d_inductance_h;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.lateral_stiffness_n_m,belt.pretension_n;frame.damping_n_s_m;frame.mass_kg;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.preload_n;friction_x.stiction_n;friction_z.preload_n;friction_z.viscous_n_s_m;gearbox.damping_nm_s_rad;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;motor.cogging_order;motor.friction_smoothing_rad_s;motor.resistance_ohm;tool_flex.damping_n_s_m;tool_flex.tilt_stiffness_nm_rad,1,derived,
...
pulley-bearing-life,a,10047,20000,FAIL,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.damping_n_s_m;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.damping_n_s_m;friction_x.bristle_damping_n_s_m;friction_x.coulomb_n;friction_x.preload_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;gearbox.damping_nm_s_rad;geometry.span_min_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.cogging_order;motor.d_inductance_h;motor.friction_coulomb_nm;motor.friction_viscous_nm_s_rad;motor.pole_pairs;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.shaft_max_radial_load_n;tool_flex.tilt_stiffness_nm_rad,beam.bending_stiffness_nm2;belt.mass_kg_m;belt.tooth_force_n;frame.mass_kg;frame.stiffness_n_m;friction_x.bristle_stiffness_n_m;friction_z.bristle_damping_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.preload_n;friction_z.viscous_n_s_m;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;geometry.z_com_drop_m;motor.friction_breakaway_nm;motor.friction_smoothing_rad_s;motor.friction_stribeck_rad_s;motor.inductance_h;motor.resistance_ohm;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m,h,estimate,
...
dc-link-energy,a,44.58,92.43,ok,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.damping_n_s_m;belt.mass_kg_m;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.preload_n;friction_z.bristle_stiffness_n_m;friction_z.stiction_n;friction_z.stribeck_m_s;gearbox.damping_nm_s_rad;gearbox.stiffness_nm_rad;geometry.span_min_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.cogging_order;motor.d_inductance_h;motor.friction_smoothing_rad_s;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.lateral_stiffness_n_m,beam.bending_stiffness_nm2;belt.tooth_force_n;frame.damping_n_s_m;frame.mass_kg;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.coulomb_n;friction_z.preload_n;friction_z.viscous_n_s_m;geometry.guide_spacing_m;geometry.z_com_drop_m;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.resistance_ohm;motor.ripple_fraction;tool_flex.damping_n_s_m;tool_flex.tilt_stiffness_nm_rad,J,estimate,
...
settling,,0.00007343,0.0001000,ok,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.damping_n_s_m;belt.mass_kg_m;belt.tooth_force_n;drive.current_noise_a;drive.encoder_noise_counts;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_z.bristle_stiffness_n_m;friction_z.preload_n;gearbox.damping_nm_s_rad;geometry.span_min_m;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.cogging_order;motor.d_inductance_h;motor.friction_smoothing_rad_s;motor.inductance_h;motor.pole_pairs;motor.resistance_ohm;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n,beam.bending_stiffness_nm2;belt.pretension_n;frame.damping_n_s_m;frame.mass_kg;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.bristle_stiffness_n_m;friction_x.preload_n;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.friction_viscous_nm_s_rad;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,m,fixed,
belt-tension,,685.2,1434,ok,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.mass_kg_m;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.mass_kg;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stiction_n;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.preload_n;friction_z.stiction_n;geometry.span_min_m;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.d_inductance_h;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_viscous_nm_s_rad;motor.pole_pairs;motor.resistance_ohm;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n,beam.bending_stiffness_nm2;belt.damping_n_s_m;belt.tooth_force_n;frame.damping_n_s_m;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.preload_n;friction_x.stribeck_m_s;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.damping_nm_s_rad;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;motor.cogging_order;motor.friction_smoothing_rad_s;motor.friction_stribeck_rad_s;motor.inductance_h;ratings.belt_max_tension_n;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,N,estimate,
belt-least-tension,,92.93,0,ok,beam.bending_stiffness_nm2;beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.mass_kg_m;belt.tooth_force_n;drive.current_noise_a;drive.encoder_noise_counts;frame.mass_kg;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.stiffness_nm_rad;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.d_inductance_h;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,belt.damping_n_s_m;belt.pretension_n;frame.damping_n_s_m;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.bristle_stiffness_n_m;friction_x.preload_n;friction_z.preload_n;gearbox.damping_nm_s_rad;geometry.guide_spacing_m;geometry.span_min_m;motor.cogging_order;motor.friction_breakaway_nm;motor.friction_smoothing_rad_s;motor.resistance_ohm;tool_flex.damping_n_s_m,N,chosen,
guide-load,,380.3,1000,ok,beam.bending_stiffness_nm2;beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.mass_kg;friction_x.coulomb_n;friction_x.stiction_n;friction_x.viscous_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.stiffness_nm_rad;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.d_inductance_h;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,belt.damping_n_s_m;belt.mass_kg_m;belt.tooth_force_n;frame.damping_n_s_m;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.bristle_stiffness_n_m;friction_x.preload_n;friction_x.stribeck_m_s;friction_z.bristle_damping_n_s_m;friction_z.preload_n;gearbox.damping_nm_s_rad;geometry.guide_spacing_m;geometry.span_min_m;motor.cogging_order;motor.friction_smoothing_rad_s;motor.friction_stribeck_rad_s;motor.resistance_ohm;ratings.guide_max_load_n;tool_flex.damping_n_s_m,N,estimate,
guide-life,,104543,20000,ok,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.mass_kg;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.damping_nm_s_rad;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.d_inductance_h;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.friction_viscous_nm_s_rad;motor.pole_pairs;motor.resistance_ohm;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n,beam.bending_stiffness_nm2;belt.damping_n_s_m;belt.mass_kg_m;belt.tooth_force_n;frame.damping_n_s_m;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.preload_n;friction_z.bristle_damping_n_s_m;friction_z.preload_n;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;geometry.span_min_m;motor.cogging_nm;motor.cogging_order;motor.friction_smoothing_rad_s;motor.inductance_h;ratings.guide_dynamic_load_rating_n;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,h,estimate,
thermal-warm-start,,0.007048,0.1000,ok,beam.bending_stiffness_nm2;beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.mass_kg_m;drive.current_noise_a;drive.encoder_noise_counts;frame.damping_n_s_m;frame.mass_kg;friction_x.preload_n;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;gearbox.damping_nm_s_rad;gearbox.stiffness_nm_rad;geometry.span_min_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_order;motor.d_inductance_h;motor.friction_smoothing_rad_s;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.tilt_stiffness_nm_rad,belt.damping_n_s_m;belt.pretension_n;belt.tooth_force_n;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.preload_n;friction_z.viscous_n_s_m;geometry.guide_spacing_m;geometry.z_com_drop_m;motor.cogging_nm;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.resistance_ohm;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m,K,fixed,
```

Sie beginnt mit den Läufen mit einem Wert allein: Jede Prüfung bekommt die Ecke, an der jeder Wert mit Grenzen an der Grenze steht, die diese Prüfung allein ungünstiger machte. Dann wird bis zu dreimal jeder Wert, der die Prüfung bewegt hat, einzeln an seine andere Grenze gesetzt, und was sie ungünstiger macht, bleibt (alle solchen Wechsel zusammen oder der beste allein, je nachdem, was ungünstiger ist). Die letzten zwei Spalten nennen die Werte an ihrer oberen und an ihrer unteren Grenze, getrennt durch `;`. „Ungünstiger“ wird nach dem Abstand zur Grenze beurteilt, weil manche Grenzwerte selbst Grenzen haben: in dieser Konfiguration Kapazität und Schaltschwelle des Zwischenkreises; die Spalte `limit` zeigt daher den Grenzwert an dieser Ecke. `dc-link-energy` wird stattdessen nach der Energie beurteilt: Die Prüfung fällt nur durch, wo der Bremswiderstand gebraucht wird und keinen Grenzwert hat, und mit Widerstand füllt sich der Zwischenkreis an jeder Ecke mit kräftigem Bremsen bis zu seinem Platz, sodass ihr Abstand nichts aussagt (der Zwischenkreis von Motor B ist an einer Grenze der Bänder oben mit 41,88 J voll, und die Prüfung besteht; an der Ecke in der Tabelle nimmt der von Motor A 44,58 J von 92,43 J Platz auf, Kapazität und Schaltschwelle an ihrer oberen Grenze, gegen 26,18 J, wie konfiguriert). Die Läufe mit einem Wert allein und die Konfiguration, wie sie ist, zählen ebenfalls, sodass das Ungünstigste nie günstiger ist als die Bänder; ist einer von ihnen der ungünstigste, stehen die Werte, die er lässt, wie sie konfiguriert sind, in keiner der beiden Spalten. Die Suche brauchte hier 3461 Zyklen.

An der EXCT-30 fand sie, was keine der beiden anderen Arten fand: Mit dem 25-Hz-Shaper allein und allen Werten zugleich an ihrer ungünstigsten Grenze stand das Werkzeug beim Verweilen 0,115 mm neben seinem Ziel, bei 0,1 mm zulässig (0,044 mm mit einem Wert allein, 0,046 mm in 200 Stichproben, beide mit dem zweiten Shaper unten). Ein zweiter Shaper bei 17,5 Hz, der Spitze im Frequenzgang des Werkzeugs, bringt es auf 0,073 mm (der Kommentar zu `profile.shaper2_frequency_hz` in der Datei nennt, was sonst versucht wurde). Der Riemen behält im schlaffsten Trum 93 N, und die Wellen tragen 1231 N von 1500 N an der unteren Grenze ihres Grenzwerts. Die Lager der Scheibenwellen fallen an ihrer ungünstigsten Ecke durch, mit allen Werten zugleich gegen sie: 9964 h von 20000 h (die von Motor B). Ihre Tragzahl und Schmierwerte sind Schätzungen; nach diesen Lagern ist also bei Festo zu fragen, das heißt nicht, dass die Achse verschleißt.

`--worst` ohne `--bands` oder mit `--samples` oder `--seed` wird abgelehnt (Code 2). Die App hat es als „ungünstigste Ecke“ neben den Fehlerbändern.

**Globale Empfindlichkeit: welche unsicheren Werte zuerst messen.** Die Empfindlichkeit oben bewegt einen Wert nach dem anderen; `--method` bewegt alle Werte aus `[bounds]` zugleich und ordnet sie je Ergebnis, sodass auch ein Wert auffällt, der nur zusammen mit einem anderen wirkt.

```text
$ sim-cli sensitivity t-gantry --method morris --samples 10
Cycles simulated for the global sensitivity: 610
Measure these first: motor-peak:a: mass.z_axis_kg, gearbox.no_load_torque_nm, mass.carriage_kg
...
result,rank,parameter,mu_star,mu,sigma
motor-peak:a,1,mass.z_axis_kg,0.04542,-0.04542,0.002270
motor-peak:a,2,gearbox.no_load_torque_nm,0.02059,-0.02059,0.001023
motor-peak:a,3,mass.carriage_kg,0.01491,-0.01491,0.001795
...
```

`--method morris` ist das Screening nach Morris mit Elementareffekten: Von einem zufälligen Anfang auf einem Raster von vier Stufen je Wert (0, 1/3, 2/3 und 1 seines Bereichs) wird jeder Wert einmal um 2/3 seines Bereichs verstellt, in zufälliger Reihenfolge; `--samples` solche Trajektorien (Voreinstellung 10) kosten `samples` × (k + 1) Zyklen bei k Werten mit Grenzen. `--method sobol` gibt die Sobol-Indizes (Stichproben nach Saltelli, Schätzer nach Jansen) für die Varianz eines Ergebnisses: `--samples` N Grundzeilen (Voreinstellung 64), N × (k + 2) Zyklen. Beide nutzen alle Prozessorkerne und `--seed S` (Voreinstellung 1): Derselbe Aufruf gibt dieselbe Tabelle.

| Spalte | Bedeutung |
| --- | --- |
| `result` | Was geordnet wird: die Reserve einer Prüfung, `check` oder `check:motor` (ihr Abstand zur Grenze in der Einheit der Prüfung, wie `verdicts` Wert und Grenze zeigt: Grenze − Wert, oder Wert − Grenze bei den Prüfungen, die über ihrer Grenze bleiben müssen; negativ, wo sie nicht besteht), oder eine Kennzahl des Zyklus: `peak-torque:motor`, `rms-torque:motor` (N m), `winding-rise:motor` (K), `path-error-peak`, `path-error-rms`, `dwell-error-peak` (m; der Fehler beim Verweilen ist das Einschwingen) |
| `rank` | 1 ist der Wert, der für dieses Ergebnis zuerst zu messen ist |
| `mu_star` (Morris) | Mittel der Beträge der Effekte: wie stark sich das Ergebnis ändert, wenn der Wert seinen ganzen Bereich durchläuft, in der Einheit des Ergebnisses. Danach wird geordnet |
| `mu` (Morris) | Mittel der Effekte mit Vorzeichen. Nahe 0 bei großem `mu_star`: Der Effekt wechselt im Bereich das Vorzeichen |
| `sigma` (Morris) | Streuung der Effekte: groß gegen `mu_star`, wo der Effekt von den anderen Werten abhängt (Wechselwirkung) oder gekrümmt ist |
| `first`, `first_low`, `first_high` (Sobol) | Anteil an der Varianz des Ergebnisses, den der Wert allein erklärt, mit seinem 95-%-Intervall nach Bootstrap (200 neu gezogene Stichproben der Zeilen) |
| `total`, `total_low`, `total_high` (Sobol) | Anteil mit allen seinen Wechselwirkungen; danach wird geordnet. Ein Wert mit total 0 spielt keine Rolle, was die anderen auch tun |

| Option | Wirkung |
| --- | --- |
| `--method morris\|sobol` | Global statt ein Wert nach dem anderen. Zusammen mit `--delta` abgelehnt |
| `--samples N` | Morris-Trajektorien (10) oder Sobol-Grundzeilen (64) |
| `--seed S` | Eine andere Reihe von Zufallszahlen (1) |
| `--result NAME` | Nur die Zeilen dieses Ergebnisses. Mehrfach möglich; ein unbekannter Name wird abgelehnt (nach den Läufen, die die Ergebnisse benennen) |
| `--group TABELLE` | Nur die Grenzen dieser Tabelle der Konfiguration. Mehrfach möglich |

Am T-Portal in der Standardkonfiguration (60 Werte mit Grenzen, die auf den Zyklus wirken, 610 Zyklen) ist die Rangfolge die, die die Physik sagt:

| Ergebnis | 1. | 2. | 3. |
| --- | --- | --- | --- |
| `motor-thermal:a` (K Reserve) | `gearbox.no_load_torque_nm` 2,0 | `mass.z_axis_kg` 1,1 | `motor.friction_coulomb_nm` 1,0 |
| `motor-peak:a` | `mass.z_axis_kg` 0,045 | `gearbox.no_load_torque_nm` 0,021 | `mass.carriage_kg` 0,015 |
| `settling` (m Reserve) | `mass.z_axis_kg` 3,3e-5 | `belt.stiffness_ea_n` 2,0e-5 | `mass.carriage_kg` 5,5e-6 |
| `path-error-peak` (m) | `frame.stiffness_n_m` 6,5e-5 | `mass.carriage_kg` 4,9e-5 | `mass.z_axis_kg` 3,9e-5 |
| `belt-least-tension` (N Spannung) | `mass.z_axis_kg` 33 | `mass.carriage_kg` 16 | `friction_x.coulomb_n` 8,0 |
| `pulley-bearing-life:a` (h) | `ratings.bearing_lubricant_viscosity_mm2_s` | `ratings.pulley_bearing_fatigue_limit_n` | `ratings.bearing_contamination_factor` |

Die Masse der Z-Achse (nach ihren Grenzen 3,35 bis 7,5 kg) führt beim Spitzenmoment, beim Einschwingen und beim schlaffsten Abschnitt des Riemens, also ist sie zuerst zu wiegen. Bei der Wärme führt das Leerlaufmoment des Getriebes, die Reibung des Motors ist dort die dritte: Danach ist die Reibung des Antriebsstrangs zu messen (eine Fahrt mit konstanter Geschwindigkeit je Achse, siehe „Eine Antriebsaufzeichnung nachfahren und Parameter anpassen“). Die Reserve der Bremse hängt allein an der Masse der Z-Achse (`brake-reserve:a`, μ* 0,081 N m, σ 0): Ein Wert, der allein und geradlinig wirkt, hat σ nahe 0. Die Steifigkeit des Rahmens hat beim Einschwingen ein σ (2,5e-6 m) vom 1,6-Fachen ihres μ*: Wie weit sie die Stelle verschiebt, an der das Werkzeug zur Ruhe kommt, hängt von den anderen Werten ab.

Am D3 (44 Werte, 450 Zyklen) führen die Massen jedes Moment- und Wärmeergebnis an (bei `rms-torque:1` `mass.platform_kg`, `mass.forearm_pair_kg`, `mass.elbow_kg`, dann `geometry.upper_arm_m`; μ* 0,39, 0,24, 0,13, 0,11 N m), und das Spiel der Getriebe führt die Genauigkeit des Werkzeugs an: `gearbox.backlash_rad` führt `path-error-peak` und `settling`, bei der Bahn gefolgt von `gearbox.stiffness_nm_rad` und `mass.platform_kg`, beim Verweilen von `gearbox.lost_motion_band_rad`. Also: Plattform und Unterarme wiegen und die Lose der Getriebe messen.

Sobol nur über die Massen des D3, für das Effektivmoment seines ersten Motors:

```text
$ sim-cli sensitivity delta-d3 --method sobol --samples 32 --group mass --result rms-torque:1
Cycles simulated for the global sensitivity: 320
Measure these first: rms-torque:1: mass.platform_kg, mass.forearm_pair_kg, mass.elbow_kg
result,rank,parameter,first,first_low,first_high,total,total_low,total_high
rms-torque:1,1,mass.platform_kg,0.765,0.591,0.844,0.820,0.561,1.168
rms-torque:1,2,mass.forearm_pair_kg,0.125,-0.229,0.401,0.237,0.145,0.419
...
```

32 Zeilen sind wenig: Die Indizes erster Ordnung der kleineren Werte liegen bei etwa −0,2 (unter 0, was der Schätzer zulässt), und ihre Intervalle sind breit. Zuerst mit Morris sichten, dann Sobol mit `--group` über die wenigen führenden Werte rechnen und `--samples` erhöhen, bis die Intervalle für eine Entscheidung eng genug sind. Python: `ks.global_sensitivity(cfg, method="morris", samples=10, groups=None, results=None)` gibt dieselben Spalten zurück.

Grenzen bei dieser Aufgabe:

- **`--bands` allein ändert immer nur einen Wert.** Liegen zwei Werte gleichzeitig daneben, kann ein Ergebnis sein Band verlassen. `--samples` zeigt das.
- **Stichproben finden die ungünstigste Ecke nicht.** Eine Stichprobe liegt nie genau auf einer Grenze (das tut `--bands` allein), und einige Dutzend Läufe finden die ungünstigste Kombination vieler Werte nicht. `--worst` sucht sie, aber als Suche, nicht als Beweis: Ein ungünstigster Fall, den keine Kette einzelner Wechsel von der Ecke der Vorzeichen aus erreicht, oder einer zwischen den Grenzen (eine Steifigkeit, die eine Resonanz auf den Zyklus legt), kann verfehlt werden. Lassen Sie alle drei laufen.
- Die Grenzen sind selbst Schätzungen. Ein Wert ohne Grenzen gilt als bekannt: am Standard-T-Portal etwa die Nutzlast, die Vorspannung des Riemens und das Spiel des Getriebes.
- Wo eine Grenze einen Grenzwert der Bauteile ändert (die Konfiguration der EXCT-30 gibt ihren Zwischenkreis-Grenzwerten Grenzen), zeigt die Spalte `limit` weiterhin den Nennwert.
- Eine Grenze für einen Schlüssel, den die Konfiguration nicht hat, wird abgelehnt. Ebenso ein Paar, dessen unterer Wert über dem oberen liegt.

### Mit allem, was die echte Maschine tut

Viele Effekte sind in den mitgelieferten Konfigurationen aus, damit ein erster Lauf schnell und einfach ist: warme Magnete, Rauschen der
Geber, die Verzögerung des Busses, ein nachgiebiger Unterbau, eine Bremse, die Zeit braucht. `sim-cli full-physics MASCHINE` schaltet jeden
ein, für den die Konfiguration Werte hat, und zeigt den Zyklus vorher und nachher:

- eine Zeile je Prüfung und Hauptzahl, `before` und `value`; `note` sagt, welche Prüfung jetzt durchfällt (`full-fails-now`) oder besteht;
- danach eine Zeile je Effekt (`full_effect_share`), der stärkste zuerst (am T-Portal etwa der Jitter der Sollwerte auf dem
  Feldbus, dann die Wirkung der Wärme auf Reibung und Riemen; die Resonanz seines Riementrums ist eine Prüfung, die dann durchfällt): wie viel einer Grenze er allein verbraucht und welche Prüfung er am
  meisten verschiebt. Die Anteile ergeben zusammen nicht die ganze Änderung, denn die Effekte wirken aufeinander;
- auf der Fehlerausgabe, was sich nicht einschalten ließ und warum (ein anderer Effekt schließt es aus, ein Wert fehlt, die Maschine lehnt es
  ab), und welche Effekte auf Schätzungen beruhen. Lies das, bevor du einem gekippten Urteil glaubst.

Was eine Entscheidung ist und keine Physik, bleibt, wie es in der Konfiguration steht: Input Shaping, Eckenverschleifen, Kerbfilter,
lastseitiger Geber, rückspeisende Versorgung, Antriebsüberwachung, Kollisionsprüfung. `sim-cli report MASCHINE --full-physics` nimmt die Tabelle in
den Bericht auf. In der App: Reiter Inbetriebnahme; in Python und über MCP `full_physics`.

## Einen Zyklus verkürzen

```text
$ sim-cli optimise t-gantry --config crates/machine-t-gantry/exct-30.toml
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

Der Optimierer probiert das Überschleifen und höhere Grenzwerte für Geschwindigkeit, Beschleunigung und Ruck (alle Achsen gemeinsam, in Schritten von ×1,5 und ×1,2). Eine Änderung bleibt, wenn der Zyklus kürzer wird und weiterhin jede Prüfung besteht. Dazu gehört `settling`: Eine schnellere Bewegung, nach der das Werkzeug an der Greifposition noch schwingt, zählt nicht. Input Shaping allein macht keinen Zyklus kürzer, weil jeder Halt eine Periode des Shapers wartet. Es wird deshalb dort probiert, wo es helfen kann: Eine schnellere Einstellung, die nur an `settling` scheitert, wird mit dem Shaper noch einmal gefahren (und mit `effects.shaper_follows_pose`, wo die Maschine eine Resonanz meldet) und übernommen, wenn sie dann besteht und kürzer ist; eine, die mit dem Shaper noch allein an `settling` scheitert, wird mit einem zweiten Shaper noch einmal gefahren (siehe [Regler einstellen und Input Shaping nutzen](#regler-einstellen-und-input-shaping-nutzen)). Ist der Shaper schon eingeschaltet, wird auch das Abschalten probiert. Die ersten Zeilen sind die Zykluszeit und der Abstand vom Ziel beim Verweilen (Lage und Winkel), vorher und nachher. Die übrigen Zeilen nennen, was in der Konfiguration zu ändern ist. Es wird keine Konfigurationsdatei geändert. Die Einstellungen, die ein Schritt der Suche probiert, laufen nebeneinander auf den Prozessorkernen, in Gruppen (die erste allein, da sie oft genommen wird, dann jede Gruppe doppelt so groß, solange sie scheitern, bis zu einer je Kern), und werden dann in ihrer Reihenfolge gezählt, als wären sie nacheinander gelaufen: Die erste schnellere wird genommen, die Läufe nach ihr verworfen. Ergebnis und Zahl der Läufe sind daher bei jeder Zahl von Kernen gleich (mit 16 Threads brauchten die 40 Läufe der Standard-Einzelachse 9 s statt 26 s). Die Schritte selbst folgen aufeinander, jeder von der Einstellung aus, die der Schritt davor genommen hat.

**In den Fehlerbändern.** Das Ergebnis muss jede Prüfung auch in den Fehlerbändern der `[bounds]` der Konfiguration bestehen (ein Wert nach dem anderen, wie `verdicts --bands`), nicht nur mit der Konfiguration, wie sie dasteht. Die Suche selbst bewertet die Konfiguration, wie sie dasteht; danach wird ihre schnellste Einstellung in den Bändern bewertet, und wo sie dort scheitert, werden die Schritte der Suche zurückgegangen, die schnellsten zuerst, bis einer besteht (2n + 1 Zyklen je bewertetem Schritt, n die Zahl der begrenzten Werte). Eine Prüfung, an der schon der Zyklus wie konfiguriert in seinen Bändern scheitert, lässt sich nicht halten und wird deshalb nicht bewertet: Sie steht in `bands_excused`. Die Zeilen `bands_*` nennen, wie schnell die Suche mit der Konfiguration, wie sie dasteht, wurde (`bands_fastest_cycle_s`), woran das in den Bändern scheitert und wie viele Schritte das Ergebnis zurückliegt; die Fehlerausgabe nennt, wie viele Zyklen Suche und Bänder gekostet haben.

In der Konfiguration der EXCT-30 sind das Überschleifen und der Shaper schon eingeschaltet. Der Optimierer erhöht hier deshalb die Grenzwerte und schaltet den Shaper ab (beide Shaper). Mit der Konfiguration, wie sie dasteht, ergibt das 1,39 s, aber mit den Werten an ihren Grenzen wird der Riemen schlaff und das Werkzeug scheitert beim Verweilen an `settling`. Vier Schritte zurück, mit dem Ruck wie konfiguriert, besteht es: 2,05 s auf 1,76 s, das Werkzeug beim Verweilen 0,056 mm neben dem Ziel statt 0,040 mm. Die mitgelieferte Konfiguration besteht in ihren Bändern jede Prüfung, also wird nichts ausgenommen (`bands_excused` ist leer). Die Bänder haben 798 Zyklen gekostet (sechs Einstellungen zu je 133, 66 begrenzte Werte), die Suche 40. Das Standard-T-Portal geht von 6,08 s auf 2,78 s, mit 242 Zyklen für die Bänder: Sein Zyklus wie konfiguriert scheitert in seinen Bändern schon an `pulley-bearing-life` und `settling`, also werden beide ausgenommen, und an etwas anderem scheitert die schnellste Einstellung dort nicht.

`--nominal` bewertet nur die Konfiguration, wie sie dasteht, wie bisher: an der EXCT-30 1,39 s. `--runs N` begrenzt die Zahl der Zyklen der Suche (Standard 40); die Bänder kommen hinzu.

**An der ungünstigsten Ecke.** `--worst` bewertet das Ergebnis an der ungünstigsten Ecke aller Grenzen zugleich (wie `verdicts --bands --worst`) statt in den Bändern, Zeilen `worst_*` statt `bands_*`. Eine Suche nach der ungünstigsten Ecke kostet rund 2000 Zyklen, wo die Bänder 2n + 1 kosten; drei Dinge halten das klein: Die Suche endet nach dem ersten Satz von Läufen, in dem eine Prüfung scheitert, nach der das Ergebnis bewertet wird (ein scheiternder Schritt kostet etwa so viel wie seine Bänder); zuerst wird der schnellste Schritt bewertet, und wo er scheitert, die Schritte vom schnellsten abwärts, bis einer besteht (bis zum 17. November eine Halbierung, die unter einem schnelleren bestehenden Schritt enden konnte); und jede Suche beginnt bei den ungünstigsten Ecken des zuvor bewerteten Schritts. Alle Läufe teilen sich die Prozessoren. Eine Prüfung, an der der Zyklus wie konfiguriert an seiner ungünstigsten Ecke schon scheitert, wird wie in den Bändern nicht bewertet; das herauszufinden kostet eine ganze Suche über den Zyklus wie konfiguriert, wo der schnellste Schritt scheitert. An der EXCT-30 hält kein Schritt der Suche an der ungünstigsten Ecke: Der schnellste, 1,390 s, scheitert dort an `belt-least-tension` und `settling`, ebenso jeder der acht Schritte, der Zyklus wie konfiguriert scheitert dort schon an `pulley-bearing-life` (nicht bewertet), und das Ergebnis ist der Zyklus wie konfiguriert, 2,048 s (`worst_steps_back,,8`): 40 Zyklen Suche und 5855 Zyklen Suche nach der ungünstigsten Ecke (27. Dezember 2026; am 21. November dauerten 5371 davon 18 min auf 4 Threads). Das Standard-T-Portal ging am 26. November 2026 von 6,08 s auf 3,38 s (3,25 s in den Bändern; die 3,244 s der Suche scheiterten an der Ecke an `settling`), vier Schritte zurück: 40 Zyklen Suche und 3769 Zyklen Suche nach der ungünstigsten Ecke, 97 min auf 16 Threads, während andere Aufträge auf der Maschine liefen; die Konfiguration hat sich seither geändert. Das ist für jeden Lauf zu lang, also nicht die Voreinstellung: Lassen Sie es über ein Ergebnis laufen, bevor Sie es bauen. In der App „ungünstigste Ecke“ neben „mit Fehlerbändern“ ankreuzen, bevor der Optimierer läuft.

**Energie gegen Zykluszeit.** `--pareto DATEI` schreibt die Einstellungen, die keine andere zugleich in Zykluszeit, Energie je Zyklus aus dem Netz und Spitzenauslastung der Motoren übertrifft, die schnellste zuerst, als CSV: `cycle_s,energy_j,peak_utilisation,velocity_factor,acceleration_factor,jerk_factor,corner_blending,input_shaping` (die Faktoren auf die Grenzwerte der Achsen, wie konfiguriert). Sie stammen aus den Einstellungen, die die Suche ohnehin gefahren hat und die jede Prüfung bestehen, und aus sechs langsameren ab dem Ergebnis (Beschleunigung und Ruck sowie alle drei Grenzwerte mal 0,8, 0,6 und 0,4). Die Energie ist, was die Antriebe aufgenommen haben, weniger was sie zurückgespeist haben, plus was der Bremswiderstand verheizt hat und was die Elektronik der Antriebe selbst in Wärme umsetzt; ohne Widerstand (ohne simulierten Zwischenkreis) zählt Bremsenergie als zurückgespeist. An der EXCT-30 reicht die Front von 1,39 s bei 658 J und einer Spitzenauslastung von 0,59 bis 2,66 s bei 755 J und 0,22; am wenigsten Energie sind 620 J bei 1,85 s, denn in einem langsameren Zyklus läuft die Elektronik länger. Das Ergebnis mit 1,76 s braucht 622 J. Eine langsamere Beschleunigung spart die Bewegungsenergie, die ein Halt im Widerstand verheizt, ½ m v², wo die Bewegung ihre Höchstgeschwindigkeit nicht erreicht (`a_lower_acceleration_takes_the_hand_calculated_braking_energy_less_from_the_supply`). Die App zeichnet die Front unter die Tabelle des Optimierers.

**Hubhöhen und gerundete Hübe.** Auch die Geometrie des Zyklus ist eine Variable. Ein Heben, Verfahren und Senken (gerade nach oben von der Aufnahme, auf dieser Höhe verfahren, gerade nach unten zur Ablage; das Standard-T-Portal hat zwei) wird zuerst so niedrig probiert, wie `profile.min_clearance_m` es zulässt: so weit über der höheren von Aufnahme und Ablage, etwa die Höhe eines Hindernisses dazwischen. Die mitgelieferten T-Portal-Konfigurationen setzen den Wert auf ihre Hübe, dort ändert sich also nichts. Mit einem Hindernis von 0,1 m:

```text
$ sim-cli optimise t-gantry --set profile.min_clearance_m=0.1
setting,before,after
cycle_s,6.0800,2.0200
...
cycle.segment[1-2-3].lift_m,0.3500,0.1500
cycle.segment[4-5-0].lift_m,0.3500,0.1500
```

Mit den übrigen Schritten (höhere Grenzwerte, Überschleifen, Input Shaping) dauert der Zyklus 2,02 s (ebenso mit `--nominal`: In den Fehlerbändern scheitert er nur an `pulley-bearing-life` und `settling`, woran dort auch der Zyklus wie konfiguriert scheitert, beide werden also ausgenommen; die Bänder kosteten 242 Zyklen, die Suche 40). Das Absenken allein spart 2,000 s: vier Z-Bewegungen um 0,2 m kürzer bei 0,4 m/s (`the_optimiser_lowers_the_lifts_to_the_clearance_and_saves_the_hand_calculated_time`). Die Abschnitte zählen ab 0. Zuletzt, wenn sonst nichts mehr hilft, probiert der Optimierer auch, die beiden Ecken eines Hubs zu runden: ein Abschnitt, der gerade nach oben, auf einem Spline durch einen Zwischenpunkt und gerade nach unten fährt (`via` in [`[[cycle.segment]]`](../config-reference.md#cyclesegment)), getaktet von der Bahnplanung, solange die Bahn den Abstand hält; eine solche Zeile lautet `cycle.segment[1-2-3].via_m,,0.5000 0.3000`. Am Standard-T-Portal hat das nie gewonnen: Ein Bogen ist langsamer als zwei Halte mit Überschleifen. In der App schreibt „Diese Einstellungen in die laufende Maschine übernehmen“ den neuen Zyklus in die Konfiguration (beim Speichern wird die Datei dann ohne ihre Kommentare geschrieben).

**Über Hindernisse.** Hat die Konfiguration `obstacles`, wird jeder Hub nur so weit abgesenkt, wie seine Querfahrt mit den Kollisionskörpern der Maschine (beim T-Portal Z-Achse, Flansch und Nutzlast) den Abstand `profile.min_clearance_m` zu ihnen hält, geprüft in jedem Millimeter im Stillstand. Ein Quader quer über der Querfahrt setzt den Hub auf seine Oberkante plus den Abstand plus das, was der unterste Körper unter den Werkzeugpunkt reicht. Mit einem Quader von 0,1 m unter der Mitte der Querfahrt des Standard-T-Portals:

```text
$ sim-cli optimise t-gantry --set profile.min_clearance_m=0.05 --set 'obstacles=[{ name = "box", centre_m = [0.65, -0.05, -0.65], size_m = [0.1, 0.2, 0.1] }]'
setting,before,after
cycle_s,6.0800,2.6280
...
cycle.segment[1-2-3].lift_m,0.3500,0.2521
cycle.segment[4-5-0].lift_m,0.3500,0.1521
```

Von Hand: die Oberkante des Quaders bei -0,6 m in der Ansicht, die Unterkante der Nutzlast auf dem Hinweg 0,802 m unter dem Werkzeug, die des Flanschs auf dem Rückweg 0,702 m: -0,6 + 0,05 + 0,802 = 0,252 m und 0,152 m (ohne den Quader gingen beide auf 0,1 m herunter). Das ist die Einstellung, bei der die Suche endet: 2,63 s mit Überschleifen und den 2,25-fachen Geschwindigkeiten. In den Fehlerbändern scheitert sie zuerst an `collision`, daneben an `pulley-bearing-life` und `settling`, woran dort auch der Zyklus wie konfiguriert scheitert und die ausgenommen werden; mit etwas höheren Hüben besteht sie, ohne einen Schritt zurück. Die Hübe enden 0,1 mm höher: Im Lauf schwingt die Nutzlast näher als der Plan im Stillstand, mit den Grenzen etwas mehr, also fährt der Optimierer eine solche Einstellung noch einmal mit den Hüben um das Fehlende höher (`the_optimiser_lifts_each_traverse_over_a_box_across_it_by_hand`). Ein Hub, den ein Hindernis angehoben hat, wird auch über einen Zwischenpunkt über dem Hindernis gerundet probiert, seine Enden so niedrig, wie Aufnahme und Ablage es zulassen; ein Zwischenpunkt, dessen geplante Bahn einem Hindernis näher kommt als der Abstand, wird nicht gefahren.

**Ein Weg um ein Hindernis.** Kann eine Fahrt ohne Zwischenpunkte (ein Abschnitt ohne eigenes `via`) auf der Geraden im Achsraum `profile.min_clearance_m` nicht halten, sucht `optimise` zuerst einen Weg, bevor es etwas anderes variiert: Ein zufälliger Suchbaum (RRT-Connect, mit festem Startwert, dieselbe Konfiguration gibt also denselben Weg) wächst durch die Achsbereiche, jede Kante und jeder Zwischenpunkt alle 3 mm mit den Kollisionskörpern der Maschine geprüft; der erste gefundene Weg wird abgekürzt und geglättet (jeder Zwischenpunkt Achse für Achse zur Sehne gezogen, die freien Achsen wandern also nicht) und seine Enden werden gerade gestellt (die Fahrt kommt in Aufnahme und Ablage entlang der letzten Achse an und verlässt sie so, wie ein Hub: eine schräge Landung lässt die Nutzlast schwingen und `settling` scheitert). Sechs Startwerte geben bis zu sechs Wege je blockierter Teilfahrt; sie werden nach der geplanten Dauer geordnet, und der Optimierer nimmt den schnellsten, dessen Zyklus, als `via` und `corners_m` geschrieben (Geraden durch die Punkte, Ecken so weit gerundet, wie Abstand und eigene Teile der Maschine es zulassen, dann halb, ein Viertel, gar nicht), jede Prüfung wie konfiguriert besteht; sonst den nächsten Satz. Das Ergebnis ist die Zeile `cycle.segment[n].via_m` der Änderungen (`optimised-route` in der Tabelle der App). Eine Aufnahme oder Ablage, die selbst dem Hindernis näher liegt als der Abstand, ist `error-route-end` (der Weg kann dort nicht beginnen oder enden: das Hindernis verschieben oder den Abstand senken); ein Weg, den es nicht gibt, `error-route-none`; ein Zyklus über einen Weg, der zwei Teile der Maschine näher bringt als der Abstand, `error-route-own` (nur für das, was die Wege hinzufügen: ein Zyklus, der seine eigenen Teile schon wie konfiguriert zu nah hielt, etwa der des Delta-H4 bei 0,0345 m, bekommt seine Wege und wird danach wie jeder Zyklus abgelehnt, der wie konfiguriert scheitert, `ways_are_given_for_a_cycle_whose_own_parts_were_too_close_as_it_was`). Die sechs Startwerte suchen in je einem eigenen Thread, eine blockierte Fahrt kostet also die Zeit einer Suche. Tests: `a_box_across_a_straight_traverse_gets_a_way_over_it_that_keeps_the_clearance_by_hand` (T-Portal, ein Weg von Hand über den Quader hält 48 mm), `a_post_across_the_portals_diagonal_gets_a_way_round_it_as_good_as_the_one_by_hand` (xyz-Portal, der Umweg von Hand um den Pfosten hält 81,6 mm), `the_optimiser_goes_on_from_the_way_the_router_gave_a_box_across_the_traverse`, `a_move_into_an_obstacle_or_behind_a_wall_is_refused_with_its_own_message`. Der schnellste Weg jeder blockierten Fahrt wird danach schneller gemacht: Seine Zwischenpunkte werden Koordinate für Koordinate verschoben (Schritte von 8 % und 2 % des Achsbereichs, höchstens 36 Versuche), wo die Zeit des Planers entlang des Wegs sinkt und der Abstand hält; beim Quader am T-Portal brauchen die beiden Fahrten des ersten Abschnitts etwa 4,1 s gegen 5,5 s für den Weg von Hand über den Quader, ohne diesen Schritt 5,5 s (`a_box_across_a_straight_traverse_gets_a_way_over_it_that_keeps_the_clearance_by_hand`). Grenzen: Die Suche läuft über Geraden im Achsraum, und das Glätten verschiebt Punkte nur ein wenig (es bleibt auf der Seite des Hindernisses, die die Suche gewählt hat); der Weg ist also schnell, nicht zeitoptimal; Hindernisse sind feste Quader; ein Abschnitt mit eigenem `via` bleibt, wie er geschrieben ist.

**Ein Höhenprofil.** Liegen zwei oder mehr Hindernisse im Weg einer Querfahrt, wird der Hub auch als Profil probiert, das jedes in seiner eigenen Höhe überquert: zwei Zwischenpunkte je Hindernis, auf seiner Oberkante plus dem Abstand plus dem Körper unter dem Werkzeug, dort, wo die Querfahrt auf der niedrigsten Höhe ihm näher zu kommen beginnt und aufhört als der Abstand; Hindernisse, deren Strecken sich überlappen, werden als eines überquert, auf der höheren Höhe. Die Bahn läuft auf einem Spline durch sie, die Maschine hält also nicht an jedem, und geht zwischen ihnen so weit herunter, wie der Spline es tut. Der Spline hängt zwischen seinen Punkten etwas durch: Wo die geplante Bahn näher kommt als der Abstand, werden die Punkte um das Fehlende angehoben (höchstens dreimal), und ein Profil, das ihn dann noch nicht hält, wird nicht probiert. Der Optimierer nimmt es, wo es schneller ist; eine solche Zeile nennt jeden Punkt, getrennt durch `;`. Ein Hindernis im Weg gibt kein Profil: der Hub auf seiner Höhe, wie oben (`the_lift_passes_two_boxes_each_at_its_own_height`). Zwei Quader unter der Querfahrt des Standard-T-Portals, 0,1 m breit bei 0,3 m und 0,7 m der Achse, ihre Oberkanten bei -0,7 und -0,6 m: Auf dem Hinweg überquert das Profil sie auf 0,152 m (von 0,151 bis 0,449 m) und 0,252 m (von 0,551 bis 0,849 m); der Spline hing 11,6 mm darunter durch, also gehen die Punkte 11,6 mm höher, und der Zyklus durch sie läuft mit `effects.crash` und hält 51 mm. Auf dem Rückweg liegt dem Flansch nur der zweite Quader im Weg: kein Profil. Der Optimierer nimmt es dort nicht: mit `--runs 200` endet er bei 2,09 s (201 Zyklen Suche, 484 der Bänder, ein Schritt zurück) mit den Hüben flach auf 0,252 und 0,152 m, Überschleifen, Input Shaping und höheren Grenzwerten; mit den Grenzwerten der Konfiguration dauert das Profil auf dem Hinweg mit flachem Rückweg 5,23 s mit Überschleifen gegen 4,09 s für die flachen Hübe (26. November 2026, das Profil von Hand geschrieben, wie der Test es baut); wie mit einem Zwischenpunkt ist ein Bogen auf einem Spline an diesem Portal langsamer als zwei Halte mit Überschleifen.

Grenzen bei dieser Aufgabe:

- Eine Suche durch Probieren, kein Nachweis des Optimums. Sie endet bei der ersten Einstellung, von der aus kein einzelner Schritt mehr eine Verbesserung bringt.
- Variiert werden nur Heben, Verfahren und Senken (Höhen, Zwischenpunkte, Profile); Aufnahme, Ablage und die übrigen Abschnitte bleiben, wie konfiguriert.
- Der Zyklus muss in der vorliegenden Konfiguration bereits jede Prüfung bestehen, sonst wird der Befehl abgelehnt.
- Ein Kandidat, dessen Achsgrenzwerte die Motorgrenzen überschreiten (die Warnung aus [Für alle Befehle gleich](#für-alle-befehle-gleich)), wird nicht angenommen.
- Ohne `--worst` werden die Fehlerbänder einen Wert nach dem anderen beurteilt, nicht die Stichproben und nicht die ungünstigste Ecke. Lassen Sie `verdicts --bands --worst` über das Ergebnis laufen, oder optimieren Sie mit `--worst`. Das Ergebnis oben nimmt die Reserven zurück, die die Konfiguration für ihren ungünstigsten Fall bekommen hat: An der ungünstigsten Ecke (3612 Zyklen) fällt `settling` durch (0,22 mm gegen 0,1 mm; der Riemen behält 39 N), und `pulley-bearing-life` wie bei der mitgelieferten Konfiguration.

**Überschleifen von Hand:** `--set effects.corner_blending=true`, mit `profile.blend_time_s` als längster Vorlaufzeit. Das nächste Segment beginnt, während das laufende noch bremst. Das gilt nur dort, wo die Maschine nicht anhalten muss: keine Verweilzeit, keine Greiferaktion, kein Ventil zu schalten, kein Sensor abzuwarten, keine Achse mit Richtungsumkehr, und nur auf den Rampen. Bei Zyklen der Form Heben, Verfahren, Senken bleibt jede Achse innerhalb ihrer Grenzwerte; bei anderen Zyklusformen wird die Summe zweier Segmente auf einer Achse nicht gegen die Grenzwerte geprüft.

## Einen Delta-Picker auslegen

`delta-d3` ist ein Drei-Arm-Delta mit Drehantrieben (Clavel), ausgelegt wie der Autonox DELTA RL3-1200-3kg: Arbeitsraum 1200 mm Durchmesser, 200 mm hoch am Rand und 386 mm in der Mitte, 3 kg Nutzlast, drei Siemens 1FT2105-4AF an S210-Umrichtern hinter Präzisions-Planetengetrieben SP100 mit der Übersetzung 20. Autonox veröffentlicht Armlängen und Massen nicht; [die Konfiguration](../../crates/machine-delta-d3/default.toml) kennzeichnet jeden Wert mit `[catalogue]` oder `[estimate]` und gibt den Schätzwerten Grenzen. Ihr Zyklus ist der Adept-Zyklus 25/305/25 mm (25 mm hoch, 305 mm quer, 25 mm ab und zurück), jedes Stück eine eigene Bewegung mit Halt, mit 35 ms für den Greifer beim Aufnehmen und Ablegen.

Das Werkzeug ist die Mitte der Plattform, x, y und z in Metern, z nach oben ab der Ebene der Schulterachsen (die Plattform arbeitet also bei etwa −0,7 bis −1,1 m). Ein Ziel außerhalb des Arbeitsraums wird mit dem Grund abgelehnt: außerhalb des Zylinders oder unter seinem kugeligen Boden, außer Reichweite der Arme, jenseits eines Armanschlags oder zu nahe an einer Singularität.

```text
$ sim-cli analyze delta-d3
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.005 K
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,...,rms_current_a,winding_rise_k,...
1,0.720000,6.941935,2.485432,118.2607,0.4631,0.5403,,,2.3502,20.57,...
2,0.720000,3.952342,1.491358,64.7126,0.2639,0.3242,,,1.3922,6.94,...
3,0.720000,3.952342,1.491358,64.7126,0.2639,0.3242,,,1.3922,6.94,...
```

Der Zyklus liegt entlang x, also arbeitet Arm 1 (in +x) am meisten, Arm 2 und 3 gleich. Seine 0,720 s sind die S-Kurven von Hand (Querfahrt d/v + v/a + a/j = 0,1817 s, ein Hub von 25 mm 4 (d / 2j)^(1/3) = 0,0684 s, mit den Verweilzeiten 0,7069 s) im 1-ms-Takt des Profilgenerators (`the_adept_cycle_takes_the_hand_calculated_time`). Die Herstellerangaben für denselben Zyklus sind kürzer (ABB IRB 360-3/1130: 0,40 s bei 1 kg, 0,52 s bei 3 kg): Sie verschleifen die Ecken statt anzuhalten und fahren schneller als die 3 m/s und 50 m/s², die diese Konfiguration je Achse erlaubt. `sim-cli optimise delta-d3` verschleift die Ecken über Stützpunkte (Splines auf drei Achsen) und hebt die Grenzwerte, soweit jede Prüfung es zulässt.

```text
$ sim-cli verdicts delta-d3
motor-peak,1,0.4631,1.000,ok,1,derived,
motor-thermal,1,20.57,100.0,ok,K,catalogue,
drive-current,1,2.350,5.000,ok,A,catalogue,
gearbox-continuous,1,59.81,259.0,ok,N m,catalogue,
gearbox-peak,1,121.4,347.0,ok,N m,catalogue,
gearbox-life,1,19768457,20000,ok,h,catalogue,life-above-1e6-h
...
settling,,0.0001683,0.0005000,ok,m,chosen,
singularity,,2.072,5.000,ok,1,chosen,
thermal-warm-start,,0.004616,0.1000,ok,K,fixed,
```

Jede Prüfung besteht, auch mit `--bands` an beiden Grenzen jedes Schätzwerts (Getriebespitzenmoment 113 bis 130 N m, Einschwingen 0,12 bis 0,21 mm); die Suche nach der ungünstigsten Ecke aller Schätzungen zugleich (`--bands --worst`, 1747 Zyklen) besteht ebenfalls, Einschwingen 0,42 mm von 0,5 mm (27. Dezember 2026). Was sie sagen:

- **Getriebe.** Das Getriebe des Arms, das Präzisions-Planetengetriebe SP100 von Siemens (das SP+ 100 von WITTENSTEIN alpha), trägt bis zu 121 N m seines maximalen Beschleunigungsmoments T2B von 347 N m; das kubische Mittel, 60 N m, ist das, wofür sein Nennmoment T2N von 259 N m gilt, und darunter nimmt die Verzahnung keinen Schaden. Seine Planetenlager halten 19,8 Millionen h, nach Siemens' Bezugsdrehzahl von 59 1/min mit dem Nennmoment, zu dem Siemens sie angibt, 347 N m (`gearbox_life_reference_torque_nm`; 6,4 Millionen h mit 259 N m daneben, den Angaben beider Blätter gemischt, bis zum 14. Dezember 2026). (Bis zum 13. Dezember 2026 prüfte die Konfiguration gegen Siemens' Angaben zum selben Getriebe, 347 N m als Nennmoment und die 278 N m des Getriebemotors als Maximum.) Sein Leerlaufmoment (0,93 N m am Motor bei 3000 1/min und 20 °C), das Losbrechmoment des Motors und die Lose der Zahnflanken mit einer Hysterese von einer halben Winkelminute sind an (`effects.gearbox_drag`, `motor_stiction`, `gearbox_lost_motion`, siehe [Modellreferenz](modellreferenz.md#getriebe)); die Wärme des Leerlaufmoments erwärmt das Getriebe. Bis zum 14. November 2026 hatte die Konfiguration das Economy-Getriebe NRB080 (192 N m Maximal-, 120 N m Nennmoment): Seine Spitzen über 120 N m nutzten die Verzahnung auf etwa 11600 h der geforderten 20000 h ab.
- **Einschwingen: ein Befund der Auslegung, mit dem Getriebe gelöst.** Es wird gegen 0,5 mm geprüft, eine Schätzung der Positioniergenauigkeit der Klasse (Festo EXPT: ±0,5 mm), nicht gegen die 0,1 mm Wiederholgenauigkeit der Hersteller. Verdrehung und Spiel der Getriebe unter dem Gewicht der Plattform lassen das Werkzeug neben der Stelle, an die die Geber der Motoren es setzen, in jedem Durchlauf gleich, was die Wiederholgenauigkeit nicht sieht. Mit den 9 Winkelminuten des Economy-Getriebes NRB080 scheiterte der Zyklus: 0,64 mm in Ruhe beim Aufnehmen und Ablegen, 0,68 mm beim Verweilen, bis zu 2,09 mm am unteren Rand des Arbeitsraums; jedes Economy-Getriebe dieser Größe und Übersetzung (NRB, NRK, NLC) hat 7 bis 9 Winkelminuten. Deshalb nimmt die Konfiguration das Präzisionsgetriebe SP100 mit reduziertem Verdrehspiel: höchstens 3 Winkelminuten (typisch 2,25 angesetzt, Grenzen 1,5 bis 3) und dreimal so steif (31 N m/Winkelminute). Siemens baut es nur an 1FT2-Motoren, also ist der Motor der 1FT2105-4AF, dessen Moment, Strom und Trägheit in D 32 die des 1FK2105-4AF sind, den Autonox nennt. 0,17 mm beim Verweilen, bis zu 0,66 mm am unteren Rand in Ruhe (dies mit den schwereren Armen vor dem 24. Dezember 2026).
- **Singularität**: die höchste Konditionszahl der Jacobi-Matrix im Zyklus gegen `ratings.max_condition_number` (5). Nahe einer Singularität bewegt ein kleiner Motorwinkel die Plattform weit, und die Motormomente für eine Kraft wachsen unbegrenzt; im Arbeitsraum sind es bis zu 3,6, im Zyklus 2,07.
- **Keine Prüfungen für Riemen, Riemenscheibe oder Führung**: Der Delta hat keine.

Für eine andere Nutzlast `mass.payload_kg` ändern (und `ratings`, wo sich Teile ändern); einen anderen Motor oder ein anderes Getriebe benennt man wie bei den anderen Maschinen (`--motor`, `--gearbox`, `sim-cli search delta-d3`). Bahnen auf drei Achsen schreibt man `line,x,y,z`, `spline,x,y,z` und `arc,x,y,z,cx,cy,cz,cw`. Übergangsbögen (`profile.path_tolerance_m`) liegen dort in der Ebene des Kreisbogens, auf den sie treffen; eine Gerade muss auf 1 nm in dieser Ebene liegen (die Zahlen mit allen Stellen schreiben).

**Eine andere Größe.** `--set geometry.upper_arm_m=0.55` allein ergibt einen längeren Arm, der so viel wiegt und sich so biegt wie der kurze. `--resize geometry.upper_arm_m=0.55` nimmt Masse, Trägheit, Steifigkeit und Dämpfung mit (m ~ L und J ~ L³ des Rohrs, die Nabe bleibt, Biegesteifigkeit ~ 1/L, seitlich ~ 1/L³), samt ihren `[bounds]`, stimmt die Geschwindigkeitsverstärkung neu ab und verschiebt die Frequenz des Input Shapers mit der Resonanz. Das größte Getriebemoment des Zyklus:

| Oberarm | `gearbox-peak` von Motor 1 |
| --- | --- |
| 0,40 m, wie ausgeliefert | 121,4 N m |
| 0,55 m mit `--set` | 151,9 N m |
| 0,55 m mit `--resize` | 153,8 N m |

Die Maße sind `geometry.upper_arm_m`, `geometry.forearm_m`, `geometry.platform_radius_m` und `geometry.base_radius_m`, jedes in einem Bereich; die Gesetze stehen in [`design.toml`](../../crates/machine-delta-d3/design.toml) ([Format](../config-reference.md#designtoml)). Arbeitsraum, Zyklus und Nutzlast bleiben: Sie sind die Aufgabe. Auch die Bauteile bleiben, Motor und Getriebe also danach neu auslegen. Das Knicken der Unterarmstäbe prüft nichts: Mit der Nennlast bei 50 m/s² auf allen drei Achsen zugleich trägt ein Stab wie ausgeliefert höchstens 390 N und in der ungünstigsten erlaubten Größe 660 N, mindestens 2,5-mal weniger als seine Knicklast; schwerer oder schneller bitte von Hand nachrechnen.

Die Unterarme sind starre Stäbe mit ihrer Masse und Drehträgheit, die Drehung der Stäbe um ihre eigene Achse eingeschlossen (`effects.forearm_inertia`; aus: das verteilte Modell von Codourey und Olsson, das Motor 1 in diesem Zyklus 2,5 % mehr Effektivmoment gibt: 2,548 gegen 2,485 N m, Spitze 7,056 gegen 6,942 N m; die Eigendrehung allein ändert die Spitze um 1e-6 N m). Mit `effects.link_elasticity` (ab Werk aus; die Steifigkeiten sind geschätzt) biegen sich die Oberarme, in der Ebene, in der sie drehen, und quer dazu, und die Plattform schwingt nach einer Bewegung nach: der Folgefehler im Zyklus wuchs von 4,0 auf 5,3 mm, der Fehler in der Verweilzeit von 0,68 auf 0,73 mm (mit dem NRB080). Auf die niedrigste Eigenform bei gehaltenen Motoren (die Federn der Getriebe, mit dem Schalter auch die Biegung der Arme) stellt `effects.shaper_follows_pose` den Input Shaper ein: in der Mitte bei waagrechten Armen die seitliche Schwingung der Plattform, 52 Hz mit den SP100 allein, 32 Hz mit biegsamen Armen (Unterarme verteilt; 28 und 23 Hz mit dem NRB080, das ein Drittel so steif ist). Die Unterarmstäbe und die Oberarme sind Kollisionskörper: ein Unter- oder Oberarm, der in ein Hindernis fährt, ist ein Crash.

Was der Delta nicht hat: elastische Stäbe und Kugelgelenke, die Biegung der Arme aus ihrer Drehebene, die Kegelgrenzen der Kugelgelenke (Anschläge und Arbeitsraum stehen dafür), eine vierte Achse, einen Übergangsbogen, wo zwei Kreisbögen in verschiedenen Ebenen aufeinandertreffen und eine Reibungsansicht für seine Gelenke (ihre Verluste stehen in der Energiebilanz). Nachfahren und Anpassen einer Aufzeichnung nehmen ihn seit dem 13. November, die Anpassung in den Koordinaten seiner Motoren (siehe die Anpassung, Stufe 1, unten). Von festen Motormomenten gehalten ist er im oberen Teil seines Arbeitsraums in der senkrechten Bewegung instabil; die Lageregler der Antriebe halten ihn (siehe die Modellreferenz).

### Der planare Delta D2

`delta-d2` ist ein Zwei-Arm-Delta in der senkrechten x-z-Ebene: zwei Drehantriebe, jeder mit einem Unterarmpaar hinab zu einer Platte, die ihre Lage behält, ausgelegt wie der Codian Robotics D2-800-S020 (Arbeitsraum 800 mm breit und 477 mm hoch, 5 kg Nutzlast, bis zu 210 Picks pro Minute). Codian nennt keine Motoren; die Konfiguration nimmt die 1FT2105-4AF des D3 an S210-Umrichtern hinter seinem Getriebe SP100 mit Übersetzung 20 und kennzeichnet jeden Wert mit `[catalogue]` oder `[estimate]` ([die Konfiguration](../../crates/machine-delta-d2/default.toml)). Die Werkzeugpose ist (x, z); Bahnen schreibt man `line,x,z` und `arc,x,z,cx,cz,cw` wie bei den Portalen. Der Zyklus ist der Adept-Zyklus des D3 in der Ebene, 100 mm unter der Oberkante des Arbeitsraums: 0,720 s.

```text
$ sim-cli verdicts delta-d2
motor-peak,1,0.5355,1.000,ok,1,derived,
gearbox-continuous,1,60.57,259.0,ok,N m,catalogue,
gearbox-peak,1,138.3,347.0,ok,N m,catalogue,
...
settling,,0.0002077,0.0005000,ok,m,chosen,
singularity,,1.135,5.000,ok,1,chosen,
thermal-warm-start,,0.01090,0.1000,ok,K,fixed,
```

Jede Prüfung besteht, auch mit `--bands` (Einschwingen 0,16 bis 0,26 mm, Getriebespitze bis 146 N m); die Suche nach der ungünstigsten Ecke aller Schätzungen zugleich (`--bands --worst`) fällt um Haaresbreite durch, Einschwingen 0,5001 mm von 0,5 mm, alles andere besteht (27. Dezember 2026). Zwei Arme tragen 5 kg, wo beim D3 drei Arme 3 kg tragen, also arbeitet das Getriebe näher an seiner Grenze: Die innerhalb der Achsgrenzen geplanten Geraden brachten es mit den schwereren Armen vor dem 24. Dezember 2026 auf 233 N m der 347 N m (T2B) des SP100 (das NRB080, das die Konfiguration bis zum 14. November 2026 hatte, auf 247 N m seiner 192 N m). Sein Spiel, das typische 2,25 Winkelminuten des spielreduzierten SP100, war vorher eine Schätzung von 1 Winkelminute: Mit den 9 Winkelminuten des NRB080 scheiterte das Einschwingen mit 0,85 mm, aus demselben Grund wie beim D3: Beide Arme halten die Platte immer oben und liegen an einer Seite ihres Spiels an. Das Modell hält die Platte waagerecht, wie es die Parallelogramme der echten Maschine tun.

## Einen Linear-Delta auslegen

`delta-linear` ist ein Linear-Delta: drei senkrechte Zahnriemenachsen an den Säulen eines Gestells, jeder Schlitten mit einem Stabpaar hinunter zu einer Platte, die waagerecht bleibt. Ausgelegt ist er wie der Festo-Tripod EXPT-95: Arbeitsraum 950 mm Durchmesser und 100 mm hoch, Zahnriemenachsen EGC-80 ohne Getriebe angetrieben, 1 kg Nennlast bei höchster Dynamik, hier mit drei Siemens 1FK2205-2AF an S210-Umrichtern. Festo veröffentlicht weder Stablänge noch Säulenanordnung noch bewegte Massen; [die Konfiguration](../../crates/machine-delta-linear/default.toml) kennzeichnet jeden Wert mit `[catalogue]` oder `[estimate]` und gibt den Schätzungen Grenzen. Ihr Zyklus ist der Adept-Zyklus 25/305/25 mm des D3, oben im Arbeitsraum.

Das Werkzeug ist die Mitte der Platte, x, y und z in Metern, z nach oben ab dem oberen Anschlag der Schlitten (die Platte arbeitet bei −1,12 bis −1,22 m). Ein Ziel wird mit seinem Grund abgelehnt, wenn es außerhalb des Zylinders liegt, außer Reichweite der Stäbe, wo ein Stab mehr als 60° gegen seine Säule (senkrecht: gegen die Senkrechte) stünde, wo ein Schlitten seinen Hub verlassen müsste oder zu nahe an einer Singularität.

```text
$ sim-cli analyze delta-linear
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.012 K
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,belt_tension_min_n,belt_tension_max_n,rms_current_a,winding_rise_k,...
1,0.720000,4.683436,1.912595,106.0663,0.4350,0.6375,163.91,516.81,1.5528,23.89,...
2,0.720000,3.809541,1.304016,58.6078,0.3543,0.4347,163.91,516.81,1.0551,10.58,...
3,0.720000,3.809541,1.304016,58.6078,0.3543,0.4347,163.91,516.81,1.0551,10.58,...
```

Der Zyklus liegt entlang x, auf Säule 1 zu und von ihr weg, also arbeitet Säule 1 am meisten. Seine 0,720 s sind die des D3: derselbe Zyklus, dieselben Achsgrenzen. Festo gibt für den EXPT-95 bis zu 150 solcher Zyklen je Minute bei leichter Last an (je 0,4 s), mit verrundeten Ecken und bis zu 7 m/s und 110 m/s²; `sim-cli optimise delta-linear` verrundet die Ecken und hebt die Grenzen, so weit alle Prüfungen es zulassen.

```text
$ sim-cli verdicts delta-linear
motor-peak,1,0.4350,1.000,ok,1,derived,
motor-thermal,1,23.89,100.0,ok,K,catalogue,
drive-current,1,1.553,3.000,ok,A,catalogue,
pulley-torque,1,3.795,5.000,ok,N m,catalogue,
gearbox-radial-load,1,774.6,1500,ok,N,estimate,
pulley-bearing-life,1,23729,20000,ok,h,estimate,
belt-tooth-load,1,0.7576,1.000,ok,1,chosen,
...
settling,,0.00001980,0.0005000,ok,m,catalogue,
belt-tension,,516.8,1000,ok,N,estimate,
belt-least-tension,,163.9,0,ok,N,chosen,
guide-load,1,110.4,3050,ok,N,catalogue,
guide-life,1,550484140,20000,ok,h,derived,life-above-1e6-h
...
singularity,,3.278,5.000,ok,1,chosen,
thermal-warm-start,,0.01166,0.1000,ok,K,fixed,
```

Jede Prüfung besteht. Mit `--bands` fällt eine an einer Grenze einer Schätzung durch: die Lebensdauer des Lagers der Riemenscheibe (5126 h an Säule 1 mit C an seiner unteren Grenze von 3000 N; Festo nennt kein Lager für die Antriebswelle der EGC). Was man daraus liest:

- **Motor.** Ein Compact-Motor, wegen seines Läufers: der High-Dynamic-Motor 1FK2104-5AF hätte das Moment (7,5 N m gegen 4,7 N m Bedarf), aber 0,65 kg cm² Läufer gegen etwa 6 kg cm² aus Schlitten, Platte und Riemenscheibe an seiner Welle: sein Drehzahlregler schwang oberhalb 0,1 N m s/rad bei etwa 450 Hz, und der Zyklus kam nur auf 2,5 mm statt 0,5 mm zur Ruhe. Die 4,0 kg cm² des 1FK2205-2AF vertragen eine Verstärkung von 0,25 mit mindestens 47,4° Phasenreserve über die Grenzen, 38,5° ohne die Reibung von Motoren und Führungen (27. Dezember 2026), und eine Nachstellzeit von 0,012 s (0,01 s ließ 34°), kurz, damit der Integrator die Schlitten nach einer Bewegung bald durch die Reibung ihrer Führungen schiebt.
- **Riemen.** Der Riemen jeder Säule trägt das Gewicht des Schlittens und seinen Anteil an dem der Platte (22 N in der Mitte) und was ihr Beschleunigen braucht: 164 bis 517 N in seinen beiden Abschnitten, bei 300 N Vorspannung.
- **Singularität.** Die Konditionszahl ist schon in der Mitte 3,15: ein Meter Schlittenweg bewegt die Platte seitlich weiter als nach oben. Der Arbeitsraum hat bis zu 3,98, am unteren Rand gegenüber einer Säule.
- **Führungen, Lager der Riemenscheiben, Riemenzähne.** Die Führung der EGC-80 trägt quer zu Säule 1 höchstens 110 N (3050 N zulässig für Festos 5000 km): Sie hält im Stillstand das Gewicht der Platte (3,4 N in der Mitte) und über die Stäbe, was das seitliche Beschleunigen der Platte mit 50 m/s² braucht. Ihre Lebensdauer liegt weit über den 20000 h. Das Lager der Riemenscheibenwelle trägt den Zug beider Riemenabschnitte, bis 775 N, und hält an Säule 1 23729 h mit einem geschätzten C von 5000 N. Die Riemenzähne stehen bei 0,76 dessen, was Festos 350 N Vorschubkraft ergibt, wie das Moment an der Riemenscheibe bei 3,795 von 5 N m: Festo gibt für beides eine Zahl. Keine Getriebeprüfungen: die Achsen haben keines.

**Geneigte Säulen.** `geometry.column_incline_deg` neigt die Säulen, positiv mit ihren oberen Enden zur Achse hin; die Schlitten fahren dann längs der Säulen (Hub und oberer Anschlag zählen längs der Säule), der Riemen hält das Gewicht des Schlittens mal dem Kosinus und die Führung den Rest. Die ausgelieferte Maschine steht senkrecht. Arbeitsraum und Zyklus passen zu einer Neigung nach außen und zu kleinen nach innen; bei +20° wird die Ecke (−0,1525, 0, −1,13) des Zyklus abgelehnt, weil der Stab von Säule 1 dort 60° gegen seine Säule stünde:

```text
$ sim-cli verdicts delta-linear --set geometry.column_incline_deg=-20
pulley-torque,1,4.249,5.000,ok,N m,catalogue,
belt-tooth-load,1,0.8482,1.000,ok,1,chosen,
settling,,0.00003199,0.0005000,ok,m,catalogue,
guide-load,1,33.04,3050,ok,N,catalogue,
singularity,,3.715,5.000,ok,1,chosen,
...
```

Nach außen geneigt laufen die Säulen fast längs der Stäbe: Die Führungen tragen weniger (33 N gegen 110 N senkrecht), die Konditionszahl steigt (3,72 gegen 3,28) und mit ihr das Spitzenmoment von Motor 1. Um 10° nach innen geneigt besteht jede Prüfung (Führung 138 N); um 20° mit `workspace.max_rod_angle_deg=65` ebenso, bis auf das Lager der Riemenscheibe an Säule 1 (16250 h gegen 20000 h; die Führung trägt 152 N).

Was der Linear-Delta nicht hat: ein elastisches Gestell, elastische Stäbe und Gelenke, eine vierte Achse, die Momente auf die Führungen und sich erwärmende Riemen und Riemenscheiben (seine Führungen erwärmen sich mit `effects.part_heating`: 9,6 K im Zyklus). Trace-Wiedergabe und Fit nehmen ihn, den Fit in den Koordinaten seiner Motoren wie beim D3. Siehe die [Modellreferenz](modellreferenz.md#linear-delta).

### Der Parallel-SCARA

`parallel-scara` ist das Fünfgelenk des D2, flach gelegt wie bei Mitsubishis RP-Baureihe: die beiden Arme drehen um
senkrechte Achsen, die Platte bewegt sich in der waagerechten x-y-Ebene; an der Platte ein Z-Hub auf einem
Kugelgewindetrieb (Motor 3, ein 1FK2103-2AH hinter einer Kupplung, 20 mm Steigung, 200 mm Hub) und eine Drehung des
Werkzeugs um z (Motor 4, ein 1FK2103-2AH hinter einem NRB060-03-8 mit i = 8). Die Schwerkraft wirkt aus der Ebene
heraus: die Motoren der Arme halten im Stillstand nichts, der Z-Motor hält Schlitten und Nutzlast. Die Werkzeugpose ist
(x, y, z, c); Bahnen schreibt man `line,x,y,z,c`. Der Zyklus ist der flach gelegte Adept-Zyklus: 25 mm auf dem Hub nach
unten, hoch, 305 mm hinüber mit 90° Werkzeugdrehung, hinunter, hoch und zurück, die Aufnahme 20 mm über der Ablage, so
dass sich auf jedem Querweg jede Achse bewegt: 0,906 s.

```text
$ sim-cli verdicts parallel-scara
motor-peak,1,0.5011,1.000,ok
gearbox-peak,1,134.1,347.0,ok
motor-peak,3,0.4549,1.000,ok
...
settling,,0.0002052,0.0005000,ok
screw-speed,3,1526,4710,ok
singularity,,1.135,5.000,ok
```

Alle Prüfungen bestehen. Mit `--bands` fällt eine an einer Grenze durch, `self-collision`: Dort halten die Teile 21,5 mm der
verlangten 25 mm, ausgeliefert 31,5 mm. Die Platte trägt 12,8 kg (beide Einheiten, Schlitten und Nutzlast) statt
6,4 kg beim D2, deshalb beschleunigen die Achsen mit 30 m/s² statt 50. Ihre Getriebe sind inzwischen die SP100 des D2,
und bei 50 (`--set axis.x.max_acceleration_m_s2=50 --set axis.y.max_acceleration_m_s2=50`) besteht weiter jede Prüfung:
die Armgetriebe bei bis zu 218 N m ihres T2B von 347 N m, Motor 1 bei 0,815 seiner Spitze. Eine Achse schaltet `--set z_axis.enabled=false` oder `--set tool_turn.enabled=false` ab; geben Sie dann den
Zielen des Zyklus und `start.pose` ebenso viele Werte, z. B.

```text
$ sim-cli verdicts parallel-scara --set tool_turn.enabled=false --set 'start.pose=[0.1525,-0.5,0.075]' \
    --set 'cycle.segment=[{target=[0.1525,-0.5,0.05],dwell_s=0.035,payload=false}, ...]'
```

### Der Wafer-Handler

`wafer-handler` ist der R-θ-Z-Arm der Halbleiterfertigung: eine Säule, die hebt (Motor 3, ein 1FK2103-2AH an einem
Kugelgewindetrieb 16 x 10) und dreht (Motor 1), und ein Arm aus zwei Gliedern von 320 mm, dessen Unterarm und Endeffektor
über Stahlbänder 2:1 und 1:2 an die Schulter gekoppelt sind, so dass Motor 2 den Wafer gerade entlang der radialen Linie
hinein- und herausfährt, während der Effektor weiter nach außen zeigt (Motoren 1 und 2: 1FK2103-2AH hinter Wellgetrieben
i = 50). Die Werkzeuglage ist (r, θ, z): der Abstand der Wafermitte von der Säulenachse, die Richtung des Effektors (rad),
der Hub. Der Zyklus tauscht einen 300-mm-Wafer zwischen einem Load Port und einer Kammer, 90° auseinander bei r = 0,55 m und
0,2 m übereinander: zur Kammer drehen und dabei heben, ausfahren und einschwingen, den Wafer absetzen, zurückziehen,
beim Zurückdrehen senken, unter den nächsten Wafer ausfahren und einschwingen, ihn anheben, auf r = 0,05 m
zurückziehen: 7,76 s.

```text
$ sim-cli verdicts wafer-handler
motor-peak,1,0.08244,1.000,ok
...
settling,,0.00001429,0.0001500,ok
settling-angle,,0.00003980,0.0002000,ok
wafer-slip,,1.809,2.452,ok
effector-direction,,0.000004789,0.0005000,ok
elbow-band-slack,,0.06405,0.5000,ok
wrist-band-slack,,0.01165,0.5000,ok
singularity,,1.226,4.000,ok
```

Die Motoren sind wenig belastet: Was den Zyklus begrenzt, ist der Wafer auf seinen Reibpads (`wafer.hold = "pads"`,
μ 0,3), `wafer-slip`, seine Beschleunigung in der Ebene gegen μ g über den Sicherheitsfaktor 1,2. Schnelles Drehen drückt
den Wafer nach außen (r θ̇²), und Motor 2 hält den Arm dagegen; Ausfahren während einer Drehung fügt die
Coriolis-Beschleunigung 2 ṙ θ̇ hinzu. Darum dreht der Arm mit dem Wafer nahe an der Säulenachse, und schnellere Grenzen
scheitern: `--set axis.r.max_acceleration_m_s2=3 --set axis.r.max_jerk_m_s3=30` lässt den Wafer rutschen (`wafer-slip` 3,35 m/s²
gegen 2,45). Vakuumpads (`wafer.hold = "vacuum"`) oder ein Kantengreifer (`"edge"`) halten mehr. Die Bänder dehnen
sich unter der Beschleunigung des Arms (`effects.band_elasticity`): Unterarm und Effektor bleiben zurück und schwingen auf
ihnen bei etwa 17 Hz, der Effektor dreht sich aus seiner radialen Linie (`effector.direction_error`, an den Stationen von
`effector-direction` geprüft), und der Ausschlag jedes Trums wird gegen die Hälfte seiner Vorspannung geprüft.
`sim-cli optimise wafer-handler` hält jedes Prüfurteil ein, `wafer-slip` darunter. Siehe die
[Mechanismen](mechanismen.md#r-theta-z-arm-mit-bändern-wafer-handler) und die
[Modellreferenz](modellreferenz.md#wafer-handler).

### Der Vierachs-Delta D4

`delta-d4` ist der D3 mit einer vierten Achse, die das Werkzeug um die Senkrechte dreht, wie ABBs IRB 360 mit seiner vierten Achse: Ein vierter, kleinerer Motor in der Mitte der Basis (ein 1FK2104-4AF an einem eigenen S210-Umrichter) treibt hinter einem Planetengetriebe mit Übersetzung 8 (Siemens NRB060-04-8) eine Teleskopwelle mit je einem Kardangelenk an beiden Enden hinab zur Werkzeugwelle in der Plattform. Die Werkzeugpose ist (x, y, z, c), c in rad; `start.pose` und die Ziele des Zyklus haben vier Werte. Sein Zyklus ist der Adept-Zyklus des D3, bei dem sich das Werkzeug auf jeder Querfahrt um 90° dreht (+90° zum Aufnehmen, zurück auf 0° zum Ablegen): weiter 0,720 s, die Drehung passt in die Querfahrt. Beide Kardangelenke sind gleich gebeugt (beide Wellen senkrecht), also dreht das Werkzeug genau mit dem Motor; nur die Welle zwischen ihnen dreht ungleichförmig (`shaft.speed`). Der Gewichtsanteil der Welle und die Reibung des Teleskops belasten die Arme ([die Konfiguration](../../crates/machine-delta-d4/default.toml), Modellreferenz).

```text
$ sim-cli verdicts delta-d4
motor-peak,1,0.5308,1.000,ok,1,derived,
gearbox-peak,1,140.6,192.0,ok,N m,catalogue,
...
motor-peak,4,0.1269,1.000,ok,1,derived,
gearbox-peak,4,2.263,29.00,ok,N m,catalogue,
...
settling,,0.0003051,0.0005000,ok,m,chosen,
settling-angle,,0.0002927,0.005000,ok,rad,chosen,
singularity,,2.072,5.000,ok,1,chosen,
thermal-warm-start,,0.008550,0.1000,ok,K,fixed,
```

Jede Prüfung besteht. Motor 1 trägt mehr als beim D3 (Spitze 0,531 gegen 0,463 seiner Grenze): die 0,7 kg der Welle an der Plattform und die Reibung des Teleskops, und der D4 behält das Getriebe NRB080, das der D3 bis zum 14. November 2026 hatte. Der vierte Motor hat eigenen Motor, eigenes Getriebe, eigenen Antrieb und eigene Grenzwerte (`[motor.4]`, `[gearbox.4]`, `[drive.4]`, `[ratings.4]` über den gemeinsamen Tabellen): ein 1FK2104-4AF bei 13 % seiner Spitze, sein Getriebe von den gemeinsamen `gearbox-*`-Prüfungen gegen seine eigenen 18 und 29 N m geprüft. Der noch kleinere 1FK2103-2AH hat das Moment und besteht den Zyklus, doch sein Rotor ist zu leicht für den Drehzahlregler hinter der weichen Welle: Auf das Einschwingen des Werkzeugs eingestellt, hielt sein Regelkreis an der oberen Grenze der Trägheit der Nutzlast nur 24° Phasenreserve. `sim-cli search delta-d4 --motor-id 4` legt ihn allein aus. Das Getriebespiel ist eine Schätzung von 3 Winkelminuten an den Armen und 1 Winkelminute am Werkzeug (spielreduzierte Präzisions-Planetengetriebe, wie beim D2): Mit den 9 und 10 Winkelminuten des Katalogs (`--set gearbox.backlash_rad=2.618e-3 --set gearbox.4.backlash_rad=2.909e-3`) scheitert das Einschwingen mit 0,70 mm, das Absacken der Arme in ihrem Spiel; das Werkzeug ruht 1,71 mrad daneben in seinem eigenen, was `settling-angle` getrennt prüft, gegen 5 mrad. Mit `--bands` ist das Einschwingen höchstens 0,37 mm; eine Prüfung scheitert dort, `self-collision`: Ausgeliefert ist der Abstand die verlangten 25 mm, an einer Grenze 15,3 mm. Eine Bahn mit Drehung schreibt man `line,x,y,z,c`; Kreisbögen und Splines nehmen drei Achsen und werden beim D4 abgelehnt. `sim-cli modes delta-d4` nennt die Torsion des Werkzeugs (41 Hz mit Nutzlast: die Teleskopwelle verdreht sich) neben den Moden der Arme.

### Der Delta nach Quattro-Art H4

`delta-h4` ist ein Vierarm-Delta der Bauart Quattro / H4, ausgelegt nahe der Klasse des Omron Quattro s650H: Arbeitsraum
1300 mm im Durchmesser, 250 mm hoch am Rand und 450 mm in der Mitte, 6 kg Nutzlast, vier Siemens 1FK2105-6AF an
S210-Umrichtern hinter Planetengetrieben mit Übersetzung 20 (WITTENSTEIN SP+ 100 MF, spielreduziert, höchstens 3
Winkelminuten). Omron veröffentlicht weder Geometrie noch
Massen oder Antriebe; jeder solche Wert ist eine Schätzung (`[estimate]`) mit Grenzen
([die Konfiguration](../../crates/machine-delta-h4/default.toml)). Es gibt keinen vierten Motor für das Werkzeug: Die
Plattform besteht aus zwei Teilen, die Arme 1 und 2 tragen den einen, die Arme 3 und 4 den anderen, und die Teile
verschieben sich gegeneinander; ein Ritzel zwischen je einer Zahnstange an jedem Teil und eine Zahnradstufe drehen das
Werkzeug um 30 rad je Meter halber Verschiebung (Mechanismen, Abschnitt „Zweiteilige Plattform mit
Zahnstangen-Übersetzung“). Die Werkzeugpose ist (x, y, z, c), c in rad; der Zyklus ist der Adept-Zyklus des D3, bei dem
sich das Werkzeug auf jeder Querfahrt um 90° dreht, 100 mm unter der Oberkante des Arbeitsraums: 0,720 s. Das Signal
`plate.slide` ist die Verschiebung der Teile gegeneinander (2 h), `plate.amplifier_twist` die Verdrehung der
Übersetzung am Werkzeug.

```text
$ sim-cli verdicts delta-h4
motor-peak,1,0.5226,1.000,ok,1,derived,
motor-thermal,1,28.91,100.0,ok,K,catalogue,
gearbox-peak,1,226.1,347.0,ok,N m,catalogue,
...
settling,,0.0003536,0.0005000,ok,m,chosen,
self-collision,,0.02800,0.02500,ok,m,chosen,
singularity,,2.028,5.000,ok,1,chosen,
thermal-warm-start,,0.004482,0.1000,ok,K,fixed,
```

Jede Prüfung besteht. Die Ruhelage des Werkzeugs in der Verweilzeit braucht das meiste ihres Spielraums, ein Befund der
Bauart: Die Drehung des Werkzeugs ist das 30-Fache der Verschiebung der Plattform, also verschieben und drehen Verdrehung
und Spiel der Armgetriebe, die die Geber der Motoren nicht sehen, und das Nachschwingen der Verschiebung nach der Querfahrt
das Werkzeug: `settling` 0,35 mm der erlaubten 0,5 mm und `settling-angle` 3,1 von 5 mrad, im ungünstigsten Fall der Grenzen
(`--bands`) 0,41 mm und 4,5 mrad. Mit den 9 Winkelminuten eines Standardgetriebes
(`--set gearbox.backlash_rad=2.618e-3`) scheitert `settling` mit 0,86 mm; mit 1 Winkelminute und einem Input Shaper bei 12 Hz
(`--set gearbox.backlash_rad=2.909e-4 --set effects.input_shaping=true --set profile.shaper_frequency_hz=12 --set profile.shaper_damping=0.1`)
0,28 mm und 1,0 mrad. Motor 1 (entlang +x, der Richtung des Zyklus) arbeitet am meisten: 0,52 seiner Spitze, 29 K Erwärmung der
Wicklung; die Motoren 2 und 4 tragen 0,23 und 0,24. `sim-cli modes delta-h4` nennt die vier Moden der Arme (in der Mitte zweimal
37,0 Hz, 58,5 und 65,8 Hz; am Rand 24 Hz) und die Drehung des Werkzeugs an der Übersetzung (76,5 Hz mit Nutzlast).

### SCARA und Sechsachsroboter im Werkzeugraum

Standardmäßig sind die Achsen des SCARA und des Arms ihre Gelenke, eine Bewegung ist also eine Gerade der Gelenke und eine Kurve des Werkzeugs. Mit `kinematics.tool_space = true` sind die Achsen die Lage des Flanschs (SCARA: x, y, z in m und die Drehung c in rad; Arm: x, y, z und die Orientierung rx, ry, rz als Drehvektor), und Bewegungen, Bahnen und Zyklen sind Geraden des Werkzeugs, wie beim Delta. Zwei Konfigurationen haben ihn eingeschaltet, mit einem Zyklus aus Geraden:

```bash
sim-cli verdicts scara --config crates/machine-joint-kit/config/scara-tool.toml
```

```bash
sim-cli verdicts urdf-arm --config crates/machine-joint-kit/config/arm-tool.toml
```

Beide bestehen jede Prüfung. Der SCARA greift 100 mm tiefer, trägt das Teil 500 mm quer bei x = 0,4 m und dreht es dabei um 1,5 rad, und zurück: 2,542 s, Motor 1 bei 6 % seiner Spitze und 288 seiner 560 rad/s (der Arm schwenkt am schnellsten, wo die Gerade der Basis am nächsten kommt), Einschwingen 0,04 mm. Der Arm tut dasselbe mit durchweg nach unten zeigendem Flansch (ry = π/2): 3,858 s, Motor 2 bei 16 % seiner Spitze, Einschwingen 1,7 mm der 5, die die Konfiguration erlaubt, und die Orientierung des Flanschs 2,4 von 5 mrad (`settling-angle`; 2,3 mm und 3,1 mrad vor der Steifigkeitskennlinie der Getriebe, 14. Dezember 2026): Unter den 6 kg Nutzlast verdrehen sich die Getriebe, und der Flansch ruht neben der Lage, die die Geber angeben (0,003 mm und 0,02 mrad im starren Modell, `--set effects.joint_elasticity=false`). Eine Bahn im Werkzeugraum schreibt man `line,x,y,z,c` (oder sechs Zahlen beim Arm); `--time-optimal` plant sie so schnell, wie die Motoren es über die Rückwärtskinematik erlauben: Die Gerade des SCARA quer (`line,0.4,0.25,0.15,1.5` ab der Startlage) dauert 0,764 s statt 1,025 s, Motor 1 bei 542 seiner 560 rad/s. Ein Ziel, das der Arm nicht erreicht, wird mit dem Grund abgelehnt (`Der Arm reicht nicht bis zum Ziel.`), ebenso eines zu nahe an einer Singularität (der gestreckte Arm des SCARA: `workspace.max_condition_number`, 25) und eine Bahn hindurch. Den Ellbogen des SCARA wählt `kinematics.elbow` ("right" oder "left"); der Arm hält den Zweig von `kinematics.home_joints` (Schulter, Ellbogen und Handgelenk wie dort).

### Sechsachsroboter auf einer Linearschiene

`arm-on-track` ist der Sechsachsroboter auf einem Schlitten von 80 kg, der 4 m auf einer Bodenschiene fährt, angetrieben
über Zahnstange und Ritzel von einem 1FK2105-4AF hinter einem Planetengetriebe i = 10: eine siebte Achse, die erste, in
Metern. Schiene und Arm sind eine Kette, der schwenkende Arm schiebt also an der Schiene, und die Beschleunigung der
Schiene belastet jedes Gelenk des Arms; die vier Führungswagen des Schlittens tragen das Gewicht des Arms und seine
Kippmomente, und `guide-load` und `guide-life` beurteilen den höchstbelasteten Wagen
([Mechanismen](mechanismen.md#ein-roboter-auf-einer-schiene)).

```bash
sim-cli verdicts arm-on-track
sim-cli verdicts arm-on-track --config crates/machine-joint-kit/config/arm-on-track-tool.toml
```

Der Standardzyklus greift bei 0,5 m links des Arms und legt bei 3,5 m rechts ab, der Arm schwenkt herum, während die
Schiene fährt, und leer zurück: 7,27 s, jede Prüfung besteht; der Motor der Schiene bei 17 % seines Spitzenmoments und
3334 1/min (Nenndrehzahl 3000, Grenze 6000), die Zähne der Zahnstange bei 581 ihrer 7672 N, der höchstbelastete Führungswagen bei 882 N
(3526 N für den Satz von vier, gegen 320 N je Wagen aus dem Gewicht allein). Im Werkzeugraum sind die Achsen die
Stellung der Schiene neben x, y, z, rx, ry, rz des Flanschs (`kinematics.tool_axes = ["j1", "x", ...]`): sieben Achsen
für sieben Gelenke, die Schiene vorgegeben und der Arm für die Lage gelöst, eine Gerade bewegt also Schiene und Flansch
zusammen gerade.

## Eine Presse, ein Rotationsmesser oder eine fliegende Säge auslegen

`machine-crank-cam` enthält die Kurbel- und Kurvenscheibenfälle eines Servo-Auslegungswerkzeugs
([Mechanismen](mechanismen.md#kurbel--und-kurvenmechanismen-machine-crank-cam)). Ihre mitgelieferten Zyklen sind gewöhnliche
Segmente; mit `cam.run = true` fährt jede ihre elektronische Kurvenscheibe, und ein Durchgang ist eine Leitwertperiode bei
voller Geschwindigkeit:

```text
$ sim-cli analyze slider-crank --set cam.run=true          # 30 Hübe je Minute
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation
1,2.000000,1.948341,0.812789,117.4063,0.1299,0.1767
$ sim-cli analyze rotary-knife --set cam.run=true          # Formate von 0,5 m bei 1 m/s
1,0.500000,2.746092,0.939393,151.7533,0.1836,0.2042
$ sim-cli analyze flying-saw --set cam.run=true            # Längen von 1,5 m bei 1 m/s
1,1.500000,4.348219,1.848413,176.3643,0.2903,0.4018
```

Alle drei bestehen jedes Urteil. Die höchste Motordrehzahl des Messers ist die der Handrechnung: zwischen den Schnitten
dreht die Walze auf einem Format von 0,5 m in der Mitte 15,17 rad/s (1 / R + 1,875 × (12,76 − 1 / R)), mal die 10 des
Getriebes. Die eigenen Prüfungen der Presse sind die Pleuelkraft (2,7 kN gegen 20 kN), die Querlast der Stößelführung und
die Last des Kurbellagers. Format, Bahngeschwindigkeit oder Hubzahl ändern und neu ansehen: `--set
knife.format_length_m=0.35` verlangt 26,6 rad/s von der Walze, mehr als ihre Achsgrenze von 20, und `run` und die App
sagen das (`limit-cam-speed`, mit Beschleunigung und Ruck). Eine eigene Pressenkurve gehört in `[[cam.segment]]` oder als
CSV aus Leit- und Folgewert (und Steigungen) in `cam.table_file`. In der App zeigt das Oszilloskop Lage und Kraft des
Stößels, die Pleuelkraft und die Trägheit an der Kurbel über dem Hub; der Schleppfehler ist der des Folgewerts gegen die
Kurvenscheibe.

Die Kniehebelpresse (`toggle-press`) ist die Kniehebelform: ihre Kurbel drückt das Knie zweier Hebel in Linie, und nahe
ihrem Totpunkt hält ein kleines Kurbelmoment eine große Stößelkraft. `sim-cli verdicts toggle-press` beurteilt neben
den Prüfungen des Motors die Presskraft gegen das Kraftvermögen in jeder Stellung (`press-capacity`: die Nennkraft von
20 kN, oder weniger, wo das Kurbelmoment über die Übersetzung dx/dq weniger gibt: 3976 N auf halbem Hub), die Kräfte der
Hebel und des Pleuels und die Auffederung des Gestells (`frame-deflection`, 0,23 mm unter den 11,5 kN des
mitgelieferten Teils gegen 0,4 mm). Die Umformkraft im Hub nach oben gelegt
(`--set 'process.distance_m=[0.02, 0.021, 0.022, 0.023]'`), und `press-capacity` und `motor-peak` verfehlen (1,88 und
26,4), mit ihnen der Strom des Antriebs, die Erwärmung des Motors und sein S1-Punkt, die Getriebespitze und die Lebensdauer seiner
Verzahnung und `settling-angle`: fern vom Totpunkt gibt der Mechanismus wenig Kraft, und die Kurbel bleibt 1,18 rad vor
ihrem Ziel stehen. Im Oszilloskop bleibt der Stößel 0,23 mm über dem unteren Totpunkt stehen
(`ram.height`, die Auffederung des Gestells, `effects.frame_stretch`), und in der Rast im Totpunkt bleibt die Presskraft,
während das Moment des Motors fast auf nichts fällt.

`toggle-press-screw` ist dieselbe Presse mit dem Knie auf der Mutter eines Kugelgewindetriebs: kein Getriebe, und neben
den Prüfungen der Presse die der Spindel (`screw-speed`, `screw-buckling`, `screw-static`, `screw-dn`, `screw-life`). Die
Kraft wächst ebenso zum Totpunkt hin: die 15 N m des Motors geben 5457 N am Stößel, wenn er 55 mm oben steht, und die
Nennkraft von 20 kN ab 6,5 mm.

## Einen Hexapod oder einen Seilroboter auslegen

Zwei Parallelkinematiken mit allgemein gehaltenen Maßen und Siemens-Motoren 1FK2105-4AF an S210-Antrieben (jeder andere
Wert eine Schätzung, mit Grenzen); siehe [Mechanismen](mechanismen.md#parallelkinematiken-hexapod-und-seilroboter) und
die [Konfigurationsreferenz](../config-reference.md#hexapod).

`hexapod` ist eine Stewart-Gough-Plattform von 25 kg (bis zu 30 kg darauf) auf sechs elektrischen Zylindern, jeder ein
Kugelgewindetrieb 25 x 10 an einem eigenen Motor. Die Werkzeuglage ist x, y, z (m) und die Lage der Plattform rx, ry, rz
(rad, ein Drehvektor); der Zyklus verschiebt, kippt und dreht die Plattform und zurück.

```text
$ sim-cli analyze hexapod
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,...
1,1.294000,1.135856,0.339225,109.7811,0.0758,...
3,1.294000,1.354113,0.537614,160.9327,0.0905,...
$ sim-cli verdicts hexapod
settling,,0.000001528,0.00005000,ok,m,fixed,
screw-buckling,3,394.9,206997,ok,N,estimate,
...
```

Alle Prüfungen bestehen. Die Kraft jedes Beins (`joint.<i>.force`) wird gegen Knicklast und statische Tragzahl seiner
Spindel geprüft; ein Ziel wird abgelehnt, wo ein Bein seinen Hub verließe, an einem Gelenk steiler als 40° stünde oder
nahe einer Singularität (`workspace.max_condition_number`; die Arbeitsraumkarte zeigt die Konditionszahl). Der
Drehzahlregler hat 0,32 N m s/rad: mit 0,1 kommt die Plattform in den Verweilzeiten 5,1 µm
neben dem Ziel zur Ruhe, gegen 1,5 µm mit 0,32.

`hexapod-rotary` ist die andere Bauart eines Hexapods, eine Bewegungsplattform auf sechs Kurbeln (6-RSS): sechs
1FT2104-5AF mit Planetengetrieben SP100 50:1 auf der Basis, jeder dreht eine Kurbel von 200 mm, jede Kurbel über eine
Stange von 550 mm mit einem Kugelgelenk an beiden Enden mit der Plattform verbunden; eine Plattform von 35 kg mit einem
Sitz samt Insasse, 80 kg, 300 mm über den Plattformgelenken. Ihr Zyklus hebt die Plattform, verschiebt sie dann längs und quer,
rollt, nickt und giert sie, jeweils aus der Lage davor, und bringt sie waagrecht zurück.

```text
$ sim-cli verdicts hexapod-rotary
...
gearbox-peak,3,129.3,347.0,ok,N m,catalogue,
...
settling,,0.0002871,0.001000,ok,m,chosen,
...
crank-dead-centre,1,0.4376,1.222,ok,rad,chosen,
...
platform-ball-joint,1,0.5734,0.6981,ok,rad,chosen,
...
rod-buckling,4,680.9,3530,ok,N,estimate,
...
singularity,,3.589,15.00,ok,1,chosen,
...
```

Alle Prüfungen bestehen. Außer denen der Motoren und Getriebe wird jedes Bein geprüft auf den Abstand seiner Kurbel vom
Totpunkt (`crank-dead-centre`: der Winkel der Stange zur Tangente der Kurbel gegen 90° weniger
`ratings.crank_dead_centre_margin_deg`, denn der Hebelarm des Motors fällt mit seinem Kosinus), das Knicken seiner Stange
(`rod-buckling`: die Druckkraft gegen die Euler-Last des Rohrs aus `[rod]` durch ihre Sicherheit) und die Winkel beider
Kugelgelenke. Ein Ziel wird abgelehnt, wo eine Stange nicht hinreicht, eine Kurbel ihrem Totpunkt näher käme als
`workspace.min_dead_centre_margin_deg`, ein Kugelgelenk seinen Winkel verließe, zwei Stangen sich näher kämen als
`workspace.min_rod_clearance_m` oder nahe einer Singularität. `crank.branch` wählt die Lage der Kurbeln (`"out"` oder
`"in"`) einmal für alle Beine.
Im Zyklus nutzen die Motoren höchstens 36 % ihrer Momentenkennlinie, die Getriebe sehen höchstens 129 ihrer 347 N m (T2B; Nennmoment T2N 277 N m),
die Kurbeln bleiben mindestens 65° von ihren Totpunkten, die Stangen tragen höchstens 681 N gegen die 3530 N, die ihr
Knicken erlaubt, und die Plattform beruhigt sich auf 0,29 mm: vieles davon ist die Verdrehung und das Spiel der Getriebe
unter dem Gewicht des Sitzes, die die Geber der Motoren nicht sehen. Die Drehzahlregler haben
0,09 N m s/rad und 50 ms Nachstellzeit (49,9° und 12,3 dB in der waagrechten Lage, 41,2° und 10,7 dB ohne Reibung und ohne
das Schleppmoment der Getriebe, dann mindestens 41,0° über die Lagen, an denen der Zyklus hält; 0,12 lässt an der
ungünstigsten davon 34,4°; mit 30 ms schwingt sie auf 0,50 mm ein statt auf 0,29, 27. Dezember 2026).

`cable-planar` hängt einen Schlitten von 3 kg (bis zu 2 kg darauf) in einer senkrechten Ebene an 4 Seile,
`cable-spatial` eine Plattform von 4 kg (bis zu 4 kg) mit sechs Freiheitsgraden an 8; jedes Seil läuft über eine
schwenkbare Umlenkrolle auf eine Winde hinter einem Planetengetriebe 5:1. Die Seilkräfte gibt ein kleines QP, die
nächsten an der Vorspannung (`cable.reference_tension_n`), die die Plattform im Band von `cable.min_tension_n` bis zur
Bruchlast durch die Sicherheit tragen:

```text
$ sim-cli verdicts cable-planar
settling,,0.0001370,0.0003000,ok,m,chosen,
cable-max-tension,2,186.6,400.0,ok,N,estimate,
cable-min-tension,2,0,0,ok,N,fixed,
...
$ sim-cli modes cable-planar
position,mode1_hz,mode1_damping,mode2_hz,mode2_damping
-0.600000,26.2007,0.04929,31.8525,0.06000
...
```

Alle Prüfungen bestehen bei beiden. `cable-min-tension` fällt durch, wenn ein Seil zu irgendeinem Zeitpunkt unter die
kleinste Kraft fiel (der Wert: um wie viel); mit 60 N Vorspannung wurde das linke untere Seil des ebenen Roboters
schlaff, während der Schlitten mit 10 m/s² nach rechts oben beschleunigte, was 120 N verhindern. Ein Ziel, an dem keine
Seilkräfte im Band die Plattform mit Nutzlast halten, wird als außerhalb des kraftfähigen Arbeitsraums abgelehnt. Die
Seile dehnen sich mit EA / l, daher ändern sich Steifigkeit und Eigenfrequenzen über den Arbeitsraum (`sim-cli modes`):
24,6 Hz in der Mitte des ebenen Roboters. Die Seile des räumlichen laufen von Ecke zu Ecke und halten wenig Moment:
schon Drehungen von 0,04 rad bringen einige an die Obergrenze des Bands. Darum darf er sich um 0,035 rad drehen (an der
Obergrenze hätten die Haltebremsen der Motoren keine Reserve, `brake-reserve`). Seine Plattform steht in den
Verweilzeiten bis zu 0,52 mrad neben ihrer Orientierung (`settling-angle`, gegen 2 mrad; ihre Lage 0,03 mm daneben,
gegen 1 mm).

## Einen Tripod auslegen

`tripod` ist ein 3-RPS-Schwenktisch: eine Plattform von 20 kg mit 40 kg außermittig darauf (0,05 m seitlich, 0,1 m
hoch) auf drei elektrischen Zylindern, jeder ein Kugelgewindetrieb Hiwin 20-10K3-FDC an einem Siemens 1FK2104-4AF mit
S210, ein Drehzapfen an der Basis und ein Kugelgelenk an der Plattform (siehe [Mechanismen](mechanismen.md#tripod) und
die [Konfigurationsreferenz](../config-reference.md#tripod)). Die Werkzeuglage ist z (m) mit den Neigungen rx, ry (rad);
Verschiebung der Plattform in x, y und ihre Drehung um die Normale folgen aus den Beinen und werden ausgegeben
(`platform.x`, `platform.y`, `platform.turn`, `platform.pose_error`). Der Zyklus neigt mit dem Teil auf dem Tisch um x, um y
angehoben und um beide abgesenkt und fährt ohne es zurück waagrecht:

```text
$ sim-cli verdicts tripod
motor-peak,1,0.1997,1.000,ok,1,derived,
...
tripod-leg-force,1,387.2,1500,ok,N,estimate,
tripod-leg-stroke,2,0.05161,0.1000,ok,m,chosen,
tripod-revolute-angle,2,0.2100,0.5236,ok,rad,chosen,
tripod-cone-angle,2,0.3762,0.6109,ok,rad,chosen,
tripod-parasitic,,0.002872,0.005000,ok,m,chosen,
```

Alle Prüfungen bestehen; die Motoren sind zu einem Fünftel ihres Spitzenmoments genutzt und werden 8 K warm, ausgelegt
für schwerere Last oder schnellere Neigungen. Neben den Prüfungen der Spindeln wird die Kraft jedes Beins gegen die
1500 N des Zylinders geprüft, sein Auszug gegen seinen Hub, sein Schwenkwinkel am Zapfen und sein Kegelwinkel am
Kugelgelenk gegen 30° und 35°; `tripod-parasitic` prüft den größten Abstand eines Punkts des Gelenkkreises von dort,
wohin ihn eine reine Neigung brächte, 2,9 mm gegen die 5 mm von `ratings.parasitic_tolerance_m` (ohne den Schlüssel
wird nichts geprüft). Ein Ziel wird abgelehnt, wo ein Bein seinen Hub oder ein Gelenk seinen Bereich verließe, oder
nahe einer Singularität (`workspace.max_condition_number`; waagrecht ist die Konditionszahl √2). Die Drehzahlregler
(`sim-cli margins tripod`) halten mit einer Verstärkung von 0,03 N m s/rad mindestens 57,6° und 19,1 dB, über die Grenzen (`--bands`) 48,9° und 18,4 dB.

## Einen Schrittmotor oder einen Asynchronmotor auslegen

`motor.kind` setzt einen anderen Motor hinter den Antrieb (siehe [Modellreferenz](modellreferenz.md#schrittmotor) und
[Konfigurationsreferenz](../config-reference.md#motor-kinds)); ohne den Schlüssel behält jede Maschine ihren Servomotor.
Drei Maschinendateien zeigen sie, mit [estimate]-Werten, wo der Katalog keine hat:

```text
$ sim-cli verdicts --machine-file machines/stepper-axis.toml
$ sim-cli verdicts --machine-file machines/stepper-servo-axis.toml
$ sim-cli verdicts --machine-file machines/induction-lift.toml
$ sim-cli verdicts --machine-file machines/induction-lift.toml --set geometry.incline_deg=0 --set 'drive.induction_control="vf"'
```

**Eine Riemenachse mit Schrittmotor.** Ein NEMA-23-Schrittmotor (1,26 N m Haltemoment bei 2,8 A je Phase, 0,9 Ω, 2,5 mH,
50 Rotorzähne) direkt auf einer Riemenscheibe von 16 mm, 48 V, 16 Mikroschritte, der Antrieb auf 3,5 A eingestellt
(`drive.stepper_current_a`, 88 % des Nennstroms: Haltemoment 1,11 N m). Der Antrieb arbeitet ohne Rückführung: Er zählt den
Sollwert in Mikroschritten und stellt den Stromzeiger dorthin, und der Läufer folgt an der „magnetischen Feder“ des
Haltemoments. Drei Prüfungen legen ihn aus:

- `stepper-synchronism`: der größte Lastwinkel im Zyklus gegen den Kippwinkel, 90° elektrisch. Der mitgelieferte Zyklus
  erreicht 0,45 rad (26°). Ein Läufer, der außer Tritt fällt, hat seine Lage endgültig verloren (der Antrieb weiß es nicht):
  Der Wert liegt dann über π. Mit `--set mass.payload_kg=25` verlangen die 5 m/s² allein 2,08 N m von den 1,11 N m, und
  die Prüfung schlägt fehl.
- `motor-peak`: das Moment gegen die Kippmomentkennlinie, das Haltemoment bis zur Eckdrehzahl, hier 85 rad/s
  ((R I + k_E ω)² + (N ω L I)² = U²), darüber fallend: 47 % im mitgelieferten Zyklus. Das Drehmoment-Drehzahl-Diagramm
  zeigt die Kennlinie.
- `motor-thermal`: Ein Schrittmotor führt seinen Strom auch im Stillstand; die Wicklung erreicht 59 K von ihren 80 K. Mit
  den vollen 3,96 A läge sie bei ihrer Bemessungserwärmung. `effects.standstill_current_reduction` senkt den Strom, sobald
  der Motor `drive.standstill_delay_s` lang steht: beim halben Strom ein Viertel der Wärme und das halbe Haltemoment.

Die S1-Prüfung von Siemens (`motor-s1`) gilt für Servomotoren und entfällt. Im Oszilloskop zeigt die Motordrehzahl das
Nachschwingen des Läufers an seiner Feder nach jeder Bewegung (hier etwa 60 Hz, sqrt(N T_halt / J) / 2π mit der
Trägheit der Last) und der Schleppfehler den Lastwinkel am Motor: die wahre Lage gegen die gezählte.

**Dieselbe Achse geregelt.** `machines/stepper-servo-axis.toml` gibt der Achse einen Schrittmotor mit Geber und einen
feldorientierten Antrieb (`drive.stepper_control = "closed_loop"`), den EMMT-ST-57-M von Festo aus dem Katalog. Der
Antrieb stellt nur den Strom ein, den das Moment braucht, und regelt Drehzahl und Lage wie ein Servoantrieb. Der Motor
kann deshalb nicht außer Tritt fallen: Die Achse fährt dreimal so schnell und beschleunigt dreimal so stark, wird 4 K
statt 59 K warm und steht höchstens 0,05 mm neben ihrem Ziel. Der Lastwinkel wird nicht geprüft; an seiner Stelle verlangt
`stepper-torque-reserve`, dass ein Anteil der Drehmoment-Drehzahl-Kennlinie frei bleibt (`ratings.stepper_torque_reserve`,
20 %), hier 44 %. Mit 12 kg bleibt nichts übrig: Die Prüfung schlägt fehl, mit ihr `motor-peak` und
`settling` (6,5 mm daneben in der Verweilzeit), die Achse eilt aber nur nach und kommt zu ihrem Ziel zurück, ohne Schritte zu verlieren.
Mit `effects.field_weakening` dreht der Motor über 2600 min⁻¹ hinaus, nach der zweiten Kurve des Herstellers mit
Feldschwächung. Der Drehzahlregler ist mit `sim-cli margins --machine-file machines/stepper-servo-axis.toml` eingestellt.

**Ein Hubwerk mit Asynchronmotor.** Ein vierpoliger Motor mit 1,5 kW, 400 V, 50 Hz (1440 min⁻¹, 10 N m) über ein Getriebe
10 an einem senkrechten Riemenhubwerk mit 50 kg, feldorientiert (`drive.induction_control = "foc"`) unter dem Drehzahl-
und Lageregler des Antriebs. Seine Drehmoment-Drehzahl-Kennlinie ist die Kippmomentkennlinie seines Ersatzschaltbilds
(27,1 N m bei Bemessungsspannung) und die Stromgrenze des Umrichters; die Kupferverluste von Ständer und Läufer erwärmen
ihn. Er besteht jede Prüfung: 27 % der Kennlinie, 22,3 K, 0,1 mm neben dem Ziel in den Verweilzeiten gegen erlaubte
0,5 mm. Flach gelegt und mit U/f betrieben (dritter Befehl) folgt der Umrichter der Plandrehzahl ohne Rückführung, mit
Schlupfkompensation, und der Schlitten hält etwa 8 mm neben seinen Zielen: U/f kennt keine Lage. Die Daten des Motors
sind das Typenschild (`rated_voltage_v`, `rated_frequency_hz`, `drive.rated_speed_rad_s` für den Bemessungsschlupf) und
das Ersatzschaltbild (`resistance_ohm`, `rotor_resistance_ohm`, `magnetizing_inductance_h`, die beiden Streuungen);
manche Hersteller veröffentlichen es für eine Baureihe, sonst muss es geschätzt werden (die Dateien sagen, welche Werte,
und begrenzen sie).

**Ein Katalogmotor in beiden.** `--motor` benennt dort einen Schrittmotor von Festo oder einen Asynchronmotor von Siemens,
und `search` probiert alle an dem Zyklus (ein Schrittmotor mit 5,4 A braucht einen größeren Antrieb als die 4,2 A der
Datei, sonst fällt `drive-current` durch):

```text
$ sim-cli verdicts --machine-file machines/stepper-axis.toml --motor EMMT-ST-57-M --set ratings.drive_rated_current_a=6
$ sim-cli search --machine-file machines/induction-lift.toml
```

Beim EMMT-ST nimmt die Prüfung des Kippmoments die Drehmomentkurve von Festo. Für den 1LE1003 druckt Siemens kein
Ersatzschaltbild: Es ist aus dem Typenschild berechnet und als Schätzung gekennzeichnet (siehe
[den Katalog](../catalogue.md#couplings-brakes-pinions-valves-and-the-rest), englisch).

## Eine pneumatische Achse neben einer Servoachse auslegen

Bestückautomaten heben oft mit einem Pneumatikzylinder, während Servoachsen verfahren. Eine Maschinendatei fügt ihn mit
einem Knoten `[[machine.cylinder]]` und einer Tabelle seiner Werte hinzu (Kolben, Stange, Hub, bewegte Masse,
Totvolumen, Versorgungsdruck, C und b nach ISO 6358 von Ventil und Schlauch, die Abluftdrosseln, die Dämpfung, die
Dichtungen; Schlüssel in [config-reference.md](../config-reference.md#a-machine-files-pneumatic-cylinders)). Der Zyklus
schaltet sein Ventil und wartet auf seine Endlagensensoren:

```toml
[[cycle.segment]]
target = [0.1]          # X zum Aufnehmen
dwell_s = 0.05          # gezählt, sobald der Sensor meldet
payload = false
valves = { z = "extend" }
wait = ["z.extended"]
```

`machines/pneumatic-axis.toml` ist eine Servo-X mit einem Festo DSBC-32-100 als Z, der vom Schlitten nach unten hängt:

```text
$ sim-cli verdicts --machine-file machines/pneumatic-axis.toml
$ sim-cli run --machine-file machines/pneumatic-axis.toml --cycle --time 5 --out z.csv
```

Die Prüfurteile bewerten den Zylinder neben dem Motor: `cushion-energy` (die Bewegungsenergie beim Eintritt in die
Dämpfung, hier 0,012 bis 0,029 J, gegen die zulässigen 0,4 J des Zylinders) und `load-factor` (wogegen er arbeitet,
geteilt durch seine theoretische Kraft beim Versorgungsdruck, 0,024 gegen die übliche Grenze 0,7). Die Signale
`cylinder.z.*` enthalten Stellung und Geschwindigkeit des Kolbens, Drücke und Temperaturen beider Kammern, den
Ventilschieber und die Endlagensensoren, die letzten Hubzeiten (0,55 s aus, 0,65 s ein), die Geschwindigkeit beim
Eintritt in die Dämpfung und am Anschlag, Rückprall und Einschwingen, die Luft je Doppelhub (1,10 Normliter) und ihre
Energie am Kompressor (474 J bei 0,12 kWh/m³). Die Ausfahrgeschwindigkeit stellt die Abluftdrossel der Stangenseite
ein: gesperrt läuft der Kolben mit C p0 / A2 (hier 0,216 m/s), wie groß die Last auch ist. In der Dämpfung stellt die
Dämpfungsschraube die Geschwindigkeit ebenso ein (0,05 l/(s bar): 0,072 m/s). Ein Zylinder, dessen Totvolumen für den
Schritt zu klein ist, wird mit `error-cylinder-unstable` abgelehnt; die Meldung nennt die Rate und den Teilschritt, den
er braucht (`sim.substeps`).

Festo druckt für kein VUVG-Ventil C und b; die des ausgelieferten Ventils sind aus seinem Normalnenndurchfluss
geschätzt. Ein VUVS-L oder MPYE mit Namen (`--valve VUVS-L20-M52-MD-G18-F7`) bringt gedruckte Werte mit; mit dem MPYE
wird das Ventil ein Proportionalventil. Die bewegte Masse gehört in die des Schlittens; ein Zylinder, der längs der
Achse liegt, die ihn trägt, drückt diese zurück.

**Eine pneumatische Achse, die überall anhält.** Mit Proportionalventil und Lageregler ist der Zylinder eine Achse des
Werkzeugs. `machines/servo-pneumatic-axis.toml` hat eine: `tool_axis = true` im Knoten `[[machine.cylinder]]`, Ziele mit
zwei Zahlen (`target = [0.1, 0.04]`) und die Werte des Reglers in `[cylinder_z]`.

```text
$ sim-cli verdicts --machine-file machines/servo-pneumatic-axis.toml
$ sim-cli verdicts --machine-file machines/servo-pneumatic-axis.toml --set cylinder_z.loop_damping=1.5
```

Vier Prüfurteile bewerten sie: wie weit sie hinter ihrem Sollwert liegt (`cylinder-following`), wie genau sie auf ihm ruht
(`cylinder-accuracy`), wie viel vom Ventil sie braucht (`cylinder-valve`) und ob der Regelkreis mit Reserve stabil ist
(`cylinder-stability`: höchstens 2; 1000 heißt instabil, wie in der zweiten Zeile). Zum Einstellen zuerst `loop_damping`
erhöhen, dann `loop_frequency_hz`, solange `cylinder-stability` unter 2 bleibt. Reicht das nicht, hilft ein schnelleres
Ventil (`valve_bandwidth_hz`), ein größerer Kolben oder mehr Masse. In Ruhe sind einige Zehntelmillimeter zu erwarten,
nicht die Hundertstel einer Servospindel.

**Eine hydraulische Achse.** Dasselbe mit Öl: `medium = "oil"` in der Tabelle des Zylinders, wie in `machines/hydraulic-axis.toml` (in der
App: Neue Maschine, „Zahnstangenachse mit hydraulischem Hub, der überall anhält“).

```text
$ sim-cli verdicts --machine-file machines/hydraulic-axis.toml
$ sim-cli verdicts --machine-file machines/hydraulic-axis.toml --set cylinder_z.valve_rod_share=1 --set cylinder_z.valve_flow_l_min=12
```

Fünf weitere Prüfurteile bewerten die Hydraulik: den Druck in den Kammern (`cylinder-pressure`), die Kolbengeschwindigkeit
(`cylinder-speed`), die Versorgung (`cylinder-supply`), Unterdruck durch eine ziehende Last (`cylinder-suction`, das die zweite Zeile
wie `cylinder-valve` nicht besteht: ein kleines Ventil mit gleichen Kanten an einem Zylinder mit ungleichen Flächen) und das Knicken der Stange
(`cylinder-buckling`). Zum Einstellen `loop_frequency_hz` unter etwa einem Fünftel der Spur `cylinder.z.natural_frequency` halten und
ein Ventil wählen, dessen `valve_bandwidth_hz` mindestens das Dreifache dieser Frequenz ist.

## Mit einer Kraft pressen oder auf einen Anschlag fahren

Ein Werkstück auf einer Achse ist ein `[contact]`, die Regelung der Kraft `[force_control]`. Ein Abschnitt presst dann nach seiner
Ankunft, oder er endet dort, wo er auf einen Anschlag trifft:

```toml
[contact]
axis = "x"
direction = 1                 # das Werkzeug fährt zu größerem x hinein
position_m = 0.5
stiffness_n_per_m = 1.0e6     # [estimate]
damping_ns_per_m = 1000.0     # [estimate]

[force_control]
source = "sensor"             # oder "current": ohne Sensor, mit dem Fehler der Reibung
gain_m_per_ns = 2.0e-5
sensor_delay_s = 0.002
sensor_noise_n = 0.5
tolerance_n = 5.0

[[cycle.segment]]
target = [0.499]
dwell_s = 0.0
payload = true
press = { force_n = 200.0, approach_m_s = 0.02, max_travel_m = 0.01, hold_s = 0.5 }

[[cycle.segment]]             # mit 20 % des Spitzenmoments auf den Anschlag
target = [0.6]
dwell_s = 0.3
payload = true
torque_limit = 0.2
until = "contact"
contact_error_m = 0.002
```

`verdicts` beurteilt dann die Kraft am Ende (`press-force`), den Weg bis dahin oder bis zum Anschlag (`press-travel`) und, mit
`ratings.press_max_overshoot` und `ratings.press_min_phase_margin_deg`, das Überschwingen und wie weit die Regelung am steifsten
Werkstück aus `[bounds]` vom Schwingen entfernt ist. `sim-cli why` zeigt die Zeit, die das Pressen braucht. Das Signal heißt
`contact.force`. Ein steifes Werkstück braucht eine kleine Verstärkung: Die Zeitkonstante ist 1/(Verstärkung · Steifigkeit), hier
50 ms. Was das Modell weglässt, steht unter [Pressing and fixed stops](modellreferenz.md#pressen-und-festanschläge).

## Einen offenen Becher tragen, ohne zu verschütten

```toml
[payload.liquid]
shape = "cylinder"            # oder "box" mit size_m = [x, y]
radius_m = 0.05
fill_m = 0.1
freeboard_m = 0.015           # von der Flüssigkeit bis zum Rand
density_kg_m3 = 1000.0
damping = 0.01                # [estimate]
shape_moves = true            # der Eingangsformer beruhigt die Flüssigkeit
```

`verdicts` beurteilt dann die höchste Welle am Rand (`liquid-spill`). Ein Becher von 100 mm, 100 mm hoch mit Wasser gefüllt, schwingt mit
3,0 Hz: Eine Fahrt, die mit 1,8 m/s² anläuft, treibt die Welle 16 mm hoch, dieselbe darauf geformte Fahrt 9 mm. Das kostet Zeit: Die
geformte Fahrt dauert bis zu einer Schwingung länger. Die Nutzlast muss die Flüssigkeit enthalten. Die Flüssigkeit drückt auch auf die Maschine zurück; ihr Schwingen steckt in den Momenten der Motoren. Wo das endet, steht unter
[Liquids](modellreferenz.md#flüssigkeiten): Wellen über einem Zehntel der Gefäßbreite gelten nie als sicher.

## Einen Wickler auslegen

`winder` ist eine Bahnanlage: ein Abwickler, ein Tänzer, ein Aufwickler, beide Wickel zentral angetrieben (Einzelheiten
in [Mechanismen](mechanismen.md#auf--und-abwickler-mit-tänzer-machine-winder)). Seine Achse ist die Bahnposition in
Metern Bahn; der ausgelieferte Lauf sind 3 m am Anfang des Wickels, bis 2 m/s und zurück auf null, und wieder zurück.
Ein Lauf nimmt Meter eines Wickels von 1286 m, während sich die Last der Motoren mit dem Wickel ändert: die Drehzahl ist
am Kern am höchsten, das Moment beim vollen Wickel, die Trägheit wächst mit r⁴. Darum beurteilt der Wickler neben den
Prüfungen der Motoren beide Enden des Wickels:

```text
$ sim-cli verdicts winder
check,motor,value,limit,result,unit,source,note
...
web-tension,,102.6,250.0,ok,N,chosen,
web-slack,,0.3106,1.000,ok,1,chosen,
dancer-travel,,0.000008372,0.04000,ok,m,chosen,
inertia-ratio,unwind,8.579,15.00,ok,1,chosen,
torque-at-full-roll,unwind,4.124,18.00,ok,N m,catalogue,
torque-at-core,unwind,1.322,18.00,ok,N m,catalogue,
speed-at-core,unwind,311.1,471.1,ok,rad/s,derived,
tension-torque-at-full-roll,unwind,2.204,5.400,ok,N m,catalogue,
...
```

`web-tension` und `web-slack` sind der höchste Bahnzug gegen das, was die Bahn tragen darf, und der niedrigste gegen
ihren Mindestzug (der Mindestzug über dem niedrigsten: über 1 schlägt fehl); `dancer-travel` der größte Weg des Tänzers
gegen seinen Platz. Je Motor: das Trägheitsverhältnis beim vollen Wickel (die Trägheit des Wickels am Motor über Läufer
und Getriebe), das Motormoment beim vollen Wickel und am Kern für die Bahngeschwindigkeit, Beschleunigung und den
Bahnzug jedes Augenblicks des Zyklus, die Motordrehzahl am Kern und das Moment des Bahnzugs beim vollen Wickel gegen das
Bemessungsmoment. Zuerst das Trägheitsverhältnis lesen: hier entscheidet es, nicht das Moment, über den Motor (ein
kleinerer 1FK2 hat das Moment, und beim vollen Wickel das 24-fache seiner Trägheit).

Was man ändert: `web.tension_n` und `web.taper` (der Zug am Kern und wie er zum großen Wickel hin fällt),
`axis.web.max_velocity_m_s` und `max_acceleration_m_s2` (die Bahn), `roll.core_radius_m` und `full_radius_m`, die
`thickness_m`, `width_m` und `density_kg_m3` der Bahn, `gearbox.ratio` (Drehzahl am Kern gegen Moment und Trägheit beim
vollen Wickel) und `roll.run_from_m`, um den Zyklus an anderer Stelle des Wickels zu fahren. Ein Not-Halt:
`sim-cli stop winder --category 2` bremst die Bahn entlang ihres Wegs und hält ihren Zug; ein Halt der Kategorie 1 bremst
jeden Motor an seiner eigenen Rampe, was die Wickel dort auseinanderlaufen lässt, wo ihre Radien verschieden sind, und
die Bahn überlastet.

## Eine Bahn fahren und den Bahnfehler ablesen

Eine Bahndatei hat ein Stück je Zeile. Die Bahn beginnt dort, wo die Maschine steht (`start.pose`).

```text
# line, arc, line from the start pose (0.1, 0.35)
line,0.5,0.35
arc,0.6,0.25,0.5,0.25,cw
line,0.6,0.05
```

| Zeile | Bedeutung |
| --- | --- |
| `line,a,b` | Gerade zu diesem Punkt: eine Position je Achse, in Metern |
| `arc,a,b,ca,cb,cw` oder `ccw` | Auf einem Kreis um den Mittelpunkt (ca, cb) zum Punkt (a, b). `cw` (im Uhrzeigersinn) und `ccw` (gegen den Uhrzeigersinn) gelten mit der ersten Achse nach rechts und der zweiten nach oben |
| `spline,a,b` | Auf einer glatten Kurve durch diesen Punkt. Aufeinanderfolgende Zeilen mit `spline` bilden eine Kurve, ein Stützpunkt je Zeile |
| `line,x,y,z`, `spline,x,y,z`, `arc,x,y,z,cx,cy,cz,cw` oder `ccw` | Dasselbe an einer Maschine mit drei Achsen (dem Delta). Ein Kreisbogen liegt in der Ebene aus Anfang, Ende und Mittelpunkt, und `cw`/`ccw` gelten von der Seite dieser Ebene aus gesehen, zu der ihre Normale zeigt, nach oben genommen (+z), bei einer senkrechten Ebene zum Betrachter hin (−y), bei der y-z-Ebene von +x. Eine halbe oder volle Umdrehung lässt die Ebene offen und wird abgelehnt. Übergangskurven (`profile.path_tolerance_m`) liegen in der Ebene des Kreisbogens, an den sie anschließen; zwei Kreisbögen, die in verschiedenen Ebenen aufeinandertreffen, behalten ihre Stoßstelle, und eine Gerade muss auf 1 nm in der Ebene ihres Kreisbogens liegen (schreiben Sie die Zahlen mit allen Stellen) |
| leer oder mit `#` beginnend | Wird übersprungen |

Ein Kreisbogen, dessen Ende der Endpunkt des Stücks vor ihm ist (dieselben Zahlen, auf einen Nanometer), ist ein Vollkreis. Jeder andere Kreisbogen dreht von diesem Punkt bis zu seinem eigenen Ende, wie kurz auch immer: Ein Bogen von 80 µm ist ein Bogen von 80 µm. Das angegebene Ende muss auf dem Kreis um den Mittelpunkt durch den Endpunkt des Stücks davor liegen, auf 10 µm genau. Der Kreisbogen wird von dort gelegt, wo die Bahn wirklich steht, und behält den Radius, den er dort hat. Er endet also um den Unterschied der beiden Radien neben seinem angegebenen Ende. Über Kreisbögen, die um denselben Mittelpunkt aufeinander folgen, summieren sich diese Abstände, wenn jedes angegebene Ende weiter außen liegt als das vorige: Vier Kreisbögen, jeder 9 µm weiter außen, enden 36 µm neben dem letzten angegebenen Ende. Endet die Bahn neben einem angegebenen Ende, ist der größte dieser Abstände Teil der Abweichung, die der Planer meldet (`Die geplante Bahn liegt ...`, siehe unten, und „Geplante Bahn neben der vorgegebenen“ in der App). Die Befehlszeile meldet sie ab 0,05 µm, dem Kleinsten, das sie anzeigen kann.

Das erste Stück hat keinen Punkt vor sich. Eine Bahn beginnt am Sollwert der stehenden Maschine, den Riemendehnung und Getriebeverdrehung bis zu 0,1 mm neben die Startpose legen (einige hundertstel Millimeter beim voreingestellten Portal). Ein Kreisbogen als erstes Stück wird deshalb an dem Ort gemessen, an dem die Maschine steht: Sein Ende darf 0,1 mm neben dem Kreis durch diesen Ort liegen, und es muss mindestens 1 mm von diesem Ort entfernt sein. Näher lässt sich ein Vollkreis nicht von einem kurzen Kreisbogen unterscheiden; deshalb wird keiner von beiden geraten und die Bahn abgelehnt (`Die Bahn beginnt mit einem Kreisbogen, der näher als 1 mm an dem Ort endet, an dem die Maschine steht. ...`). Soll eine Bahn mit einem Vollkreis oder mit einem kürzeren Kreisbogen beginnen, geben Sie den Anfang zuerst mit einer `line` zur Startpose an; der Kreisbogen wird dann an diesem Punkt gemessen. Kreisbögen brauchen eine Maschine mit zwei Achsen, oder mit drei (in einer Ebene: Anfang, Ende und Mittelpunkt; `arc,x,y,z,cx,cy,cz,cw`), oder mit mehr: Dann liegt der Kreisbogen auf den ersten drei, und die übrigen Achsen laufen gleichmäßig mit dem Weg mit (`arc,x,y,z,c,cx,cy,cz,cw` am SCARA oder am D4, sechs Positionen und der Mittelpunkt am Arm im Werkzeugraum). Beim Delta kann der Sollwert der stehenden Maschine bis zu 0,7 mm von der Startpose entfernt sein (`Machine::setpoint_slack`: was Verdrehung und Spiel seiner Getriebe unter dem Gewicht der Plattform irgendwo im Arbeitsraum nachgeben können, aus Steifigkeit, Spiel und Massen berechnet; in Ruhe an der voreingestellten Startpose steht die Simulation 0,2 mm daneben), und das Ende eines ersten Kreisbogens darf so weit neben dem Kreis liegen. Dieser Spielraum gilt nur dort, wo die Bahn beginnt: Eine Pose, die weiter als er vom Anfang entfernt ist, muss im Verfahrbereich liegen (auf einer Achse, deren Anfang jenseits eines Endes liegt, nicht weiter jenseits als der Anfang), so dass eine Bahn nicht über den Bereich hinaus fährt, wo eine Bewegung dorthin abgelehnt wird.

Ein Spline läuft durch alle seine Stützpunkte, ohne Sprung in Position, Richtung oder Krümmung an einem Stützpunkt (ein kubischer Spline über dem geraden Abstand zwischen den Punkten). Er verlässt die Gerade oder den Kreisbogen vor ihm in der Richtung dieses Stücks und endet in der Richtung, mit der die Gerade oder der Kreisbogen nach ihm beginnt. An einem Ende der Bahn, oder wo keine Gerade und kein Kreisbogen anschließt, endet er ohne Krümmung. Splines brauchen eine Maschine mit zwei bis sechs Achsen. Stützpunkte und Richtungen, bei denen die Kurve auf der Stelle umkehren müsste, werden abgelehnt (`Die Bahn lässt sich nicht auslegen: ...`).

Ein Spline kann über seine Stützpunkte hinausschwingen: Zwischen ihnen baucht die Kurve nach außen aus, umso mehr, je schärfer sie abbiegen muss. Eine Kurve, die den Verfahrbereich verlässt, obwohl alle Stützpunkte darin liegen, wird abgelehnt (`Die Bahn verlässt den Verfahrbereich. ...`). Abhilfe: die Stützpunkte nach innen rücken oder dort, wo sie ausbaucht, einen ergänzen.

```text
$ sim-cli analyze t-gantry --path corner.path
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,...,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,dwell_error_peak_m,...
a,2.128000,0.771157,...,1.782e-4,1.028e-4,1.951e-4,0.000e0,...

$ sim-cli analyze t-gantry --path corner.path --time-optimal
a,1.658000,1.059488,...,396.0884,0.2928,0.2827,124.63,...
```

Bei einer Bahn ist `cycle_s` die geplante Dauer plus 0,3 s Ruhe am Ende, damit das Einschwingen des Werkzeugs mitzählt.

Zwei Planer legen den Zeitverlauf der Bahn fest:

| | Standard | `--time-optimal` |
| --- | --- | --- |
| Geschwindigkeit und Beschleunigung | Die Grenzwerte jeder Achse (`[axis.*]`) | Was jeder Motor nach seinem eigenen Antrieb und Motor erlaubt: bis zu seiner Höchstdrehzahl (`drive.max_speed_rad_s`, oder der zulässigen Eintriebsdrehzahl des Getriebes, wo sie niedriger ist, abzüglich 1 %), seine Drehmoment-Drehzahl-Kennlinie bei der Drehzahl, mit der er dreht (über der Bemessungsdrehzahl abfallend), oder das Moment des Maximalstroms des Antriebs (`ratings.drive_max_current_a`), und beim Bremsen nicht mehr, als der Bremswiderstand aufnimmt, bei jeder Drehzahl abzüglich (1 − `profile.torque_reserve`) seines Stillstandsmoments, und derselbe Anteil der zulässigen Momente von Getriebe und Riemenscheibe am Abtrieb; die Grenzwerte der Führungen, des Riemens und der eigenen Teile der Maschine (Spindel, Zahnstange) |
| Ruck | Der Grenzwert jeder Achse | Ebenso |
| An einer Ecke (Richtungsänderung über 1 mrad) | Hält an; mit `profile.corner_tolerance_m` wird eine Ecke zwischen zwei Geraden innerhalb dieser Toleranz verschliffen und ohne Halt durchfahren | Ebenso |
| Wo eine Gerade auf einen Kreisbogen trifft | Bremst so weit ab, dass der Beschleunigungssprung innerhalb des halben Ruckgrenzwerts bleibt; mit `profile.path_tolerance_m` führt ein Übergangsbogen die Bahn mit Geschwindigkeit in den Kreisbogen (siehe unten) | Ebenso |
| Auf einem Spline | Jeder Abschnitt zwischen zwei Stützpunkten bekommt einen Grenzwert für Geschwindigkeit, einen für Beschleunigung und einen für Ruck, aus seiner engsten Krümmung und der schnellsten Änderung der Krümmung auf ihm (an 257 Stellen abgetastet, um 5 % als Reserve erhöht), aufgeteilt wie auf Kreisbögen | Ebenso, aus dem, was die Motoren erlauben |
| Wo ein Spline auf eine Gerade oder einen Kreisbogen trifft | Die Krümmung springt; er bremst ab wie von einer Geraden in einen Kreisbogen. Mit `profile.path_tolerance_m` wird das Ende des Splines auf die Krümmung seines Nachbarn ausgeglichen, und der Übergang wird zügig durchfahren (unten) | Ebenso |
| Modell für die Planung | Keines, nur die Achsgrenzwerte | Das Starrkörpermodell: keine Reibung, keine Riemendehnung |

Der zeitoptimale Plan hält an jeder geplanten Pose jeden Motor innerhalb der Momentenreserve und der Bemessungsdrehzahl und jede Achse innerhalb ihres Ruckgrenzwerts. Beim voreingestellten Ruckgrenzwert von 100 m/s³ entscheidet fast überall der Ruck: Die Motoren des Beispiels drehen mit höchstens 396 rad/s, unter ihrer Grenze von 543 rad/s abzüglich 1 %, und fordern höchstens 0,29 des Moments, das bei ihrer Drehzahl verfügbar ist (`utilisation`). Ein höherer Ruckgrenzwert macht es schneller (0,65 s plus Ruhe bei 2000 m/s³).

So lesen Sie das Ergebnis:

- `path_error_peak_m` ist der Abstand der Werkzeugspitze von der Linie, die ihr Sollwert gezeichnet hat, gleich an welcher Stelle. Ein Zurückbleiben längs der Bahn zählt nicht. Das ist die Zahl für die Konturgenauigkeit.
- `tracking_error_peak_m` ist der Abstand von der Stelle, an der der Sollwert im selben Augenblick ist. Er enthält das Zurückbleiben.
- Am T-Portal ist die Werkzeugspitze die Spitze der sich neigenden Z-Achse (`effects.tool_flex`) auf einem Gestell, das schwankt (`effects.frame_compliance`), gesehen vom Boden, auf dem das Werkstück steht. Sie ist nicht die Position des Schlittens auf dem Träger und nicht das, was die Motorgeber melden.
- Mit `effects.base_compliance` (jede Maschine, ausgeliefert aus) steht die ganze Maschine auf einem Bett auf Federn (`[base]`), und die Werkzeugspitze bewegt sich mit ihm. Standardmäßig in eine Richtung: das Bett schwingt unter den Reaktionen der Maschine, aber die Motoren spüren es nicht. Mit `effects.base_reaction` wirkt es in beide Richtungen: die Beschleunigung des Betts drückt auf alles, was sich auf ihm bewegt, so dass das Schwingen im Schleppfehler erscheint und die Antriebe dagegen halten, und die Energie des Betts und sein Dämpfungsverlust stehen in der Energiebilanz (`power.base`). Mit dem Zusammenstoß (`effects.crash`) und Hindernissen wirkt das Bett immer in beide Richtungen. Das kostet Rechenzeit: jeder Schritt bestimmt die Masse der Maschine aus ihrer Energie bei jeder ihrer Geschwindigkeiten und jedem Paar davon (Modellreferenz, „Compliant base“).

**Kreisbögen mit Geschwindigkeit anfahren.** Wo eine Gerade in einen Kreisbogen übergeht, springt die Beschleunigung zum Mittelpunkt von 0 auf v²/r. Der Standardplaner fährt diese Stelle deshalb im Kriechgang an: 0,07 m/s bei 0,1 m Radius und 100 m/s³. Mit `profile.path_tolerance_m` über 0 setzen beide Planer dort, und wo zwei Kreisbögen aufeinandertreffen, zuerst Übergangsbögen (Klothoiden) ein: Kurven, deren Krümmung sich gleichmäßig mit dem Weg ändert. Damit einer hineinpasst, behält der Kreisbogen seinen Mittelpunkt und bekommt einen etwas kleineren Radius. Die geplante Bahn liegt also ein wenig neben den Geraden und Kreisbögen der Datei, und die Fehlerausgabe sagt, wie weit:

```text
$ sim-cli analyze t-gantry --path corner.path --set profile.path_tolerance_m=0.0001 --lang de
Die geplante Bahn liegt bis zu 0.1000 mm neben den vorgegebenen Geraden und Kreisbögen (Übergangsbögen und Kreisbögen, die neben ihrem angegebenen Ende enden).
Thermischer Start: warm, bei den Übertemperaturen, auf die der Zyklus einschwingt; größte Änderung einer Übertemperatur im gemessenen Durchlauf 0.000 K
motor,cycle_s,peak_torque_nm,...,path_error_peak_m,...
a,1.890000,0.771153,...,1.305e-4,...
```

1,89 s statt 2,13 s, und jede Achse bleibt innerhalb ihrer Grenzwerte für Geschwindigkeit, Beschleunigung und Ruck. Die Regeln:

| | |
| --- | --- |
| Abweichung eines Kreisbogens mit Radius r bei Übergangsbögen der Länge L | e = L² / (24 r). Um so viel rückt der Kreisbogen nach innen; auf den Übergangsbögen liegt die Bahn näher an der vorgegebenen |
| Länge der Übergangsbögen | Je Kreisbogen L = v³ dk / (0,4 j): was der schnellere seiner beiden Übergänge braucht, um mit der Geschwindigkeit v seines langsameren Stücks und 0,4 des kleinsten Ruckgrenzwerts j durchfahren zu werden. dk ist der Sprung der Krümmung, 1 / r von einer Geraden in einen Kreisbogen. Aber nicht länger, als die zulässige Abweichung an diesem Kreisbogen erlaubt: L = Wurzel(24 · Abweichung · r). Kreisbögen, die gleichsinnig ineinander übergehen, teilen sich ein L |
| Geschwindigkeit auf einem Übergangsbogen, der kürzer ist als nötig | v = (0,4 j L / dk)^(1/3) |
| Beispiel oben (r = 0,1 m, 100 m/s³, Kreisbogen mit 0,4 m/s) | Nötig 16 mm, erlaubt Wurzel(24 · 0,0001 · 0,1) = 15,5 mm: Der Kreisbogen rückt um die vollen 0,1 mm nach innen und wird mit 0,396 m/s statt 0,071 m/s angefahren. Mit 1 mm zulässiger Abweichung sind die Übergangsbögen die 16 mm lang, die sie brauchen, und die Bahn weicht um 0,107 mm ab |

Jeder Kreisbogen bekommt die Übergangsbögen, die seine eigenen Übergänge brauchen. Ein Kreisbogen an einer Ecke, am Anfang oder Ende der Bahn oder neben einem Spline muss dort enden, wo die Datei es sagt. Trifft sein anderes Ende auf eine Gerade oder einen Kreisbogen, bekommt er dort trotzdem seinen Übergangsbogen: Sein Kreis wird kleiner und rückt zum festen Ende hin, sodass er dieses Ende in derselben Richtung durchläuft und am anderen Ende Platz für den Übergangsbogen lässt. Ein Kreisbogen, der so mehr als einen halben Umlauf dreht, rückt um höchstens die halbe zulässige Abweichung (nach einem halben Umlauf liegt der neue Kreis doppelt so weit innerhalb des alten), sein Übergangsbogen wird kürzer. Ein an beiden Enden fester Kreisbogen trifft auf nichts in seiner Richtung und behält seinen Radius. Ist ein Stück zu kurz für seine Übergangsbögen oder würde ein Übergangsbogen einen Halbkreis oder mehr drehen (eine zulässige Abweichung, die gegen den Radius eines engen Kreisbogens groß ist), werden alle Längen der Bahn halbiert, bis zu achtmal; danach wird die Bahn wie vorgegeben geplant. Auf drei Achsen (Delta) liegen die Übergangsbögen in der Ebene des Kreisbogens, auf den sie treffen. Mit einer zulässigen Abweichung von 0 (dem Standard) ändert sich nichts.

**Eine Bahn mit einem Spline.** Zwei Stützpunkte zwischen zwei Geraden:

```text
# line, a curve through two via points, line; from the start pose (0.1, 0.35)
line,0.3,0.35
spline,0.45,0.3
spline,0.55,0.15
line,0.55,0.05
```

```text
$ sim-cli analyze t-gantry --path curve.path
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,...,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,dwell_error_peak_m,...
a,2.084000,0.768967,...,1.795e-4,1.036e-4,1.952e-4,0.000e0,...

$ sim-cli analyze t-gantry --path curve.path --time-optimal
a,1.637000,0.854929,...,247.3642,0.2282,0.2341,146.02,...
```

2,084 s innerhalb der Achsgrenzwerte, mit 0,3 s Ruhe. Der zeitoptimale Lauf dauert 1,637 s, so schnell, wie die Motoren es erlauben. Die Grenzen über den Zyklus bremsen ihn nicht: Die Scheibenlager, die der Grenze am nächsten kommen, halten 22 900 h der 20 000 h aus `ratings.required_life_h`. Die Kurve verlässt die erste Gerade waagerecht und kommt auf der letzten senkrecht nach unten an. Dabei hat sie die Krümmung, die ihre Stützpunkte verlangen, und bremst an beiden Übergängen ab wie in einen Kreisbogen. Mit `--set profile.path_tolerance_m=0.0001` werden die Enden des Splines ausgeglichen: Nahe jedem Übergang wird der Spline so gebogen, dass seine Krümmung dort die der Geraden ist (0), über eine Länge l = sqrt(Abweichung / (0,01728 dk)) für einen Krümmungssprung dk, höchstens den halben Abschnitt und nur so lang, wie die Geschwindigkeit es braucht. Die Stützpunkte bleiben, wo sie sind; der Spline weicht um höchstens die zulässige Abweichung ab. Hier: 1,984 s innerhalb der Achsgrenzwerte und 1,506 s so schnell, wie die Motoren es erlauben. Der ausgeglichene Teil ändert seine Krümmung etwa neunmal so schnell wie eine Klothoide gleicher Länge und wird deshalb langsamer durchfahren als ein Übergangsbogen zwischen Gerade und Kreisbogen (siehe die [Modellreferenz](modellreferenz.md#übergangskurven-profilepath_tolerance_m)).

Andere Wege, eine Bahn vorzugeben:

- `--trajectory FILE`: Posen zu Zeitpunkten, als CSV mit der Zeit in Sekunden und einer Position je Achse pro Zeile; Semikolons zwischen den Werten und Dezimalkommas, wie Excel sie auf Deutsch schreibt, werden auch gelesen. Zeilen, die nicht mit einer Zahl beginnen, werden übersprungen. Die erste Zeit muss 0 sein, und die erste Pose muss dort liegen, wo der Sollwert steht, auf jeder Achse innerhalb des Spielraums der Maschine (`Machine::setpoint_slack`: 0,1 mm bei den Portalen, 0,7 mm beim Delta); die Zeiten müssen steigen; jede Pose muss im Verfahrbereich liegen, außer nahe dem Anfang (siehe die Grenzen unten); die Bahn endet im Stillstand. Die Steuerung legt eine kubische Kurve durch die Punkte.
- `sim-cli run MACHINE --path FILE` oder `--trajectory FILE` schreibt alle Signale statt der Analyse.

Grenzen bei dieser Aufgabe:

- Ohne zulässige Abweichung ist eine verrundete Ecke mit dem Standardplaner langsam: 0,07 m/s in einen Kreisbogen mit 0,1 m Radius bei 100 m/s³.
- Splines: Ohne zulässige Abweichung springt die Krümmung, wo einer an eine Gerade oder einen Kreisbogen anschließt; die Bahn durchfährt diesen Übergang deshalb langsam, wie von einer Geraden in einen Kreisbogen. Mit einer zulässigen Abweichung wird der ausgeglichene Übergang zügig durchfahren, aber langsamer, als eine Klothoide bei gleicher Abweichung erlaubte. Ein Abschnitt hat einen Grenzwert, nach seiner engsten Stelle; ein Abschnitt mit einer engen Biegung ist also auf ganzer Länge langsam.
- Übergangsbögen zwischen Geraden und Kreisbögen: keiner, wo zwei Kreisbögen in verschiedenen Ebenen in ihrer Richtung aufeinandertreffen (drei Achsen); dort fährt die Bahn langsam. Ein Stück, das zu kurz für seine Übergangsbögen ist, halbiert die Übergangsbögen der ganzen Bahn, nicht nur seine eigenen. Ihre Länge folgt den Geschwindigkeiten, die der Plan erlaubt: den Achsgrenzwerten oder bei `--time-optimal` den Motoren (das Beispiel braucht mit 0,1 mm zulässiger Abweichung 1,369 s, ohne 1,658 s).
- Der zeitoptimale Plan kennt die Zuggrenzen des Riemens (`ratings.belt_max_tension_n`, `belt_min_tension_n`): Er zieht von beiden `profile.tension_margin_n` ab (31 N am voreingestellten T-Portal, die Führungsreibung, die der Riemen zieht) und hält die Zugkraft jedes Abschnitts im starren Modell innerhalb von `profile.tension_reserve` (0,5) des verbleibenden Spielraums, weil die Riemenschwingung noch einmal so viel aufschlagen kann wie die Zugänderung des starren Modells (siehe die [Modellreferenz](modellreferenz.md#so-schnell-wie-es-die-motoren-erlauben---time-optimal)). Er hält außerdem jede andere Grenze ein, deren Urteil von der Bewegung an einer Stelle der Bahn abhängt: den Maximalstrom des Antriebs (`ratings.drive_max_current_a`, mit `effects.drive_current_limit` oder ohne, wie "drive-peak-current" ihn in beiden Fällen beurteilt), `profile.torque_reserve` der Momentgrenzen von Getriebe und Riemenscheibe am Abtrieb (`ratings.gearbox_max_torque_nm`, `pulley_max_torque_nm`, wo die Maschine das Abtriebsmoment des Getriebes meldet), die höchste Eintriebsdrehzahl des Getriebes (`ratings.gearbox_max_input_speed_rpm`), die Tragzahl der Führungen (`ratings.guide_max_load_n`), die Spitzenleistung des Bremswiderstands (`ratings.braking_resistor_peak_w`: ein Bremsen, das mehr zurückspeisen würde, steht nicht zur Verfügung) und die eigenen Teile der Maschine: Drehzahl, d n und Axialkraft einer Spindel, Vorschubkraft einer Zahnstange. Von Drehzahlgrenzen hält er 1 % für das Nachlaufen der Regelkreise zurück. Er kennt die Verluste des Getriebes (`gearbox.efficiency` mit `effects.gearbox_efficiency`: der Motor bringt sie zusätzlich auf), die Reibung von Motoren, Führungen und Gelenken und hält von der Tragzahl der Führungen `profile.torque_reserve` ein, wie von den Momenten der Motoren. `profile.time_optimal_margin` (1 in den mitgelieferten Konfigurationen) plant mit diesem Anteil jeder Grenze: 0,9 für 90 %. Ein zeitoptimaler Zyklus besteht im Lauf die eigenen Prüfungen des Plans an jeder mitgelieferten Maschine (ein Test je Maschine, `crates/sim-machines/tests/time_optimal.rs`). Das Einschwingen, das Rutschen des Wafers und das Restpendeln des Krans kennt der Plan nicht: Lassen Sie `analyze` oder `verdicts` darüber laufen. Am Delta begrenzt das M2max der Getriebe, wo es unter dem liegt, was die Motoren durch die Übersetzung geben: Mit den 192 N m des NRB080, das er bis zum 14. November hatte, dauert eine Gerade quer durch seinen Bereich 0,431 s, mit den 347 N m des mitgelieferten SP+ 100 0,413 s, beide mit `profile.time_optimal_cycle_limits` auf false (sonst 0,435 s und 0,422 s, siehe die [Modellreferenz](modellreferenz.md#so-schnell-wie-es-die-motoren-erlauben---time-optimal)).
- Er hält auch Grenzen ein, die über den ganzen Zyklus beurteilt werden (`profile.time_optimal_cycle_limits`, an): die Temperatur der Wicklung, S1, den Effektivstrom, das mittlere Moment des Getriebes, die Lebensdauern von Getrieben, Führungen, Spindeln und Scheibenlagern (`ratings.required_life_h`), mit `effects.part_heating` die Erwärmung von Getrieben und Führungen und die mittlere Leistung des Bremswiderstands. Wo ein Motor zu warm würde oder ein Teil zu früh verschlisse, fährt er langsamer, mit den geringsten Verlusten für seine Zeit. Das kostet die Linearmotorachse 0,663 → 0,749 s, die fliegende Säge 0,840 → 0,948 s, die Zahnstangenachse 1,280 → 1,332 s, den Drehtisch 1,321 → 1,417 s, den URDF-Arm 1,795 → 1,944 s, den SCARA 1,110 → 1,151 s, den Vierarm-Delta 0,676 → 0,695 s, den Parallel-SCARA 0,782 → 0,788 s und das Regalbediengerät 31,84 → 34,23 s; die anderen behalten ihre Zykluszeit. `search` zeigt beide Zeiten (`cycle_s`, `unslowed_cycle_s`). Ein Zyklus mit Kurvenscheibe oder Förderband wird so nicht beurteilt, weil die Kurve oder das Band seine Bewegung vorgibt: Lassen Sie `verdicts` darüber laufen. Ist keine Geschwindigkeit langsam genug, weil schon das Halten der Last zu viel ist, wird der Zyklus oder die Bahn abgelehnt (`error-cycle-limits`). Auf false gestellt ergibt sich die schnellste Bewegung ohne diese Grenzen, etwa für eine einzelne Fahrt, die sich nicht wiederholt: Eine Bahn wird beurteilt, als führe sie immer wieder, mit 0,3 s Pause. Ein Programm mit einem Vorschub an jeder Bewegung bleibt, wie es ist.
- Der zeitoptimale Plan liest die Grenzen der Motoren Punkt für Punkt (alle 2 mm) und folgt innerhalb eines Bahnstücks der höchsten Geschwindigkeit, die sie erlauben, auf und ab, ist aber nicht nachweislich der schnellste mögliche: Die Läufe von beiden Enden eines Bahnstücks treffen sich auf einer kurzen Konstantfahrt oder auf der Geschwindigkeitskurve, je nachdem, was schneller ist, und auf einer Kurve bekommen die Rampen 0,4 des Ruckgrenzwerts (siehe die [Modellreferenz](modellreferenz.md#so-schnell-wie-es-die-motoren-erlauben---time-optimal)). Die Auslegung dauert einige Millisekunden (2 bis 21 ms an den mitgelieferten Maschinen). Im vollständigen Modell können die Motoren die Drehzahl, die der Plan einhält, um das überschreiten, was die Regelkreise und die Verdrehung der Riemen hinzufügen; der Plan hält die Drehzahl dieser Verdrehung ebenfalls zurück, so erreichen beide Motoren des Beispiels bei einem Ruckgrenzwert von 2000 m/s³ 537 rad/s, innerhalb der 543 des Antriebs.
- Eine Maschine, die am Ende eines Hubs steht, hat ihren Sollwert einige hundertstel Millimeter dahinter: Der Sollwert liegt dort, wo die Motoren stehen, unter Riemendehnung und Getriebeverdrehung. Eine Bahn von dort beginnt so weit außerhalb des Verfahrbereichs und wird gefahren. Nur nahe ihrem Anfang darf eine Bahn den Bereich verlassen: Eine Pose, die innerhalb des Spielraums der Maschine vom Anfang liegt (0,1 mm bei den Portalen, 0,7 mm beim Delta), darf so weit außerhalb liegen; jede andere Pose muss im Bereich liegen (auf einer Achse, deren Anfang jenseits eines Endes liegt, nicht weiter jenseits als der Anfang; Rundung um 1e-9 m ausgenommen). Andere Posen werden abgelehnt (`Die Bahn verlässt den Verfahrbereich. ...` bei einer Bahn aus Stücken, `Die zeitlich vorgegebene Bahn braucht mindestens zwei Punkte im Verfahrbereich, mit steigenden Zeiten ab 0.` bei Posen mit Zeiten).
- Die Nutzlast ist so, wie die Maschine sie beim Planen hat (angehängt, am Start).
- `sensitivity` arbeitet nur mit dem Zyklus, nicht mit einer Bahn; `verdicts`, `search` und `optimise` nehmen `--path` (siehe [Prüfurteile, Suche und Optimierung auf einer Bahn](#prüfurteile-suche-und-optimierung-auf-einer-bahn)). Mit `--set 'profile.cycle_timing="time_optimal"'` beurteilen die Befehle den Zyklus so schnell, wie die Motoren erlauben, jedes Segment von Ruhe zu Ruhe (T-Portal 3,376 s statt 6,080 s innerhalb der Achsgrenzwerte; siehe die [Konfigurationsreferenz](../config-reference.md#profile)).
- In der App stehen Bahnen unter „Bahn“ (siehe [Die App bedienen](#die-app-bedienen)); eine SPS sendet sie über OPC UA (siehe [Eine SPS über OPC UA anbinden](#eine-sps-über-opc-ua-anbinden)).

## Hindernisse und Kollisionen prüfen

Die Hindernisse des Arbeitsraums kommen als Quader entlang der Achsen der 3D-Ansicht in die Konfiguration (wo das Werkzeug jeder Maschine liegt, steht in der [Konfigurationsreferenz](../config-reference.md#top-level)); wie nah die Maschine kommen darf, sagt `profile.min_clearance_m`:

```text
$ sim-cli run single-axis --move 0.9 --time 1.5 --out run.csv --set "effects.crash=true" --lang de \
    --set "effects.drive_monitoring=true" \
    --set 'obstacles=[{name="wall",centre_m=[0.75,-0.03,0.06],size_m=[0.1,0.2,0.2]}]'
Geplante Bahn: kleinster Abstand zu den Hindernissen -115.0 mm
Geplante Bahn: erste Berührung eines Hindernisses in der Lage 0.4700
Lauf: kleinster Abstand zu den Hindernissen -0.4 mm
Lauf: erste Berührung eines Hindernisses (Name: Zeit, Geschwindigkeit des Werkzeugs, Lage) wall: 0.4700 s, 1.0000 /s, 0.4700
Lauf: größte Kontaktkraft, Kontaktkraft jetzt und Aufprallenergie 9850.0 N, 358.2 N, 3.0572 J
Lauf: die Antriebe haben abgeschaltet (Überwachung: Motor, Zeit; Störreaktion je Motor) Schleppfehler außerhalb seines Fensters: m, 0.4810 s; m: AUS3, die Drehzahl fährt an der Schnellhalterampe herunter
Lauf: Anhalteweg je Achse ab der Abschaltung (die Maschine stand um) 0.0001 (0.5020 s)
```

- `run` sagt vor dem Lauf, welchen Abstand Fahrt, Bahn oder Zyklus wie geplant zu den Hindernissen halten, und danach den kleinsten Abstand des Laufs und seine erste Berührung: wann, wie schnell das Werkzeug war und wo; mit dem Crash die größte Kontaktkraft, die Kraft jetzt und die Aufprallenergie; und wenn die Antriebe abgeschaltet haben, welche Überwachung welches Motors, wie jeder Antrieb anhält und wie weit jede Achse ab der Abschaltung fuhr, bis die Maschine stand. Ohne Hindernisse oder Abschaltung sagt es nichts.
- `verdicts` sagt dasselbe für den geplanten Zyklus und beurteilt den Lauf mit der Prüfung `collision`: kleinster Abstand gegen `profile.min_clearance_m`, nicht bestanden bei jeder Berührung. Ohne Hindernisse entfällt die Prüfung.
- `effects.crash` (voreingestellt aus) lässt die Hindernisse zurückdrücken, mit ihrer Kontaktsteifigkeit und -dämpfung (`stiffness_n_m`, `damping_n_s_m` im Eintrag eines Hindernisses; ohne 1e7 N/m und 1e4 N s/m), ob die Antriebe ein- oder ausgeschaltet sind: Die Achsen in Berührung sind blockiert, die anderen fahren weiter. Ein Antrieb an seiner Stromgrenze drückt mit seinem Spitzenmoment mal Übersetzung durch Riemenscheibenradius (940 N an der Einzelachse) und bleibt dort, solange ihn nichts abschaltet. Aus, werden Berührungen gemeldet, und die Maschine fährt hindurch.
- `effects.drive_monitoring` (voreingestellt aus) lässt die Antriebe sich überwachen, wie Servoantriebe es tun: den Schleppfehler gegen ein Fenster (`drive.following_error_window_rad`, 1 rad am Motor), den Schleppfehler im Stillstand gegen ein engeres, einen Motor, der 3 s bei kleiner Drehzahl an seiner Momentengrenze hängt, und wahlweise das Moment gegen das des Modells. Die erste Überwachung, die anspricht, hält alle Antriebe an, jeden mit `drive.fault_reaction` (je Motor als `[drive.<id>]`): `"off3"` fährt an der Schnellhalterampe herunter (AUS3, `off3_ramp_s`, 0,1 s ab Nenndrehzahl), `"off1"` an der normalen Rampe (AUS1, `off1_ramp_s`, 1 s), `"current_limit"` bremst an der Momentengrenze, `"sto"` lässt den Motor austrudeln. Eine blockierte Achse schaltet Fenster durch Drehzahl nach der Berührung ab (11 ms an der Einzelachse bei 1 m/s); eine Achse ohne Berührung hält innerhalb v² / (2a) ihrer Rampe. Freigeben quittiert die Störung; wieder freigegeben, können die Antriebe die Maschine aus dem Hindernis fahren, und eine Fahrt hinein schaltet sie wieder ab. Eine PLCopen-Achse meldet einen Crash als ErrorID 8, sobald die Antriebe aus sind.
- `--time-optimal` weist eine Bahn zurück, die näher kommt als der Abstand; `optimise` nimmt keine Einstellung, deren Lauf das tut.
- In der App hat der Reiter Parameter einen Abschnitt Hindernisse: jeder Quader mit Name, Mitte und Größe (gezogen oder getippt, in den Koordinaten der 3D-Ansicht, in m; eine Kante bleibt über 1 mm, denn die Konfiguration lehnt 0 ab), Entfernen und Hindernis hinzufügen (ein Würfel von 0,1 m neben dem Werkzeug). Jede Änderung wird als ganze Liste `obstacles` auf demselben Weg geschrieben wie jede andere Änderung, Rückgängig, Wiederholen, Speichern und die laufende Simulation nehmen sie also wie einen Parameter; das Schreiben der Liste ersetzt diesen Eintrag ohne seine Kommentare.
- **Der Ablauf als Balken.** Über der Wiedergabeleiste liegt je Segment des Zyklus ein Balken, so lang, wie es dauert: wie geplant und nach einem ganzen Durchlauf wie gemessen. Die Pause am Ziel ist dunkler, bernsteinfarbene Balken halten das Teil, ein Strich läuft mit der Maschine mit. Ein Klick öffnet ein Segment und markiert sein Ziel in der Ansicht: Ziel, Pause, ob es das Teil hält, und mit Pneumatikventilen, was es schaltet und worauf es wartet; daneben Verdoppeln und Entfernen. Einen Balken ziehen setzt das Segment an eine andere Stelle. Ein Zyklus, der das Teil nie ablegt, wird gemeldet. Jede Änderung ist ein Schritt für Rückgängig. Ein Ziel, das die Maschine nicht erreicht, wird mit Grund abgelehnt. Wo eine Kurvenscheibe oder ein Förderband statt der Segmente läuft, gibt es keine Balken.
- **Eine Bahn per Klick.** Der Reiter Parameter listet auch die Ziele des Zyklus (Bahnziele) mit Entfernen und einen Schalter, Klick in die Ansicht fügt ein Ziel hinzu. Eingeschaltet fügt ein Klick in die 3D-Ansicht (kein Ziehen, das weiter die Kamera dreht) `cycle.segment` einen Abschnitt hinzu, ohne Verweilzeit, mit der Nutzlast des letzten, in der Lage, die das Werkzeug dorthin bringt, wohin der Zeiger zeigt; die Linie durch die Ziele, auf das erste geschlossen, wird in der Ansicht gezeichnet. Die Lage folgt aus der eigenen Abbildung der Maschine in die Szene nach der Methode der kleinsten Quadrate (`pick::pose_on_ray`, kein Code je Maschine): eine Maschine mit zwei Achsen in einer Ebene (das T-Portal) landet, wo der Strahl ihre Ebene trifft, eine mit drei (Portal, Delta) auf dem Strahl in der Tiefe des letzten Ziels, ein Klick in Vorne, Seite oder Oben mit der Parallelkamera setzt also die beiden Koordinaten, die man sieht; eine Achse, die das Werkzeug in der Szene nicht bewegt (ein Gieren), behält den Wert des letzten Ziels. Ein Strahl, den keine Lage innerhalb der Achsgrenzen trifft (mehr als 1 mm daneben), fügt nichts hinzu und sagt es in den Meldungen. Ein Klick ist ein Schritt für Rückgängig. Jedes Ziel hat Danach (der nächste Klick fügt nach ihm ein, nicht am Ende) und Entfernen; bei eingeschaltetem Schalter wird ein Ziel an seiner Kugel in der Ansicht gefasst (innerhalb von 12 Pixeln) und gezogen, das ganze Ziehen ein Schritt für Rückgängig (`a_target_is_dragged_by_its_sphere_and_a_click_adds_after_the_one_asked_for`). Weg drumherum suchen sucht die Wege im Hintergrund und zeichnet sie als Linien durch ihre Zwischenpunkte in die Ansicht, ohne etwas zu ändern; Diesen Weg nehmen schreibt sie in den Zyklus (ein Schritt für Rückgängig), Verwerfen vergisst sie, und jede andere Änderung der Konfiguration verwirft sie (`a_way_round_a_box_is_drawn_first_and_only_then_taken_and_undo_takes_it_out`). `optimise` findet dann den Weg um die Hindernisse zwischen den Zielen.
- Die App zeichnet die Hindernisse als durchscheinende Quader mit ihren Kanten, rot solange berührt, den Abstand zum nächsten als rote Linie mit seinem Wert in mm und die erste Berührung als rote Marke auf der Zeitleiste. Schalten die Antriebe ab, sagen die Meldungen sofort, welcher Motor wann über welche Überwachung abgeschaltet hat und wie jeder Antrieb anhält, während 3D-Ansicht und Scopes die Achsen die Rampe herunterfahren oder austrudeln zeigen; steht die Maschine, wie weit jede Achse ab der Abschaltung fuhr.
- Der Abstand gilt zwischen den Quadern von Werkzeug, Schlitten, Z-Achse, Plattform und Nutzlast, wie die 3D-Ansicht sie zeichnet (nicht ihren CAD-Formen), und den Kapseln der schrägen Teile: Unterarmstäbe und Oberarme des Delta-Pickers, das Teleskop des D4 und die Rollen des Wicklers mit ihrem Radius, jedes die Punkte innerhalb der halben gezeichneten Breite um seine gezeichnete Strecke, genau, wie schräg es auch steht.

- **Bewegte Hindernisse.** Ein Eintrag mit `motion` bewegt sich: ein Wagen von Ort zu Ort zu festen Zeiten (`motion = { at_s = [0.0, 1.0, 2.0], shift_m = [[0, 0, 0], [0, 0.5, 0], [0, 0, 0]], repeat = true }`) oder Kisten auf einem Band (`motion = { velocity_m_s = [0.5, 0, 0], length_m = 1.0, pitch_m = 0.4 }`). Der Lauf hält die Maschine gegen jedes Hindernis dort, wo es gerade ist, mit `effects.crash` auch mit der Geschwindigkeit beider gegeneinander; die Energiebilanz nennt, womit das Hindernis geschoben hat (Zeile `obstacles`). Eine Bahn mit Zeiten (`--time-optimal`) wird zu diesen Zeiten geprüft; wo es keine gibt (geplanter Zyklus, `optimise`, Umfahrung, `order`), zählt der ganze Raum, den das Hindernis überstreicht. Mit `wait = true` wartet jede Fahrt des Zyklus in Ruhe, bis sie mit `profile.min_clearance_m` Abstand vorbeikommt (höchstens 60 s, alle 10 ms geprüft), und die Planung lässt das Hindernis aus. Der Lauf zeigt nur die Zeit, die er abdeckt: Ein Hindernis, das alle 7 s kommt, trifft ein Prüfurteil über einen Zyklus von 2 s nicht. In der App stellst du im Abschnitt Hindernisse ein, ob ein Quader steht, von Ort zu Ort fährt oder auf einem Band liegt.
- **Die eigenen Teile der Maschine gegeneinander.** `run` und `verdicts` sagen außerdem, getrennt von der Zahl der Hindernisse, den kleinsten Abstand zwischen zwei Teilen der Maschine selbst entlang der geplanten Bahn oder des Zyklus, in mm, welche zwei (`Quader N` ist der N-te Quader, `Kapsel N` die N-te Kapsel der Kollisionsteile der Maschine, ab 1 gezählt) und in welcher Lage: `Geplante Bahn: kleinster Abstand zwischen den eigenen Teilen der Maschine (Abstand, die beiden Teile, Lage) ...`. Geprüft wird in jeder Lage, die auch die Hindernisprüfung abtastet (jeden Millimeter, die Maschine im Stillstand), und gegen `profile.min_own_clearance_m` beurteilt (0: nur eine Berührung fällt durch), ohne diesen Schlüssel gegen `profile.min_clearance_m`: ein kleinerer Abstand oder eine Überlappung heißt `die eigenen Teile der Maschine kommen sich zu nah oder berühren sich`. Hindernisse braucht es dafür nicht. Welche Paare zählen: Jede Maschine, die mit sich selbst zusammenstoßen kann, fasst ihre gezeichneten Teile zu Körpern zusammen, die sich als eins bewegen (ein Gestell, ein Schlitten, eine Stange, die Plattform mit ihrem Werkzeug), und nennt die Körper, die sich an einer Führung, einem Gelenk oder einem Lager absichtlich berühren; diese Paare bleiben aus, jedes andere wird geprüft, so nah es am Anfang auch steht. Die Teile haben die Maße, mit denen sie gezeichnet sind: Gestelle, Säulen, Träger, Schlitten, Zylinder, Stangen, Motoren, Werkzeuge und Nutzlasten zählen, Beiwerk (Kabelketten, Winkel, Endanschläge, Bolzen, Riemengehäuse) nicht. Eine Maschine, die keine Körper nennt (eine eigene über die Plug-in-Schnittstelle), fällt auf die Startlage zurück: Teile, die sich dort (`start.pose`, mit Nutzlast und ohne) berühren (auf 1 nm), überlappen oder näher als der Abstand liegen, gelten als verbunden, gleich in welcher Lage eine Bahn beginnt. **Dieser Rückfall sieht keine Kollision zwischen Teilen, die schon in der Startlage in Kontakt oder näher als der Abstand sind.** Die Arme, SCARAs, der Palettierer und der Delta mit vier Armen (Plattenteile mit ihren Stäben, Stäbe mit ihrem Arm, der Schlitten mit den Plattenteilen, dem Werkzeug und der Nutzlast; der Schlitten, unter der Platte aufgehängt, wird gegen die Stäbe geprüft, deren Enden die Drehung des Werkzeugs über ihn hinweg verschiebt: 28 mm an der engsten Stelle) geben ihre Nachbarschaft stattdessen genau an (Glied mit dem nächsten Glied, über ein Glied ohne Länge hinweg, und mit den Gliedern ohne Länge am Ende des nächsten, wie dem Punkt am Flansch eines SCARA; der Flansch mit den letzten beiden Gliedern) und zeichnen dafür ihre Glieder als Kapseln; ihre Stäbe, wie gezeichnet, enthalten weder Sockel noch Motoren. Nicht bekannt und darum nicht geprüft: die Größe der Nutzlast in einer Maschinendatei (sie hat nur eine Masse), wie die Last des ebenen Seilroboters neben seinen Seilen hängt, das Gestell des Hexapods mit Kurbeln. Eine Maschine, die nicht mit sich selbst zusammenstoßen kann (ein Schlitten auf einer Führung, ein Drehtisch, ein Kurvengetriebe), sagt `self-collision: cannot happen` und warum; eine ohne zwei Teile zum Vergleichen sagt `not judged`: das heißt „nicht geprüft“, nicht „frei“. Der Lauf wird wie bei den Hindernissen beurteilt: jede Millisekunde des Laufs (wie die Hindernisse, jeden Schritt) dieselben Paare in der simulierten Lage, auch wo sich nur die Maschine bewegt (eine pendelnde Last in einer Verweilzeit, eine auslaufende Achse); der kleinste Wert im Lauf ist die Prüfung `self-collision` gegen dieselbe Grenze, nicht bestanden bei jeder Berührung, mit dem Exit-Code; eine Maschine, die nicht geprüft wird oder nicht mit sich zusammenstoßen kann, hat diese Zeile nicht, wie `collision` ohne Hindernisse. Eine zeitoptimale Bahn, die zwei Teile so nah bringt, wird abgelehnt (`error-path-self-collision`), eine innerhalb der Achsgrenzen geplant und gemeldet. Die Teile drücken einander in der Simulation nicht: nichts hält einen Lauf deswegen an.

## Wie weit fährt sie nach einem Not-Halt?

Den Zyklus (oder eine Bahn, `--path DATEI`) an vielen Zeitpunkten anhalten und sehen, wie weit die Maschine noch fährt, bis sie steht:

```text
$ sim-cli stop t-gantry --category 1 --points 3
moment,trigger[s],tool_distance[m],stop_time[s],stood,peak_deceleration[m/s2],hard_stop,peak_dc_link[V],braking_resistor_energy[J],tripped,x_distance[m],z_distance[m],...
grid,0,0.000113,0,true,3.262,false,540.03,0.0000,false,0.000004,0.000113,...
grid,2.0263125,0.025849,0.068125,true,48.932,false,604.20,0.0000,false,0.025849,0.000223,...
fastest_x,2.087,0.026298,0.0686875,true,44.048,false,604.38,0.0000,false,0.026298,0.000227,...
grid,4.0526875,0.000298,0.0065625,true,14.105,false,552.31,0.0000,false,0.000068,0.000298,...
fastest_z,4.375,0.006626,0.031125,true,17.087,false,546.13,0.0000,false,0.000092,0.006626,...
worst,2.087,0.026298,0.0686875,true,44.048,false,604.38,0.0000,false,0.026298,0.000227,...
Ungünstigster Stopp: ausgelöst bei 2.0870 s (fastest_x)
Bewertung des Stopps: stop-dc-link: 604.4 / 820.0 ok
```

- Die Stoppkategorien sind die der IEC 60204-1, wie ein Servoantrieb sie ausführt (`--category`, ohne Angabe 0): **0** nimmt das Moment sofort weg (STO, wie `--disable-at`): die Achsen trudeln aus, bis die Haltebremsen halten. **1** bremst jeden Antrieb an seiner Schnellhalterampe (`drive.off3_ramp_s`, die Zeit ab Nenndrehzahl) mit seinen Moment- und Stromgrenzen, Zwischenkreis und Bremschopper wirken wie bei jeder Fahrt; stehen alle, fallen die Bremsen ein und das Moment geht weg, oder wenn `drive.ss1_time_s` (0,5 s) vorher abläuft. **2** bremst die geplante Bewegung mit den Beschleunigungsgrenzen der Achsen in ihrer Fahrtrichtung ab und hält dort mit Moment.
- Die Zeitpunkte: wo jede Achse am schnellsten ist (`fastest_x`), wo die kinetische plus potentielle Energie am größten ist (`energy`), und `--points` Zeitpunkte gleichmäßig über den Durchlauf (`grid`, ohne Angabe 20). Zeitpunkte, die zusammenfallen, geben eine Zeile: Hier ist die Energie dort am größten, wo X am schnellsten ist. Die letzte Zeile wiederholt den ungünstigsten, den Stopp, nach dem das Werkzeug am weitesten kam.
- Je Stopp: wie weit das Werkzeug von dort kam, wo es beim Auslösen war (das Weiteste, über die Achsen in Metern), und jede Achse, die Zeit, bis jede Achse unter 10 mm/s bleibt (eine drehende unter 0,01 rad/s; `safety.standstill_speed_m_s`, `_rad_s`) oder nur noch um weniger als 1 mm (1 mrad; `safety.standstill_window_m`, `_rad`) an Riemen und Bremse schwingt, die größte Verzögerung über 1 ms, ob eine Achse in ihren Endanschlag fuhr, die höchste Zwischenkreisspannung, die Energie im Bremswiderstand und ob ein Antrieb auf Überspannung abschaltete (er trudelt dann aus wie in Kategorie 0).
- `stopping-distance` beurteilt den ungünstigsten gegen `ratings.max_stopping_distance_m`, das man in einer Konfigurationsdatei unter `[ratings]` ergänzt (`--config`), und fällt durch, wenn ein Stopp an den Endanschlag einer Achse fährt (der Weg wird dort verkürzt) oder innerhalb seines Horizonts (Spalte `stood`: dreimal das Längere aus der längsten AUS3-Rampe der Antriebe von ihren Drehzahlen beim Auslösen plus der Einfallverzögerung der Bremsen und der längsten Geschwindigkeit durch Beschleunigungsgrenze einer Achse, dem Bremsen eines Stopps der Kategorie 2; mindestens 3 s; dann 0,1 s mehr, die jede Achse langsam bleiben muss) nicht zum Stehen kommt; `stop-dc-link` (mit `effects.dc_link`) fällt durch, wenn ein Stopp einen Antrieb abschaltet oder nicht endet.
- `brake-work` beurteilt je Motor die größte Arbeit, die seine Haltebremse in einem Stopp durch Rutschen aufnahm (Spalten `<motor>_brake_work[J]`: ihr Moment mal dem Winkel, um den sie rutschte, also was in Achse, Rotor und Last beim Einfallen noch steckte und was die Schwerkraft bis zum Stand dazugibt), gegen `ratings.brake_max_work_j`, die zulässige Reibarbeit aus dem Datenblatt der Bremse. Keine Tabelle im Katalog nennt sie: ohne den Schlüssel wird die Arbeit genannt und nicht beurteilt.
- Eine Achse trudelt, und eine hängende fällt, solange ihre Bremse einfällt: Ein Stopp zählt `brake.engage_delay_s` (0,03 s, geschätzt) mit, was auch immer `effects.brake_delay` sagt (voreingestellt aus, für die Simulation), und nennt das. Am T-Portal in Kategorie 0 (`sim-cli stop t-gantry --points 3`) kommt das Werkzeug beim ungünstigsten Stopp 24,5 mm weit, mit Bremsen, die sofort halten (`--set brake.engage_delay_s=0`), 5,4 mm; angehalten dort, wo Z am schnellsten ist, 8,5 mm und 1,4 mm. Eine Bremse ohne Verzögerung in der Konfiguration wird genannt.
- **Der schlimmste Stopp innerhalb der Grenzen** (`--worst`): die Nutzlast von null bis voll, dazu Reibung, Bremsmoment und Bremsverzögerung zwischen ihren `[bounds]`, jedes einzeln am unteren und am oberen Ende, dann alles Ungünstige zusammen. Eine Haltebremse ohne eigene Grenzen zählt bis hinunter zu 80 % ihres Moments (`safety.brake_torque_low_share`). Dann kommt eine Zeile je Größe statt einer je Stopp, und welche Werte den längsten und den weitesten Stopp ergaben (die fünf wichtigsten mit Namen). Eine Suche, kein Beweis. `--bands` zieht alles Unsichere `--samples`-mal (20) zwischen seinen Grenzen und nennt je Zeile den kleinsten und größten Wert; `--report DATEI` schreibt die Zeilen als .pdf oder .html.
- Ein einzelner Stopp: `sim-cli run t-gantry --cycle --stop-at 5.076 --stop-category 1` schreibt alle Signale um ihn herum. Aus Python hält `ks.Sim(config).stop(1)` eine schrittweise Simulation an, `enable()` schaltet sie wieder ein; der FMU-Eingang `command.stop_category` sagt, wie `command.enable` auf false die Antriebe anhält; über OPC UA hält 0, 1 oder 2 in `command.stop_category` die Maschine an.
- Was es nicht kennt: Kategorie 2 bremst in Fahrtrichtung, nicht entlang einer gekrümmten Bahn; keine Ruckbegrenzung im Stopp; eine Verzögerung für alle Bremsen; noch nichts ist mit einem gemessenen Stopp verglichen (siehe [Validierung](validierung.md#stopps-und-bremsverzögerungen)).

### Wie weit muss das Lichtgitter weg sein?

`sim-cli safety delta-d3 --set 'safety.device="scanner"' --set safety.detection_capability_m=0.07 --lang de` hält den Zyklus an vielen Stellen an, nimmt den
längsten Halt innerhalb der Grenzen von Nutzlast, Reibung und Bremsen (wie `stop --worst`; `--nominal` nimmt die Konfiguration, wie sie ist), zählt die
Reaktionszeiten von Schutzeinrichtung, Sicherheitssteuerung und Antrieben dazu und nennt den Abstand nach ISO 13855 für Lichtgitter, Scanner,
Zweihandschaltung oder verriegelte Schutztür. `safety.edition` wählt die Ausgabe 2010 oder 2024, diese soweit öffentliche Quellen ihre Formeln
nennen. Mit `safety.curtain_top_m` und `safety.hazard_height_m` beurteilt es auch das Übergreifen der Oberkante und nimmt den größeren Abstand;
ohne sie sagt das Ergebnis, dass das offen ist; fehlt nur die Höhe der Gefahrstelle, nimmt es die ungünstigste und sagt das. Ein Zaun ohne Angabe zu seinen Öffnungen zählt mit 0,85 m, einer Armlänge; hat er keine,
schreiben Sie `safety.guard_reach_m = 0.0`. Mit `safety.distance_m` prüft es einen Abstand, wie er eingebaut ist. Zieht die Schwerkraft an einer
Achse, vergleicht es auch die Haltebremse mit ihrer Last. Die Schlüssel stehen in [`[safety]`](../config-reference.md#safety-wiring-and-cabinet).

Jede Einstellung, die Sie nicht angegeben haben, wird mit dem Wert genannt, der dafür gilt. `--bands` nennt dazu den kleinsten und größten Wert jeder Zeile. In
der App ist es der erste Teil des Reiters Inbetriebnahme, in Python `safety` und `stopping`, über MCP `safety_distance` und `stopping_time`.

**Das ist eine Schätzung für die Aufstellung, kein Sicherheitsnachweis.** Der Nachweis braucht die an der fertigen Maschine gemessene Nachlaufzeit und
eine Risikobeurteilung.

### Hält die Haltebremse?

`verdicts` beurteilt jede Haltebremse an einer Achse, an der die Schwerkraft zieht, mit `brake-reserve`: das Moment in Ruhe in der ungünstigsten Pose
samt Nutzlast gegen das kleinste Bremsmoment (seine `[bounds]`, sonst 80 % davon) geteilt durch eine Reserve von 1,3, das Prüfmoment aus dem
DGUV-Blatt FBHM-005 für vertikale Achsen. `safety.brake_reserve` und `safety.brake_torque_low_share` ändern beides.

**Einen Stopp lesen.** Für jeden Auslösezeitpunkt erfasst `sim-cli stop` die Achsgeschwindigkeiten mit
Vorzeichen, den gehaltenen Lastanteil, den ersten Bremseingriff und, soweit verfügbar, das größte absolute
Abtriebsmoment jedes Getriebes samt Zeit ab dem Befehl. Ein leeres Bremszeitfeld bedeutet, dass kein Eingriff
beobachtet wurde. Für die Notstoppgrenze braucht es ein benanntes Getriebe mit passender Übersetzung und
Herstellerwert. Die Zyklusgrenze ist dafür ungeeignet. Lesen Sie auch bei erfolgreichem Aufruf die Hinweise.
Ohne Grenze bleibt die Last ungeprüft. Größtes Moment, längste Zeit und weitester Weg können zu verschiedenen
Auslösern gehören. Die Suche nach dem ungünstigsten Fall optimiert nur Zeit und Weg.

### Welchen Performance Level braucht der Stopp?

`sim-cli performance delta-d3 --lang de` berechnet den Performance Level, den das Risiko von der Stoppfunktion verlangt (S, F und P der
ISO 13849-1:2023), und den, den ihre drei Teile hintereinander erreichen: Sensor, Logik und Abschalten. Jedes Teil hat die Ausfälle pro Stunde vom
Hersteller (`pfh_per_h`) oder seine Kategorie, die mittlere Zeit bis zum gefährlichen Ausfall oder B10d-Zyklen, den Diagnosedeckungsgrad und die
Punkte gegen gemeinsame Ursachen; in Kategorie 2 auch, wie oft und wodurch es getestet wird. Die Schlüssel stehen in [`[stop_function]` und den Teilen](../config-reference.md#stop-function). Es sagt auch, wann Verschleißteile zu tauschen sind.
**Eine Schätzung für die Auslegung, kein Nachweis:** Software, systematische Ausfälle und die Validierung sind nicht betrachtet. In der App im Reiter
Inbetriebnahme, in Python `performance_level`, über MCP `performance_level`.

### Wie schnell darf sie einen Menschen treffen?

`sim-cli contact MASCHINE --lang de` beantwortet das für einen Roboter, der ohne Zaun neben Menschen arbeitet. Der Stoß sind zwei
Körper und eine Feder: die Maschine mit dem, was sie am Werkzeug in Fahrtrichtung wiegt, und der Körperteil mit eigener Masse und
Steifigkeit. Zulässig ist die Geschwindigkeit F / sqrt(mu k) mit 1/mu = 1/m_H + 1/m_R. Was die Maschine wiegt, kommt aus
ihren eigenen Massen in jeder Stellung des Zyklus (`body_contact.mass = "inertia"`, mit den Läufern der Antriebe) oder ist die halbe
bewegte Masse und die Last (`"half"`), die einfache Form der Norm. Mit `body_contact.area_m2`, der Fläche, die zuerst berührt, wird
auch der Druck beurteilt.

Je Körperregion steht da, wie schnell das Werkzeug höchstens fährt und was dort zulässig ist, wie lange es zu schnell ist und
wie lange der Zyklus dauern würde, wenn er überall auf die zulässige Geschwindigkeit gebremst würde. Ohne eigene Werte gelten zehn Regionen
aus der DGUV-Information FB HM-080 (August 2017, Tabelle A.2) mit den Steifigkeiten und Massen aus arXiv 2311.13814
(Tabelle 1). Neben dem Werkzeug werden die übrigen Teile der Maschine beurteilt: Ein Ellbogen, ein Unterarm oder ein drehendes
Werkzeug ist oft schneller. `contact_part_speed` nennt die Stelle, die der Grenze am nächsten kommt, nur nach der Kraft, denn wie
viel von einem Glied berührt, ist nicht bekannt. Der mitgelieferte SCARA hält die Grenze am Hals mit dem Werkzeug ein (1,15 von
1,27 m/s), mit dem Ellbogen nicht (1,40 von 1,30 m/s). Der Kopf fehlt darin: Ihn darf eine fahrende Maschine nicht treffen. Eigene Regionen stehen in
[`[[body_contact.region]]`](../config-reference.md#contact-with-a-person), siehe [`examples/contact.toml`](../../examples/contact.toml).

**Das ist eine Abschätzung für die Auslegung und ersetzt nicht die Messung** von Kraft und Druck an der fertigen Maschine, auch nicht die
Risikobeurteilung. Die Teile sind an ihren Enden, Mitten und Ecken beurteilt; eine eingeklemmte Hand wird nicht beurteilt. In der App steht es im
Reiter Inbetriebnahme, in Python und über MCP als `contact_limits`.

### Wie genau die Maschine gebaut werden muss

`sim-cli tolerances delta-linear --lang de` sagt, wie weit das Werkzeug danebensteht, weil keine Stange genau so lang ist wie auf der Zeichnung, kein Nullpunkt genau sitzt, kein Gelenk genau an seinem Platz ist und keine Achse genau rechtwinklig steht. Der Befehl zieht 2000
Maschinen innerhalb ihrer Toleranzen und nennt das Mittel und was 95 % und 99,7 % von ihnen einhalten: am Start des Zyklus, an 20 Posen und über den Arbeitsraum. Dann steht da, welche Toleranz den größten Anteil hat: Diese enger zu
machen lohnt sich, die anderen nicht.

```toml
[tolerances]
class = "f"                   # Längen ohne eigene Angabe: ISO 2768-1 fein
zero_m = 5.0e-5               # wie genau die Schlitten auf null gestellt sind
[[tolerances.of]]
key = "geometry.rod_m"        # ein Maß mit eigener Toleranz
plus_minus = 5.0e-5
```

Was fehlt, wird geschätzt und im Ergebnis genannt; alle Schlüssel stehen unter [`[tolerances]`](../config-reference.md#tolerances) (englisch). `--poses` und `--samples` ändern, wie viel probiert wird. Die Zahl gilt für die Maschine, wie sie montiert ist, ohne Last,
Wärme und Spiel: Was die Teile unter Last nachgeben, steht in `verdicts` und `error-budget`, und mit einer Tabelle `[tolerances]` in der Konfiguration zeigt `error-budget` auch diesen Fehler daneben. Eine vermessene und
[kalibrierte](#die-echten-armlängen-und-nullpunkte) Maschine ist besser. In der App: letzter Teil des Reiters Inbetriebnahme; in Python und über MCP `tolerances`.

### Leitungen, Absicherung und Schaltschrank

`sim-cli electrics delta-d3 --lang de` geht mit den Strömen Ihres Zyklus von den Motoren zurück zum Netz: Querschnitt jeder Motorleitung,
Spannungsabfall und was die Leitung vom Moment bei Drehzahl übrig lässt, Netzstrom, Sicherung, Zuleitung und wie warm der Schrank wird, mit dem nötigen
Lüfter oder Kühlgerät, wo es zu warm ist. Der Netzstrom ist das, was die simulierten Gleichrichter ziehen; ohne simulierten Zwischenkreis zählt
jeder Antrieb für sich, weil sein Gleichrichter nichts zurückgibt. Der Leitungsschutzschalter wird nach dem Effektivstrom, nach seiner Sofortauslösung
und nach der Wärme seines Bimetalls über den Durchlauf gewählt. Beurteilt werden auch die Länge der Motorleitung gegen die Grenze des
Antriebs, das Dauermoment (S1) und die Wärme der Motoren in ihrer Luft und Höhe, der Strom beim Einschalten, der Kurzschluss am Schrank, wie schnell ein Erdschluss
abgeschaltet ist und welche Leitung ihn übersteht. Die Verzerrung des Netzstroms steht mit und ohne Drossel da. Längen, Verlegeart, Netz und
Schrank stehen in [`[wiring]` und `[cabinet]`](../config-reference.md#safety-wiring-and-cabinet). Umrichter aus dem Katalog zählen mit ihrer
gedruckten Verlustleistung, andere mit 25 W und 10 W je Ampere (dieselben Verluste stecken in der Energie aus dem Netz und in `supply-power`), ein Gleichrichter oder Line
Module mit seinem Verlust auf dem, was er bezieht, und auf dem, was er zurückspeist, jedes für sich. Die 25 W und 10 W sind eine Schätzung, die das Ergebnis nennt, wie jede nicht angegebene Einstellung. `--bands`
nennt dazu den kleinsten und größten Wert jeder Zeile. Nicht abgedeckt: EMV, Steuerleitungen und die eigenen Tabellen der Schalter- und Leitungshersteller. In
der App im Reiter Inbetriebnahme, in Python `electrics`, über MCP `cables_and_cabinet`.

### Netzeinbruch, Netzausfall und das 24-V-Netz

`sim-cli networks delta-d3 --lang de` verfolgt beide Versorgungen über den Zyklus, Millisekunde für Millisekunde, und sagt mit Wert und Grenze, was besteht.

- **Netz.** Wie tief die Zwischenkreise sinken: im Zyklus, wenn alle Achsen zugleich beschleunigen, und bei einem Einbruch (`mains.dip_share`, `dip_s`;
  ohne Angabe 20 % für eine Periode). Ob die Antriebe weiterlaufen und wie weit das Werkzeug dabei von der Bahn abkommt. Unter
  `ratings.dc_link_undervoltage_v` schaltet ein Antrieb ab, auch in einem normalen Lauf.
- **Ausfall.** Das Netz fällt in den schlimmsten Augenblicken aus: jede Achse am schnellsten, die größte Energie, die höchste Leistung. Nach
  `mains.outage_detection_s` hält die Steuerung alle Achsen auf ihrer Rampe an, aus dem Vorrat der Zwischenkreise und dem, was die bremsenden Achsen
  zurückgeben. Sie sehen den längsten Weg und die längste Zeit bis zum Stillstand, ob die Energie gereicht hat und wie schnell die Motoren noch waren, als die Haltebremsen einfielen.
- **24 V.** Das kleinste Netzteil des Katalogs, das alles trägt, auch wenn alle Bremsen zugleich öffnen; für jeden Zweig Sicherung, Leitung und die
  Spannung am Ende; für jede Haltebremse die Spannung am Ende ihrer Motorleitung und wann sie offen ist. Öffnet eine Bremse spät oder nie, fährt die
  Achse dagegen: Dann steht das Motormoment dabei.
- **Kurzschluss.** Am Ende jedes Zweigs: wie lange er dauert und welche Spannung den anderen bleibt. Die Steuerung muss anbleiben.
- **Beides zusammen.** Ohne Netz hält das 24-V-Netzteil bei Nennstrom etwa 15 bis 35 ms, bei weniger Strom länger. Dann fallen die Bremsen ein, ob sich
  etwas bewegt oder nicht. `supply_24v.buffer_s` ist die Zeit, die ein Puffermodul oder eine DC-USV dazugibt.

Die Kurven von Strömen, Zwischenkreisspannung und Bewegung stehen in der App (Reiter Inbetriebnahme) und im Bericht (`--report netze.pdf`). Die
Einstellungen stehen in [`[mains]` und `[supply_24v]`](../config-reference.md#safety-wiring-and-cabinet); das Ergebnis nennt jede, die Sie weglassen. Nicht
abgedeckt: Schaltspitzen, EMV und die Elektronik im Einzelnen. In Python und über MCP `supply_networks`.

## Wie genau und wiederholbar ist eine Achse?

Die Maschine fährt je Achse eine Reihe von Zielen an, wie bei einer Messung mit dem Laserinterferometer, und man sieht, wo das Werkzeug an jedem wirklich steht:

```text
$ sim-cli accuracy t-gantry --points 3 --repeats 2
axis,unit,target,mean_up,mean_down,std_up,std_down,reversal
x,m,0.100000,8.3366e-6,2.4132e-5,2.4917e-7,1.3771e-9,-1.5795e-5
x,m,0.500000,-8.9983e-6,8.9288e-6,3.7889e-8,8.8951e-9,-1.7927e-5
x,m,0.900000,-2.4087e-5,-7.6787e-6,8.1589e-9,3.1733e-8,-1.6408e-5
Accuracy along ISO 230-2, axis x [m]: B 1.793e-5, R 1.802e-5 (95 %: 1.797e-5 … 3.180e-5), E 4.822e-5, M 3.212e-5, A 4.824e-5 (B reversal, R bidirectional repeatability, E systematic deviation, M range of the mean deviation, A accuracy)
z,m,0.050000,-8.7690e-5,-7.5423e-5,1.6794e-7,2.9591e-8,-1.2267e-5
z,m,0.250000,-8.9777e-5,-7.6708e-5,1.2586e-7,4.1241e-8,-1.3069e-5
z,m,0.450000,-8.8137e-5,-7.5663e-5,8.5546e-8,5.7877e-8,-1.2474e-5
Accuracy along ISO 230-2, axis z [m]: B 1.307e-5, R 1.340e-5 (95 %: 1.322e-5 … 2.487e-5), E 1.435e-5, M 1.686e-6, A 1.467e-5 (B reversal, R bidirectional repeatability, E systematic deviation, M range of the mean deviation, A accuracy)
Accuracy at the tool along ISO 9283, over the axes in metres: AP 1.138e-4, RP 2.974e-7 (95 %: 2.974e-7 … inf), vAP 1.793e-5 (AP pose accuracy, RP pose repeatability, vAP between the approach directions)
```

- `--bands` nennt dazu den kleinsten und größten Wert jeder Größe aus Läufen, in denen alles Unsichere zwischen seinen Grenzen liegt (`--samples`, 20), `--report DATEI` schreibt sie als .pdf oder .html; beide geben eine Zeile je Größe. In der App: Reiter Inbetriebnahme.
- Der Ablauf (`sim_components::accuracy::study`): je Achse `--points` Ziele (5) gleichmäßig über die mittleren 80 % ihres Hubs, die anderen Achsen in der Startlage; der lineare Zyklus der ISO 230-2 `--repeats`-mal (5): aufwärts durch alle Ziele, jedes von unten angefahren, dann abwärts, jedes von oben, mit einem Überlauf von 5 % des Hubs vor dem ersten Ziel jedes Durchgangs. An jedem Ziel ruht die Maschine `--dwell` Sekunden (0,3); gemessen wird die wirkliche Lage des Werkzeugs, gemittelt über das letzte Zehntel davon. Nicht erreichbare Ziele fallen weg, eine Achse, der weniger als zwei bleiben, wird als nicht gemessen genannt, ein Ziel, das nach zehn Minuten nicht erreicht ist, ist ein Fehler; der ganze Test läuft in einer Simulation, die Teile erwärmen sich also dabei.
- Je Ziel die mittlere Abweichung (wirklich minus Ziel) und ihre Standardabweichung von unten (`up`) und von oben (`down`) und ihre Differenz, die Umkehrspanne. Je Achse die Kennwerte der ISO 230-2: B größte Umkehrspanne, R die beidseitige Wiederholpräzision (der größte Wert aus 2s↑ + 2s↓ + |B_j|, 4s↑ und 4s↓; daneben, zwischen welchen Werten R mit 95 % Sicherheit bei dieser Zahl von Wiederholungen liegt, aus der Chi-Quadrat-Verteilung: Fünf lassen jedes s zwischen dem 0,60- und dem 2,87-Fachen des gefundenen; eine einzige Anfahrt hat keine Streuung und wird abgelehnt), E die systematische Abweichung (Spanne aller Mittelwerte), M die Spanne der mittleren beidseitigen Abweichung, A die Positionsgenauigkeit (max(x̄ + 2s) − min(x̄ − 2s)). Am Werkzeug, über die Achsen in Metern, die der ISO 9283: AP die Posegenauigkeit, der größte Abstand des Schwerpunkts eines Ziels (je Richtung) vom Ziel, RP die Pose-Wiederholgenauigkeit, das größte l̄ + 3 S_l (daneben sein 95-%-Bereich; zwei Wiederholungen lassen ihn nach oben offen, denn zwei Anfahrten liegen immer gleich weit von ihrem Schwerpunkt), vAP der größte Abstand zwischen den Schwerpunkten beider Anfahrrichtungen.
- Was das Werkzeug versetzt: alles, was die Simulation hat: Spiel, Verdrehung des Getriebes und Dehnung des Riemens unter der Last in Ruhe, Nachgiebigkeit von Führung und Gestell, der Schritt des Gebers, Sensorrauschen (`effects.sensor_noise`, in den mitgelieferten Konfigurationen aus, die Wiederholpräzision dort ist also allein die Umkehrspanne), die Reibung dort, wo die Achse zur Ruhe kommt. Am T-Portal steht die Z-Achse in der Mitte ihres Hubs 83 µm zu tief, 21 µm durch den Durchhang des Balkens und die übrigen 62 µm durch das, was in ihrem Antrieb unter ihrem eigenen Gewicht nachgibt; an der Einzelachse geben die 7 Winkelminuten Spiel des Getriebes 41 µm der 60 bis 92 µm Umkehrspanne (`sim-cli accuracy single-axis --points 3 --repeats 2`).
- Mit einem Längenmessgerät an den Achsen (`parts.scale`, oder `effects.load_encoder` und **`scale_error`** mit `accuracy.scale_error_m`, `scale_error_length_m` und `scale_interpolation_error_m`) hat die Achse stattdessen den eigenen Fehler des Maßstabs: von −e an einem Ende des Hubs bis +e am anderen, e die Genauigkeitsklasse mal Hub durch Länge der Klasse (mindestens 1) plus der Interpolationsfehler. Seine Wärmedehnung ist nicht modelliert. `sim-cli accuracy screw-axis --set 'parts.scale="LIC-4113-3UM"'`. Ein Maßstab, länger als der Hersteller ihn baut, oder an einer Werkzeugachse, an der kein Schlitten läuft (das x eines Deltas), wird abgelehnt.
- Zwei weitere Effekte, beide aus, solange eine Konfigurationsdatei sie nicht unter `[effects]` einschaltet: **`thermal_growth`**, die mit ihrer Temperatur gewachsene Spindel oder der gewachsene Riemen, und **`lead_error`**, eine Tabelle des Steigungsfehlers. Sie wirken auf die Achsen, die `[accuracy]` nennt:

  ```toml
  [effects]
  thermal_growth = true
  lead_error = true

  [accuracy]
  # Stahl 11.5e-6 / K als Vorgabe; der [estimate] des Riemens ist der seiner Stahlcorde, 11.5e-6 / K.
  screw_expansion_per_k = 11.5e-6
  belt_expansion_per_k = 11.5e-6
  axes = [
      # Eine Spindel, bei x = 0 fest gelagert, aus sich 4 K warm plus die Erwärmung des Teils guide_x, mit einer Tabelle
      # des Steigungsfehlers (Position, Fehler) in der Einheit der Achse, linear zwischen den Zeilen.
      { axis = "x", drive = "screw", fixed_end = 0.0, rise_k = 4.0, heated_part = "guide_x",
        lead_error = [[0.0, 0.0], [0.4, 6.0e-6], [0.8, -2.0e-6]] },
  ]

  [ratings]
  max_positioning_error_m = 50.0e-6
  max_repeatability_m = 20.0e-6
  ```

  Die wirkliche Lage ist dann die, die der Motorgeber hält, plus Ausdehnungskoeffizient × (rise_k + Erwärmung des genannten Teils) × (x − fixed_end) plus der Fehler der Tabelle bei x. `heated_part` ist eines der erwärmten Teile der Maschine (`effects.part_heating`; die IDs von Getrieben und Führungen aus der [thermischen Ansicht](modellreferenz.md#wärmemodell-und-wärmeansicht)); ohne die Erwärmung der Teile bleibt ihre Übertemperatur 0. Mit `effects.load_encoder` wirkt keiner von beiden: Der Maßstab misst den Schlitten selbst.
- Die Bewertungen: `positioning-accuracy` vergleicht das größte A der Achsen in Metern mit `ratings.max_positioning_error_m`, `positioning-repeatability` ihr größtes R mit `ratings.max_repeatability_m`; ohne die Grenze keine Bewertung. Wo nichts gemessen wurde, bestehen sie nicht. Aus Python: `ks.accuracy(config, points=5, repeats=5, dwell=0.3)`.
- Was sie nicht weiß: Dehnung und Steigungsfehler sind eine Abbildung von der Lage des Gebers auf die wirkliche, angewandt auf die Lage des Werkzeugs in Ruhe; Signale und Dynamik des Laufs tragen sie nicht. Die Dehnung des Gestells, ein Temperaturgefälle längs der Spindel und die Erwärmung der Spindel durch ihre Mutter sind nicht modelliert (geben Sie sie als `rise_k` an). Siehe [Validierung](validierung.md#handrechnungen-positioniergenauigkeit).

## Programme: G-Code und Roboterprogramme

`--path DATEI` (und das Bahnfeld der App) liest außer einer Bahndatei auch ein Programm, nach der Endung der Datei. Seine Bewegungen werden zu den Geraden und Kreisbögen einer Bahn, deren Zeitverlauf dieselben Planer festlegen.

```text
$ sim-cli analyze t-gantry --path tasche.nc
$ sim-cli run delta-d3 --path greifen.mod --time-optimal
```

| Endung | Gelesen als | Was gelesen wird |
| --- | --- | --- |
| `.nc`, `.ngc`, `.gcode`, `.g`, `.cnc`, `.tap` | G-Code (DIN 66025 / ISO 6983) | G0 Eilgang, G1 Gerade, G2/G3 Kreisbogen (Mittelpunkt I, J, K vom Anfang aus oder R; R < 0 der längere Bogen), F Vorschub je Minute, G17/G18/G19 Ebene, G20 Zoll / G21 mm (Vorgabe), G90 absolut (Vorgabe) / G91 inkrementell; X, Y, Z, A, B, C für die Achsen mit diesen Kennungen (A, B, C in Grad); ein G2/G3, das auch die dritte Achse der Ebene nennt, ist eine Helix, und P n darin fügt n - 1 volle Kreise hinzu; die Bohrzyklen G81, G82, G83 und G73 mit R, Q, P, L, G98/G99 und G80 (siehe unten); G4 P (Verweilzeit in Sekunden), G61, G64 und G64 P (Eckenmodi, siehe unten). Ohne Wirkung angenommen: N-, O-, S-, T-Wörter, M1, M3 bis M9, M10 und M11 (Spannen und Lösen: die Nutzlast folgt ihnen nicht), M19, M48, M49, G40, G49, G54, G94, Kommentare `( )` und `;`, `%`-Zeilen; M2 und M30 beenden das Programm |
| `.src` | KUKA KRL | `PTP {X 100, Y 0, Z 500}`, `LIN {...}`, `CIRC {Hilfspunkt}, {Ende}` in mm und Grad; weggelassene Komponenten bleiben vom Punkt davor; A, B, C, S, T und weitere bewegen Achsen dieses Namens, wo die Maschine sie hat, und entfallen sonst. Bei einem Arm im Werkzeugraum (Achsen x, y, z, rx, ry, rz) sind A, B, C die Orientierung (Rz(A) Ry(B) Rx(C)). Punkte, die die Datei vereinbart (`DECL E6POS P1={X 100, ...}`, auch POS und FRAME, im Programm oder in einer Datenliste derselben Datei), werden unter ihrem Namen gelesen. `$VEL.CP = 0.2` (m/s), auch als `$VEL = {CP 0.2, ...}`, `BAS(#VEL_CP, 0.2)` oder `BAS(#CP_PARAMS, 0.2)`, ist die Bahngeschwindigkeit der folgenden LIN- und CIRC-Bewegungen; PTP fährt mit den Grenzwerten der Achsen. `WAIT SEC 0.5` ist eine Verweilzeit |
| `.mod`, `.prg` | ABB RAPID | `MoveL`, `MoveJ`, `MoveC` zu Robtargets an Ort und Stelle (`[[x, y, z], [q1, q2, q3, q4], ...]`) oder vereinbart (`CONST robtarget p10 := [[...]];`), Positionen in mm; bei einem Arm im Werkzeugraum ist das Quaternion die Orientierung. Die Geschwindigkeit: `v100` (mm/s), `vmax` (die Grenzwerte der Achsen), an Ort und Stelle `[250, 500, 5000, 1000]` oder vereinbart (`VAR speeddata vfast := [...];`), ihre TCP-Geschwindigkeit, oder `\V:=200`; die Zone entfällt. `WaitTime 0.5` ist eine Verweilzeit, `WaitRob` ein Halt |
| `.dxf` | Zeichnung (DXF als Text) | LINE, ARC, CIRCLE, LWPOLYLINE und POLYLINE mit ihren Bögen, SPLINE, aus dem Modellbereich. Siehe „Eine Zeichnung als Bahn“ unten |
| jede andere, mit Zeilen `MoveL`, `MoveJ`, `MoveC` | Roboterbewegungen als CSV | `MoveL,x,y,z`, `MoveJ,x,y,z`, `MoveC,Hilfspunkt...,Ende...`: ein Wert je Achse in m (rad) |
| jede andere | Bahndatei | wie oben |

- Das Programm beginnt dort, wo die Maschine steht; eine Achse, die ein Satz nicht nennt, bleibt.
- Jede Folge von Bewegungen mit einem Vorschub (G1/G2/G3 mit F, eine RAPID-Bewegung mit ihrer Geschwindigkeit, ein KRL-LIN oder -CIRC mit `$VEL.CP`) wird innerhalb der Achsgrenzwerte geplant, ihre Bahngeschwindigkeit auf den Vorschub begrenzt, und die Folgen schließen mit einem Halt dazwischen aneinander an. F ist die Bahngeschwindigkeit: G1 X100 Y100 F6000 fährt die Diagonale mit 100 mm/s, jede Achse mit 70,7 mm/s (vor dem 14. November begrenzte F jede Achse, und die Diagonale fuhr mit 141 mm/s). G0, `vmax`, PTP und Roboter-CSV fahren mit den Grenzwerten der Achsen, mit `--time-optimal` so schnell, wie die Motoren es erlauben. Bei einem Arm im Werkzeugraum (x, y, z, rx, ry, rz) ist eine RAPID- oder KRL-Geschwindigkeit die des Werkzeugmittelpunkts, und das Werkzeug dreht sich höchstens mit `program.orientation_speed_rad_s` (500 Grad je Sekunde, wo die Konfiguration keinen Wert hat, RAPIDs Vorgabe für `v_ori`): Eine Bewegung braucht die längere der beiden Zeiten, und eine, die nur das Werkzeug dreht, fährt mit dieser Rate. Das F des G-Codes zählt wie oben.
- Verweil- und Eckenwörter des G-Codes folgen der G-Code-Referenz von LinuxCNC (der G-Code ist sonst DIN 66025, mit Siemens' Lesart von F): `G4 P0.5` hält die Bahn am Ende der Bewegung davor an, steht 0,5 s (P in Sekunden, 0 bis 3600; in ganzen Profilzyklen wie die Verweilzeit eines Zyklusabschnitts) und fährt fort; hier steht `G4` allein in seinem Satz, was LinuxCNC nicht verlangt. `G61` ist der Modus „exakte Bahn“ von LinuxCNC: Eckentoleranz 0 von da an, Ecken werden also angehalten, Bewegungen in einer Richtung laufen durch (`G61.1`, Genauhalt an jedem Satz, wird nicht gelesen). `G64 P0.02` mit P in der Längeneinheit des Programms (G20 Zoll, G21 mm) setzt die Eckentoleranz ab diesem Satz, wie `profile.corner_tolerance_m` sie versteht: eine Kurve, die von den beiden Geraden nirgends weiter als P entfernt ist (0,5 mm an einem rechten Winkel beginnt 2,67 mm vor der Ecke). LinuxCNC begrenzt stattdessen den Abstand zur programmierten Ecke; an einem rechten Winkel läuft die Kurve hier also bis zu sqrt(2) P = 1,41 P an der Ecke vorbei, bei spitzerem Winkel weiter. `G64` ohne P, und wie in LinuxCNC `G64 P0`, ist das `profile.corner_tolerance_m` der Konfiguration (0 in jeder mitgelieferten Konfiguration: Dann hält auch G64 an), wo LinuxCNC bei beliebiger Abweichung die beste Geschwindigkeit hält; `G64 Q` wird nicht gelesen. Der Modus, der für den Satz nach einer Ecke gilt, bestimmt sie; ein Moduswechsel beendet wie eine Verweilzeit die Folge, die Ecke am Wechsel wird also angehalten, gleich in welche Richtung der Modus wechselt (die Referenz von LinuxCNC sagt nicht, wie sie diese Ecke behandelt). Siemens' `G4 F` und Fanucs `G4 P` in Millisekunden werden in diesen Formen nicht gelesen.
- `profile.feed_override` (Vorgabe 1, über 0 und höchstens 2: die Grenze dieses Simulators, keine eines Herstellers; die Korrekturschalter von Sinumerik und LinuxCNC gehen bis 200 %) multipliziert den programmierten Vorschub jeder Bewegung, die einen hat (G1, G2, G3, die Geschwindigkeit einer RAPID-Bewegung, `$VEL.CP` eines KRL-LIN oder -CIRC); G0, `vmax`, PTP und Roboter-CSV haben keinen Vorschub und werden nicht skaliert, und die Grenzwerte der Achsen gelten weiter: 2 bei einem Vorschub über der halben Grenze fährt mit der Grenze. Es ist ein Planungswert, in der Konfiguration oder mit `--set` gesetzt; die laufende Simulation (OPC UA) ändert ihn nicht. Bei 1 ist der Plan der ohne den Schlüssel.
- Ein PTP oder MoveJ ist eine Gerade in den Achsen der Maschine wie ein MoveL: Die Leser passen zu Maschinen, deren Achsen Positionen sind (Portale, Deltas), und zu Armen im Werkzeugraum.
- Die Bohrzyklen sind die von LinuxCNC. Ein Satz fährt im Eilgang zum Loch und längs der dritten Achse der Ebene (Z in G17) auf R, mit Vorschub auf die Tiefe und im Eilgang zurück. G81 bohrt nur, G82 steht P Sekunden am Grund, G83 bohrt in Zustellungen von Q, fährt nach jeder auf R heraus und zurück bis 0,254 mm über den Grund, G73 bohrt in Zustellungen von Q und hebt nach jeder um 0,254 mm ab. Tiefe, R, Q und P behalten ihren Wert von Satz zu Satz, und jeder Satz, der eine Achse nennt, bohrt ein Loch; L wiederholt es (mit G91 jedes Mal einen Schritt weiter). G98 (die Vorgabe) fährt dorthin zurück, wo die Achse vor dem ersten Zyklus stand, G99 auf R. Mit G91 zählt R von dort und die Tiefe von R. G80 oder eine andere Bewegung beendet den Zyklus; nach G80 muss die Bewegungsart neu genannt werden.
- In KRL und RAPID wird ein `FOR` zwischen ganzen Zahlen ausgeschrieben (bis 100 000 Anweisungen und bis 50 Schleifen ineinander; mehr werden mit ihrer Zeile abgelehnt). Das Programm ist das erste DEF einer KRL-Datei, in RAPID die PROC `main` oder die einzige.
- Zeilen eines Roboterprogramms, die weder Bahn noch Zeit ändern, gehen durch: Kommentare, Vereinbarungen, Ausgänge, Meldungen, Zähler und Uhren, Werkzeug und Basis, der Anfang von KUKAs eigenen Programmen (`BAS(#INITMOV,0)`, der Interrupt auf `$STOPMESS`). Ebenso Beschleunigungen, Achsgeschwindigkeiten und Überschleifen (`$ACC`, `$VEL_AXIS`, `$VEL.ORI1`, `$APO`, `AccSet`): An ihrer Stelle gelten die Werte der Konfiguration, und der Simulator sagt das mit ihren Zeilen.
- Alles andere wird mit seiner Zeile abgelehnt: ein anderer G-Befehl (G41, G53, ...) oder Buchstabe, M0 und M98, ein Wort, mit dem sein Satz nichts anfangen kann (ein R oder I in einem G1), ein G4 ohne P oder mit einem P außerhalb von 0 bis 3600 oder mit einer Bewegung im Satz, ein negatives G64 P, ein G1 vor jedem F, eine Achse, die die Maschine nicht hat, ein Kreisbogen, auf dessen Weg sich A, B oder C dreht, ein Kreisbogen, dessen Anfang und Ende verschieden weit vom Mittelpunkt liegen, ein Bohrzyklus ohne R oder Tiefe. In Roboterprogrammen: was sich erst im Lauf entscheidet (IF, SWITCH, TEST, LOOP, WHILE, REPEAT, GOTO, ein FOR mit einer Variablen als Grenze, ein Aufruf, WAIT FOR, WaitDI, WaitUntil, HALT, Stop), ein Override ungleich 100 %, MoveAbsJ, PTP_REL, SPLINE, `Offs`, ein Punkt, den die Datei nicht vereinbart, ein Punkt in Gelenkwinkeln. Vor dem 26. Dezember wurden solche Zeilen in KRL und RAPID stillschweigend übergangen.

### Wo das Werkstück liegt

Eine Bahndatei, ein Programm oder eine Zeichnung gilt in den Koordinaten der Maschine, es sei denn, ein Rahmen sagt, wo ihr Nullpunkt liegt:

```text
$ sim-cli analyze delta-d3 --path tasche.nc --frame -0.25,-0.25,-1.05,0,0,0.785
```

`--frame X,Y,Z[,RX,RY,RZ]` (m und rad) steht für `program.frame_origin_m` und `program.frame_turn_rad` der Konfiguration: der Nullpunkt der Datei in den Koordinaten der Maschine und eine Drehung um deren x-, dann y-, dann z-Achse. Kreisbögen bleiben Kreisbögen, auch wenn der Rahmen ihre Ebene kippt; die Orientierung eines Arms dreht sich mit dem Rahmen, ebenso die Werkzeugachse `c`, wenn der Rahmen nur um z dreht. Ein Portal mit den Achsen x und z nimmt einen Rahmen, der die Bahn in seiner Ebene lässt (Verschiebung in x und z, Drehung um y); jeder andere wird abgelehnt.

G54, `\WObj` einer RAPID-Bewegung und `$BASE` in KRL nennen einen solchen Rahmen; seine Werte stehen in der Steuerung, nicht im Programm. Ohne Rahmen liest der Simulator das Programm in Maschinenkoordinaten und sagt das, mit dem Wort und seiner Zeile. In der App steht der Rahmen im Reiter „Bahn“ unter der Datei, in m und Grad.

### Eine Zeichnung als Bahn

```text
$ sim-cli analyze delta-d3 --path platte.dxf --frame 0,0,-0.85 --set program.dxf_speed_m_s=0.2 --set program.dxf_lift_m=0.02 --lang de
Konturen in der Zeichnung: 2
```

- Kanten, deren Enden höchstens `program.dxf_join_m` auseinanderliegen (0,01 mm, wenn nicht angegeben), werden eine Kontur. Die nächstgelegene Kontur kommt zuerst; dazwischen fährt die Maschine an den Grenzen der Achsen, um `program.dxf_lift_m` entlang der dritten Achse abgehoben, wo das gesetzt ist.
- `program.dxf_speed_m_s` ist die Geschwindigkeit entlang der Konturen; ohne Angabe fahren auch sie an den Grenzen der Achsen.
- x und y der Zeichnung sind die ersten beiden Achsen der Maschine (x und z bei einem Portal mit diesen beiden). Die dritte Achse steht auf 0 des Rahmens, ohne Rahmen dort, wo die Maschine steht.
- Die Einheit nennt die Datei (`$INSUNITS`). Eine Datei ohne Einheit wird abgelehnt, bis `program.dxf_unit_m` sie angibt (0.001 für Millimeter).
- Konturen, die sich nicht schließen, werden mit ihren beiden Enden in mm genannt, ebenso, was nicht gelesen wird: Blöcke (INSERT), Texte, Schraffuren, Ellipsen. Blöcke vor dem Export auflösen. Binäre DXF-Dateien und Elemente außerhalb der Zeichnungsebene werden abgelehnt.
- Kanten eines 3D-Modells: Das FreeCAD-Makro in `tools/cad` speichert die ausgewählten Kanten als Bahndatei.

## Prüfurteile, Suche und Optimierung auf einer Bahn

`verdicts`, `search` und `optimise` beurteilen den konfigurierten Zyklus; mit `--path DATEI` (und `--time-optimal`) beurteilen sie an seiner Stelle eine Bahn oder ein Programm, gelesen wie `run --path` es liest (Bahndatei, G-Code, KRL, RAPID, Roboter-CSV). Die Bahn wird zuerst einmal geplant, sodass eine unlesbare Zeile mit ihrer Nummer genannt wird, bevor etwas läuft. Jeder Lauf plant die Bahn dann neu von dort, wo die Maschine steht, mit der Konfiguration dieses Laufs: die Bänder mit jedem begrenzten Wert, jeder Katalogkandidat mit seinem Motor, Getriebe und Umrichter, jede Einstellung des Optimierers mit ihren Grenzwerten.

```text
$ sim-cli verdicts t-gantry --path tasche.nc --bands
$ sim-cli search t-gantry --path ecke.path --time-optimal --series 1FK2
$ sim-cli optimise t-gantry --path ecke.path --runs 20
```

- Gemessen wird der Lauf wie bei `analyze --path`: die Bahn und 0,3 s Ruhe. Mit `effects.thermal_warm_start` wird er wiederholt (zurück zum Anfang der Bahn und eine Ruhe zwischen den Durchläufen), bis Wicklungen und Teile einen Durchlauf mit der Erwärmung beginnen, auf die sie sich einstellen, wie bei einem Zyklus.
- Der Optimierer verkürzt die Zeit der Bahn: die Achsgrenzwerte (alle drei Faktoren), der Input-Shaper und, wo die Konfiguration eine Abweichung erlaubt (die größere von `profile.path_tolerance_m` und `corner_tolerance_m`), die Übergangskurven und die innerhalb dieser Abweichung verrundeten Ecken. Hübe zum Absenken hat eine Bahn nicht; seine Änderungen sind Konfigurationswerte (`profile.*`, `axis.*`, `effects.*`).
- Intern bekommt die Konfiguration eine optionale Tabelle `[path]` ([Konfigurationsreferenz](../config-reference.md#path)); eine Konfigurationsdatei mit einer solchen Tabelle beurteilt in jedem Befehl und in Python ihre Bahn statt des Zyklus.

## Von einem laufenden Förderband greifen

[`crates/machine-delta-d3/conveyor.toml`](../../crates/machine-delta-d3/conveyor.toml) ist die Standardkonfiguration des D3 mit einer Tabelle [`[conveyor]`](../config-reference.md#conveyor): Ein Band in x-Richtung bringt mit 0,3 m/s jede Sekunde ein Teil durch ein 0,5 m langes Greiffenster; der Delta trifft jedes Teil mit der Geschwindigkeit des Bands, fährt beim Schließen des Greifers mit ihm, hebt es ab und legt es an einem festen Ablageort ab. Die Tabelle wirkt genauso bei den anderen Deltas und den Portalen (ein Wert je Werkzeugachse).

```text
$ sim-cli analyze delta-d3 --config crates/machine-delta-d3/conveyor.toml --lang de
Thermischer Start: warm, bei den Übertemperaturen, auf die der Zyklus einschwingt; größte Änderung einer Übertemperatur im gemessenen Durchlauf 0.010 K
Förderband: Griffe, Folgefehler beim Greifen längs des Bands, verpasste Teile 60.00 / min, 0.104 mm, 0.00 / min
$ sim-cli verdicts delta-d3 --config crates/machine-delta-d3/conveyor.toml
...
pick-tracking,,0.0001038,0.001000,ok,m,chosen,
parts-missed,,0,0,ok,1/min,fixed,
$ sim-cli analyze delta-d3 --config crates/machine-delta-d3/conveyor.toml --set conveyor.pitch_s=0.5 --lang de
Förderband: Griffe, Folgefehler beim Greifen längs des Bands, verpasste Teile 63.63 / min, 0.095 mm, 63.63 / min
```

- Der eigene Durchlauf des Delta dauert 0,94 s; bei einem Teil je Sekunde wartet er, bis jedes Teil das Fenster erreicht, und greift 60 in der Minute, alle, die das Band bringt. Bei einem Teil alle 0,5 s (`--set conveyor.pitch_s=0.5`) kommt er nicht nach: Teile, die das Fenster ungegriffen verlassen, sind verpasst, und `parts-missed` ist nicht bestanden.
- `pick-tracking` ist der größte Abstand des Werkzeugs vom Teil längs des Bands, während der Greifer schließt, gegen `conveyor.tracking_tolerance_m`.
- `run --cycle` fährt die Durchläufe wie jeden Zyklus; die Aufzeichnung zeigt die Nutzlast am Ende jedes Griffs angehängt.
- In der App die Datei mit „Öffnen…“ im Konfigurationsbereich laden und den Zyklus starten: Die 3D-Ansicht zeichnet das Band, seine mitlaufenden Leisten und die Teile darauf.
- Das T-Portal, der D2, der D4 und der Linear-Delta haben ein Förderband-Beispiel neben ihrer Standardkonfiguration (`crates/machine-t-gantry/conveyor.toml` und entsprechend): Die Deltas greifen ein Teil je Sekunde von einem Band mit 0,3 m/s (der D4 dreht jedes um 90 Grad zum Ablageort), das T-Portal ein Teil alle 5 s von einem Band mit 0,1 m/s, sein Durchlauf dauert etwa 3,7 s.
- Mit `conveyor.ramp_s` beschleunigt das Band zuerst; auch während der Rampe wird gegriffen, das Teil dort getroffen, wo es ist, mit seiner Geschwindigkeit dann.
- Mit Input Shaping werden die Durchläufe für den geformten Sollwert geplant: das Teil eine mittlere Verzögerung des Shapers voraus, Greifen und Ablegen um den Shaper länger, sodass der Greifer schließt, während der geformte Sollwert auf dem Teil ist.
- Mit einer Tabelle [`[conveyor.source]`](../config-reference.md#conveyor) kommen die Teile zufällig, liegen irgendwo quer auf dem Band, sind von mehreren Sorten mit eigenen Ablageorten, und eine Kamera sieht sie mit einem kleinen Fehler.
- Wie jede Bewegung eines Durchlaufs geplant wird und was ein Griff oder ein verpasstes Teil ist, steht in der [Modellreferenz](modellreferenz.md#aufnehmen-vom-förderband).

### Ein Werkzeugwechsler

Eine Maschine, die im Zyklus ihr Werkzeug wechselt, hat `[tool_changer]` in ihrer Konfiguration: jedes Werkzeug mit Masse,
Schwerpunkt und Trägheitsmoment, und die Zeit zum Kuppeln. Ein Segment nimmt ein Werkzeug mit `tool = "name"` und legt es mit
`tool = ""` ab, wo es hält, so wie `payload` das Teil. Von da an tragen Antriebe, Vorsteuerung und Energie das Werkzeug und was
es hält. Ein Werkzeug muss abgelegt sein, bevor das nächste genommen wird, und beides ohne Teil darin. Mit `max_force_n` und
`max_moment_nm`, den Werten des Herstellers der Kupplung, sagen die Prüfungen `tool-coupling-force` und
`tool-coupling-moment`, ob sie hält. [`examples/tool-changer.toml`](../../examples/tool-changer.toml) hat zwei Werkzeuge; die Schlüssel
stehen in der [Konfigurationsreferenz](../config-reference.md#tool-changer), die Gleichungen in der
[Modellreferenz](modellreferenz.md#ein-werkzeugwechsler).

### Mehrere Roboter in einem Raum

`sim-cli cell ZELLE.toml --lang de` lässt mehrere Maschinen, die in einem Raum stehen, ihre Zyklen nebeneinander fahren. Es gibt den
kleinsten Abstand zwischen je zweien mit dem Zeitpunkt und den beiden Körpern an, und wie lange jeder auf die Zonen wartet, in
denen nur einer zugleich sein darf.

```text
$ sim-cli cell examples/cell.toml
```

| Schlüssel | Bedeutung |
| --- | --- |
| `time_s` | Wie lange sie fahren, ohne Angabe 60 s; an seiner Stelle `--time` |
| `min_clearance_m` | Was zwei Roboter einhalten müssen; näher oder in Berührung ist ein Fehler und Exitcode 1 |
| `[[robot]]` mit `name`, `machine`, `config`, `set` | Eine Maschine nach ID oder Datei, mit Konfiguration und geänderten Werten, wie bei einer Linie |
| `base_m`, `turn_deg` | Wo ihr eigener Nullpunkt im Raum steht und wie weit sie um z gedreht ist |
| `start_s` | Wann sie ihren ersten Zyklus beginnt |
| `[[zone]]` mit `name`, `centre_m`, `size_m`, `robots` | Ein Kasten, in dem nur einer der genannten Roboter sein darf |

Jeder Zyklus wird einmal simuliert, so wie er sich wiederholt, dann laufen alle nebeneinander. Ein Roboter fragt beim letzten Halt
seines Zyklus außerhalb einer Zone nach ihr, und zwar nach allen Zonen bis zum nächsten Halt außerhalb; wer zuerst fragt, fährt
zuerst. So blockieren sich zwei Roboter nie auf Dauer. Ein Roboter, der nie außerhalb einer Zone hält, kann nicht warten, und der
Befehl sagt es. Eine Zone ist wieder frei, wenn der letzte Körper sie verlassen hat.

**Der Abstand gilt für diese Zyklus- und Startzeiten.** Nur eine Zone hält zwei Roboter unabhängig vom Zeitablauf auseinander. Gestelle und
Kabel sind nicht betrachtet. In Python heißt es `cell`, über MCP `cell_of_robots`; die App hat es nicht.

### Eine Linie aus mehreren Maschinen

`sim-cli line LINIE.toml` rechnet mehrere Maschinen an denselben Bändern. In [`examples/line.toml`](../../examples/line.toml) greifen zwei Delta-Picker 90 zufällig kommende Teile je Minute:

```text
$ sim-cli line examples/line.toml --full 5 --lang de
way,kind,name,parts,lost,picked,picks_per_min,busy,pass_s,down,blocked,starved,oee
quick,belt,in,5397.0,5.2,,,,,,,,
quick,machine,first,,,3769.2,62.82,0.9861,0.9418,0.0000,0.0000,0.0139,0.9512
quick,machine,second,,,1622.4,27.04,0.4248,0.9426,0.0000,0.0000,0.5752,0.4094
Teile, die niemand genommen hat (95 % Vertrauen): 0.10 % (0.05 bis 0.15 %)
Griffe je Minute, alle Maschinen zusammen: 89.9 (89.0 bis 90.7)
...
Kleinster Abstand zweier Maschinen: first / second: 457 mm (1.85 s)
```

- **Der schnelle Weg** springt mit der Bewegungsplanung der Maschinen selbst von Durchlauf zu Durchlauf: acht Läufe zu je einer Stunde in einigen Sekunden. Jeder Lauf hat andere Teile; genannt wird der Mittelwert mit seinem 95-%-Vertrauensbereich. `--repeats` und `--time` ändern Anzahl und Dauer.
- **`--full S`** simuliert außerdem jede Maschine S Sekunden lang voll, alle im Gleichschritt: der kleinste Abstand zweier Maschinen, Effektivwert und Spitze jedes Motormoments. Die Durchläufe beider Wege stimmen auf 2 % überein.
- **`--size`** probiert die Anzahlen, Abstände und Bandgeschwindigkeiten aus `[size]` der Datei und nennt die wenigsten Maschinen, die sicher (99 %) höchstens den Anteil `max_loss` der Teile verlieren; `--write DATEI` schreibt diese Linie. Jede Linie bekommt weitere Läufe, höchstens 48, bis ihr Bereich auf einer Seite von `max_loss` liegt; eine, die dann noch offen ist, wird als unentschieden genannt und nicht genommen. Passt keine, ist der Rückgabewert 1. Eine Linie mit Puffern wird nicht ausgelegt. Ein Lauf dauert zehn Minuten, mit Störungen fünf ihrer Abstände und höchstens 28 Stunden.
- In der App hat der Reiter Auslegung den Abschnitt *Eine Linie aus mehreren Maschinen*: dieselben Zahlen, und *Voll simulieren* zeichnet die Linie auf und spielt sie in der 3D-Ansicht anstelle der Maschine ab. Das dauert länger als die gezeigte Zeit, deshalb eine Aufzeichnung und kein Livebild.
- **Puffer und Störungen**: Eine Maschine mit `into` legt in einen `[[buffer]]` ab und wartet, wenn er voll ist; eine mit `from` nimmt daraus und wartet, wenn er leer ist. Mit `mtbf_s` und `mttr_s` fällt eine Maschine zufällig aus: im Mittel nach so viel Laufzeit und für so lange (1 bis 1e9 s und 1 bis 1e6 s). Die Spalten zeigen, womit jede Maschine ihre Zeit verbringt: Arbeit `busy`, Störung `down`, blockiert `blocked`, ohne Teile `starved`, dazu `oee`, ihre Griffe im Verhältnis zu denen einer Maschine, die nie steht. In [`examples/line-buffer.toml`](../../examples/line-buffer.toml) stehen zwei Deltas mit einem Puffer dazwischen. Wie oft Ihre Maschinen stehen, wissen nur Ihre eigenen Aufzeichnungen: Die Werte des Beispiels sind erfunden.
- **Wie sicher das ist**: Hinter jedem Mittelwert steht der Bereich, in dem der wahre Wert mit 95 % Vertrauen liegt. Läufe ohne Verlust beweisen nicht, dass nie etwas verloren geht; der Bereich endet dann dort, was sie ausschließen können. Ein einzelner Lauf (`--repeats 1`) hat keinen Bereich, und der Text sagt es.
- Nicht dabei: ein gemeinsamer Zwischenkreis, Ausschuss, geplante Pausen und Teams, die nur eine Maschine zugleich reparieren.

Eine Liniendatei:

| Schlüssel | Bedeutung |
| --- | --- |
| `rule` | Wer ein Teil nimmt: `"first"` (Vorgabe) die erste am Band entlang, die kann, `"share"` jede der Reihe nach, `"nearest"` wer es zuerst greift |
| `seed`, `time_s`, `repeats` | Der Startwert für die Teile (1), wie lange ein Lauf dauert (3600 s) und wie viele Läufe (10) |
| `[[belt]]` `name`, `start_m`, `length_m`, `speed_m_s`, `ramp_s` | Ein Band entlang +x der 3D-Ansicht ab `start_m` ([0, 0, 0]) |
| `parts_per_min`, `arrival`, `min_spacing_m` | Wie viele Teile, `"even"` (gleichmäßig, Vorgabe) oder `"random"` (zufällig), und der kleinste Abstand von einem zum nächsten |
| `lateral_m`, `turn_rad`, `camera_error_m`, `kinds` | Wie weit neben der Bandmitte und wie stark verdreht ein Teil höchstens liegt, wie weit die Kamera danebenliegt, und die Sorten mit ihren Anteilen (`{ a = 1, b = 3 }`) |
| `[[machine]]` `name`, `machine`, `config`, `set`, `belt`, `at_m` | Eine Maschinen-ID oder Maschinendatei, ihre Konfiguration (die eine Tabelle `[conveyor]` braucht; Dateien werden neben der Liniendatei gesucht), Änderungen wie mit `--set`, ihr Band, und wo der Nullpunkt der Maschine daran steht. Bandgeschwindigkeit, Teile und Lage des Bands kommen aus der Linie |
| `from`, `into` | An einer Maschine: der Puffer, aus dem sie nimmt, anstelle von `belt` und `at_m`, und der, in den sie ablegt |
| `mtbf_s`, `mttr_s` | An einer Maschine, beide oder keiner: wie lange sie im Mittel zwischen zwei Störungen läuft und wie lange eine Reparatur dauert (1 bis 1e9 s, 1 bis 1e6 s) |
| `[[buffer]]` `name`, `capacity`, `start_parts`, `at_m` | Ein Speicher zwischen Maschinen: wie viele Teile er fasst, wie viele anfangs darin sind (0) und wo sie entnommen werden ([x, y, z]) |
| `turned`, `places` | Steht auf der anderen Seite des Bands (eine halbe Drehung); welche Sorten sie nimmt und wohin sie jede legt (`{ a = [0.1, -0.3, -0.8] }`), ohne den Schlüssel jede Sorte |
| `[[zone]]` `name`, `centre_m`, `size_m`, `machines` | Ein Raum, in dem immer nur eine dieser Maschinen sein darf; die anderen warten davor |
| `[size]` `machines`, `spacing_m`, `speed_m_s`, `max_loss` | Für `--size`: die kleinste und die größte Anzahl Maschinen, die zu probierenden Abstände und Bandgeschwindigkeiten und der Anteil der Teile, der verloren gehen darf |

## Die Form der Bewegungen wählen

`profile.shape` legt die Form jeder Bewegung von Stillstand zu Stillstand fest (`MoveTo`, die Abschnitte des Zyklus); ein `[[cycle.segment]]` kann mit `shape = "..."` seine eigene nennen:

- `"s-curve"` (Vorgabe): sieben Abschnitte, der Ruckgrenzwert voll genutzt.
- `"sin2"`: Die Geschwindigkeit steigt über jeder Rampe wie sin² (Bestehorn); die größte Beschleunigung ist (π/2) v / T_Rampe, der Ruck innerhalb der Rampe glatt.
- `"poly345"` und `"poly4567"`: die Polynom-Bewegungsgesetze der VDI 2143, die die ganze Bewegung ohne Konstantfahrt durchlaufen; 4-5-6-7 beginnt und endet auch ohne Ruck. Größte Geschwindigkeit 1,875 h / T und 2,1875 h / T für eine Bewegung um h in T.

```text
$ sim-cli analyze t-gantry --set 'profile.shape = "sin2"'
$ sim-cli analyze delta-d3 --set 'profile.shape = "poly4567"' --set profile.deceleration_ratio=0.8
```

`profile.deceleration_ratio` bremst mit einem Anteil der Beschleunigungsgrenzwerte (S-Kurve und sin² bremsen dann auf einer eigenen Rampe). Einer Achse, die gegen die Schwerkraft hebt, geben `profile.vertical_axis = "z"` (`"-z"`, wo oben die Minusrichtung ist) und `profile.up_acceleration_ratio` nach oben weniger Beschleunigung als nach unten: Eine Bewegung nach oben beschleunigt sanft und bremst hart, eine nach unten umgekehrt.

Trajektorien (`--trajectory`, geplante Bahnen, die Stützpunkte eines Abschnitts) laufen auf einem kubischen Spline durch ihre Posen, dessen Beschleunigung stetig ist (`profile.trajectory_spline = "c2"`); `"hermite"` fährt die Kurve wie vor dem 14. November 2026, deren Beschleunigung an jeder Pose springt.

## Regler einstellen und Input Shaping nutzen

Die Verstärkungen stehen in `[drive]`: `kv_1_s` (Lageverstärkung Kv), `velocity_kp_nm_s_rad` und `velocity_tn_s` (Drehzahlregler: Verstärkung Kp und Nachstellzeit Tn), `current_kp_v_a` und `current_tn_s` (Stromregler). Die drei folgenden Befehle geben ein Testsignal nur auf den Lagesollwert, ohne Vorsteuerung. Sie zeigen also die Regelkreise selbst.

**Reibungsvorsteuerung.** `effects.friction_feedforward` gibt Reibung auf die Momentenvorsteuerung, damit der Integrator des Drehzahlreglers sie nicht aufbauen muss, während die Achse fährt. `drive.friction_feedforward_model` sagt, welche: `"characteristic"`, die Punkte `drive.friction_feedforward_*`, die ein Antrieb bei konstanten Drehzahlen aufnimmt, oder `"machine"`, die Reibung des eigenen Modells der Maschine entlang der geplanten Bewegung (Führungen, Motorwelle, Getriebe, Gelenke, Umlenkrollen, Energiekette); im Halt bleibt sie stehen, wie die Führung selbst hält. Mit `"machine"` ist sie in den meisten mitgelieferten Konfigurationen eingeschaltet, dort, wo das Werkzeug mit ihr besser folgt (Schleppfehler der Einzelachse 134 µm auf 81 µm, des T-Portals 273 µm auf 194 µm; der Kugelgewindeachse 76,8 µm auf 31,3 µm und ihr Einschwingen an der Aufnahme 42,5 µm auf 7,4 µm); die [Validierung](validierung.md#reibungsvorsteuerung-in-den-mitgelieferten-konfigurationen) hat die Tabelle für jede Konfiguration und warum der H4 sie aus lässt. Eine Vorsteuerung ändert die Reserven des Regelkreises nicht. Ausprobieren an jeder Konfiguration mit `--set effects.friction_feedforward=true --set 'drive.friction_feedforward_model="machine"'`.

**Eine Zeile je Achse:**

```text
$ sim-cli tuning t-gantry
axis,rise_time_s,overshoot,settling_time_s,bandwidth_hz
x,0.02775,0.0677,0.47625,19.200
z,0.05025,0.0081,0.08750,10.001

$ sim-cli tuning t-gantry --set drive.kv_1_s=150
axis,rise_time_s,overshoot,settling_time_s,bandwidth_hz
x,0.01300,0.3803,0.50000,22.271
z,0.00625,0.3362,0.05050,46.202
```

| Spalte | Einheit | Bedeutung |
| --- | --- | --- |
| `rise_time_s` | s | Anstiegszeit: von 10 % bis 90 % eines Sprungs von 1 mm |
| `overshoot` | Anteil | Überschwingen: größter Ausschlag über den Sprung hinaus, als Anteil des Sprungs |
| `settling_time_s` | s | Einschwingzeit: Danach bleibt das Werkzeug innerhalb von 2 % des Sprungs |
| `bandwidth_hz` | Hz | Bandbreite: Frequenz, bei der der Betrag des Führungsfrequenzgangs erstmals unter 1/√2 fällt. Leer, wenn das bis 200 Hz nie geschieht |

Mit Kv = 45 1/s (50 bis zum 22. November 2026, als der geschlossene Kreis von X über seiner Gestelleigenschwingung oberhalb von 1/√2 blieb und seine Bandbreite 20,5 Hz las) verhält sich der Lageregelkreis wie ein Verzögerungsglied erster Ordnung mit der Zeitkonstante 1/Kv: Anstiegszeit 2,2 / Kv = 49 ms und Bandbreite etwa Kv / 2π = 7 Hz. Z steigt in 50 ms an; seine Verstärkung fällt etwas später unter 1/√2, bei 10 Hz. In X enthält die Werkzeugposition das Schwanken des Gestells: Der Sprung regt die schwach gedämpfte Eigenschwingung des Gestells (etwa 21 Hz) an. Daher kommen die 6,8 % Überschwingen und die 0,48 s, bis das Werkzeug innerhalb von 2 % bleibt. Mit Kv = 150 schwingt X um 38 % über.

**Stabilitätsreserven der Drehzahlregelkreise.** `margins` misst den Drehzahlregelkreis jedes Motors aufgeschnitten: Zu dem Moment, das der Regler fordert, kommt ein sinusförmiges Moment hinzu, während die Maschine ihre Startpose hält, und die Antwort des Reglers ergibt den Frequenzgang des offenen Kreises L bei 60 Frequenzen von 10 Hz bis 2 kHz (so arbeitet auch die Messfunktion eines Antriebs). Wo \|L\| bei 10 Hz noch unter 1 liegt (die Integratoren legen den Durchtritt tiefer), misst sie im selben Abstand weiter nach unten, bis \|L\| > 1 ist, höchstens bis 1 Hz. Zwischen zwei dieser Punkte, 9,4 % auseinander, kann sich eine scharfe Resonanz verstecken: Die Resonanzen der Maschine in der Startpose (`sim-cli modes`) werden mitgemessen, und wo sich L oder die Strecke (Motormoment zu Drehzahl) von einem Punkt zum nächsten um mehr als 30° dreht oder um mehr als 3 dB ändert, wird auch ihre Mitte gemessen, in bis zu acht Runden, bis die Punkte 0,1 % auseinander liegen. Auf den Standardkonfigurationen kommen so einige Punkte hinzu, und die Reserven bleiben nahezu, wie sie waren. Gemessen werden von all diesen Punkten nur die, die über eine Reserve entscheiden; welche das sind, zeigt vorher ein kurzer Gleitsinus:

```text
$ sim-cli margins t-gantry
run,motor,crossover_hz,phase_margin_deg,gain_margin_db,peak_sensitivity,peak_frequency_hz,play_margin_db,result
,a,40.8,79.7,19.54,1.190,231.7,,ok
,b,40.2,80.7,19.96,1.190,211.8,,ok
start.pose=[0.1 0.05],a,45.6,82.3,19.45,1.212,211.8,,ok
start.pose=[0.1 0.05],b,46.4,80.0,19.96,1.187,231.7,,ok
start.pose=[0.9 0.35],a,40.4,80.1,19.59,1.195,211.8,,ok
start.pose=[0.9 0.35],b,40.7,80.2,19.87,1.187,231.7,,ok
start.pose=[0.9 0.05] effects.payload=false,a,49.5,78.6,19.62,1.196,231.7,,ok
start.pose=[0.9 0.05] effects.payload=false,b,48.8,81.9,19.74,1.200,253.5,,ok
...
Motor A: least over the poses the cycle stops at: 78.56 deg start.pose=[0.9 0.05] effects.payload=false, 19.45 dB start.pose=[0.1 0.05] (phase margin, gain margin, then the margin across the backlash, each at its pose)
Motor B: least over the poses the cycle stops at: 79.96 deg start.pose=[0.1 0.05], 19.74 dB start.pose=[0.9 0.05] effects.payload=false (phase margin, gain margin, then the margin across the backlash, each at its pose)

$ sim-cli margins single-axis --bands
run,motor,crossover_hz,phase_margin_deg,gain_margin_db,peak_sensitivity,peak_frequency_hz,play_margin_db,result
,m,85.8,71.3,14.54,1.352,231.7,,ok
start.pose=[0.9] effects.payload=false,m,85.6,72.3,14.68,1.358,193.6,,ok
belt.damping_n_s_m=50.0,m,84.9,71.1,14.53,1.355,231.7,,ok
belt.damping_n_s_m=200.0,m,86.2,71.5,14.56,1.355,211.8,,ok
...
```

| Spalte | Einheit | Bedeutung |
| --- | --- | --- |
| `run` | | Leer für die Konfiguration, wie sie ist, in ihrer Startpose; `start.pose=[...]` für jede andere Pose, an der der Zyklus hält (die Ziele aus `cycle.segment`, jedes einmal, mit der Nutzlast, die der Zyklus dort hat; erreicht er eine Pose mit und ohne Nutzlast, steht sie zweimal da, die ohne Nutzlast als `start.pose=[...] effects.payload=false`); mit `--bands` eine Zeile je Motor für jeden Wert aus `[bounds]` an seiner unteren und an seiner oberen Grenze, in der Startpose. Bei mehreren Posen nennt stderr je Motor die kleinste Phasenreserve, Amplitudenreserve und Reserve über das Spiel über sie, jede mit ihrer Pose |
| `crossover_hz` | Hz | Durchtrittsfrequenz, bei der \|L\| = 1 ist, die mit der kleinsten Phasenreserve. Unter 10 Hz, wo die Messung nach unten weitergegangen ist (Motor A des T-Portals mit der Coulomb-Reibung der Motoren an der oberen Grenze: 7,7 Hz, 95,4°). Leer, wie auch `phase_margin_deg`, wo der Kreis bis hinab zu 1 Hz keinen Durchtritt hat; das Ergebnis ist dann das der Amplitudenreserve allein |
| `phase_margin_deg` | ° | Phasenreserve: der Winkel zwischen L und −1 dort: 180° plus die Phase von L (die Phase ohne Sprünge verfolgt), um ganze Umdrehungen auf −180° bis 180° gebracht, gleich welches Vorzeichen, die kleinste über die Durchtritte (eine Resonanz, die \|L\| über 1 hebt, nachdem die Phase −180° innerhalb des Einheitskreises durchlaufen hat, tritt fern von −1 wieder durch: die Kupplung der Linearmotorachse an der unteren Grenze ihrer Dämpfung, dort 68° bei 1,7 kHz); negativ, wo L −1 umläuft (`gain_margin_db` negativ): der Kreis ist instabil |
| `gain_margin_db` | dB | Amplitudenreserve: um wie viel die Verstärkung steigen darf, bis L −1 erreicht, an der ungünstigsten Stelle, an der die Phase durch −180° fällt und die kein späteres Steigen durch −180° mit \|L\| > 1 aufhebt (eine Nyquist-Zählung, die netto: ein Fallen und ein Steigen jenseits von −1 heben einander auf, gleich in welcher Reihenfolge; unterhalb des Durchtritts ist das die bedingt stabile Art); negativ, wo dort \|L\| > 1 ist (instabil); `inf`, wenn es bis 2 kHz keine solche Stelle gibt |
| `peak_sensitivity` | | Das größte \|1 / (1 + L)\|: 1 durch den kürzesten Abstand von L zu −1. Bis 2 heißt mindestens 6 dB und 29° |
| `peak_frequency_hz` | Hz | Wo es am größten ist |
| `play_margin_db` | dB | Mit `effects.gearbox_backlash`: um wie viel die Verstärkung steigen darf, bis der Kreis über das Spiel hämmern kann, aus einem Zeitlauf ohne Reibung, der die Schwingung bei hoher Verstärkung anstößt und die Verstärkung senkt, bis sie erlischt. Leer, wo nicht das Spiel die Verstärkung begrenzt oder der Motor keines hat. Wird angegeben, nicht bewertet: über `result` entscheidet der Zeitlauf. Die Werkzeugdrehung des Fünfgelenks: 5,12 dB bei den ausgelieferten 0,038 N m s/rad (sie kann ab 0,068 hämmern, mit ihrer Reibung zwischen 0,12 und 0,15) |
| `result` | | `ok`, oder `FAIL`, wo eine Reserve negativ ist oder die Messung nicht gültig: Der Kreis lief dabei in seine Momentengrenze oder bewegte sich von selbst (schwang). Dann ist der Kreis instabil, und seine Reserven sind `NaN`. Ebenso `FAIL`, wo der Kreis über das Getriebespiel hämmert: Innerhalb des Spiels sieht die Messung nur den Rotor, und die Reserven können gut aussehen. Mit `effects.gearbox_backlash` wird darum jeder Kreis in Ruhe zusätzlich mit einem Gleitsinus vom Nennmoment seines Motors angestoßen und 0,3 s beobachtet; einer, der weiter von Flanke zu Flanke schwingt (und ohne Spiel nicht), wird auf stderr genannt, z. B. `Motor Werkzeugdrehung: hämmert über das Getriebespiel bei 415 Hz, 0.25 N m` (die Frequenz und die Spitze des Moments, das der Regler fordert), die Werkzeugdrehung des Fünfgelenks bei 0,15 N m s/rad |

Die Drehzahlverstärkungen der Standardkonfigurationen wurden damit gewählt: mindestens 35° Phasenreserve und 6 dB Amplitudenreserve in jedem Lauf von `--bands`, auch mit `--set effects.motor_friction=false --set effects.guide_friction=false` (die Reibung dämpft den Kreis nahe dem Stillstand, wie bei der Messung, die die Maschine hält, aber nicht bei Konstantfahrt). Ergebnis (27. Dezember 2026, mit den benannten Teilen, die die Konfigurationen seither haben): T-Portal 0,029 N m s/rad, mindestens 68,3° und 18,6 dB, ohne Reibung 41,0° und 17,4 dB; Einzelachse 0,05, 59,1° und 13,5 dB, ohne Reibung 45,7° und 12,5 dB; EXCT-30 0,45, 51,2° und 10,9 dB, ohne Reibung 44,7° und 10,3 dB. Eine Verstärkung von 0,08 ließ an den leichteren Läufern der Teile davor dem T-Portal 12° und 2 dB (Motor B pendelte bei Konstantfahrt im Getriebespiel) und der Einzelachse 1° und 0,3 dB (sie wurde mit dem Riemen an seiner steifsten Grenze instabil).

**Die Verstärkungen über alle Posen prüfen.** `sim-cli margins MACHINE --all-poses` oder
`margins(config, all_poses=True)` in Python prüft die Nennwerte und jede einzelne Parametergrenze an jeder
unterschiedlichen Zykluspose mit ihrem Lastzustand, wie beim Einstellen auch mit abgeschalteter Reibung.
Die CLI meldet Instabilität oder verfehlte Einstellziele als Fehler (35° bei vorhandenem Durchtritt und 6 dB).
Das schnellere `--bands` prüft die Grenzen am Start und bewertet die Stabilität. Beide Verfahren können
Kombinationen, Zwischenpositionen und sehr schmale Resonanzen übersehen. An den acht Eckpunkten von
Riemendämpfung, Riemensteifigkeit und Getriebesteifigkeit behält das T-Portal mit 0,029 N m s/rad ohne Reibung
42,3° und 17,2 dB.

**Die Verstärkungen finden: `sim-cli tune`.** `tune MASCHINE [--phase-margin GRAD] [--gain-margin DB] [--no-notch] [--bands] [--corners SCHLÜSSEL]` leistet per Programm, was der Absatz davor von Hand tat. Für jeden Motor, in der Reihenfolge, in der die Maschine sie führt, sucht es die größte `drive.velocity_kp_nm_s_rad`, bei der die kleinste Phasenreserve und die kleinste Amplitudenreserve über alle Posen des Zyklus (die Startpose und jedes Ziel von `cycle.segment`, wie `margins` sie nimmt) die Ziele erreichen (35° und 6 dB, das Paar, an dem die mitgelieferten Konfigurationen gemessen werden) und der Kreis in jeder Pose stabil ist (`result` `ok` in `margins`). Es beginnt bei der Verstärkung der Konfiguration, verdoppelt oder halbiert sie bis zu achtmal, bis die Ziele erreicht und verfehlt sind, und halbiert dann sechsmal das Intervall (1,1 % Auflösung): höchstens 15 Messungen je Motor, jede misst alle Motoren in jeder Pose, mit der Reibung der Konfiguration und noch einmal ohne Motor- und Führungsreibung (die Schalter, an denen die Tests `margins` messen: `effects.motor_friction` und der erste von `effects.guide_friction`, `joint_friction`, `winch_friction`, `dancer_friction`, den die Konfiguration hat; Reibung dämpft den Kreis nahe dem Stillstand, nicht aber in der Fahrt), eine Verstärkung muss die Ziele also in beiden erreichen (die kleinsten Reserven der Tabelle gelten über beide Durchgänge, die Pose des zweiten heißt `friction=off ...`; eine Konfiguration, die schon ohne Reibung ist, wird einmal gemessen). `drive.velocity_tn_s` bleibt. `drive.kv_1_s` bleibt beim Wert der Konfiguration, wo die Verstärkung steigt, und sinkt, wo sie fällt, damit der Lageregler seine eigene Reserve Kp/J (Tn + 1/Kv) behält (der Neuabgleich des Katalogs tut dasselbe mit der Untergrenze 1,25); `tune` gibt die Zeilen der geänderten Schlüssel aus, die `--set`-Wörter stehen auf dem Fehlerkanal. Die Motoren wirken über die Mechanik aufeinander; nach dem letzten Motor werden deshalb alle Motoren mit allen abgestimmten Verstärkungen noch einmal gemessen, und ein Motor, der dabei die Ziele verfehlt, wird um 20 % gesenkt (höchstens viermal) und genannt. Die ausgegebenen Verstärkungen sind die der letzten Messung. Wo keine Verstärkung die Ziele erreicht (oder die gemeinsame Prüfung nach vier Runden scheitert), sagen die Zeilen `FAIL`, der Code ist 1, und die Verstärkungen sind die besten gefundenen. Die Standardsuche verwendet Nennwerte. Mit `--bands` prüft das Programm die Verstärkungen über die einzelnen Parametergrenzen und senkt sie bei Bedarf. Mit `--corners` und einer durch Kommas getrennten Liste kommen gemeinsame Eckpunkte hinzu. Die resultierenden Einstellungen lassen sich mit `margins --bands` prüfen (die Einzelachse: `tune` ergab 0,042 gegen die damals mitgelieferten 0,025, die über ihre Grenzen 50° und 10,8 dB hielten, wo 0,042 30° und 6,0 dB hielt; das Rotationsmesser 0,33 gegen 0,20, über seine Grenzen 26° und 5,4 dB gegen 43° und 10,0 dB; diese Zahlen sind von vor dem 25. November 2026, als `tune` nur die Reibung der Konfiguration nahm: die 0,049 und 0,051 des T-Portals gegen die damals mitgelieferten 0,037 ließen ohne Reibung 33°, deshalb ist die mitgelieferte Verstärkung niedriger). Die Tabelle hat je Schlüssel `before` und `after` und die kleinste Phasen- und Amplitudenreserve über die Posen vorher und nachher, je mit der Pose; es wird keine Datei geschrieben. Anders als `tuning`, das nur Sprung- und Frequenzantwort einer Achse misst, ändert `tune` die Verstärkungen und misst die Kreise. Sperre (Notch): für jeden Motor der Reihe nach, wo die Amplitudenreserve seine Verstärkung begrenzt (die nächsthöhere Verstärkung verfehlt sie) und zwar an einer Resonanz (die Sensitivität der nächsthöheren Verstärkung hat ihren Höchstwert bei einer Eigenfrequenz der Maschine oder bis zum 1,5-fachen darüber), setzt `tune` die Sperre (`effects.notch_filter`, `drive.notch_frequency_hz`) auf die Eigenform der Maschine, die den Höchstwert macht (die höchste, die `sim-cli modes` in dieser Pose bei oder unter ihm meldet; auf dem Höchstwert selbst verzögert eine Sperre den Kreis dort, wo er schon dreht), 0,7 mal so breit wie deren Frequenz (das von Hand abgestimmte Verhältnis der fliegenden Säge), sucht die Verstärkung erneut und behält die Sperre nur, wo die Verstärkung mit ihr mindestens 15 % höher ist; die `--set`-Wörter enthalten sie dann. `--no-notch` lässt sie weg. Der Schalter gehört der ganzen Maschine: wo eine Sperre bleibt, ist er an, und jeder Motor ohne eine bekommt in den `--set`-Wörtern `drive.<id>.notch_frequency_hz=0` (0 Hz ist keine Sperre); diese legen den eigenen Schlüssel eines Motors an, wo die Konfiguration ihn nicht hat. In der App steht es im Reiter Inbetriebnahme (Regler abstimmen: die Reserven, mit oder ohne Sperre, und ein Knopf, der das Ergebnis in die Konfiguration übernimmt), in Python ist es `tune`, über MCP `tune_loops`.

**Die Sprungantwort als Kurve:**

```text
$ sim-cli step t-gantry --axis-index 0
time_s,setpoint,response
0.000000,1.000000000e-3,0.000000000e0
0.000250,1.000000000e-3,8.595624212e-13
0.000500,1.000000000e-3,3.095371459e-9
...
```

`--axis-index N` (0 ist die erste Achse; `--axis` benennt wie bei jedem Befehl eine Katalogachse), `--size M` (Standard 0.001 m), `--time SECONDS` (Standard 0.5). `response` ist die Werkzeugposition bezogen auf die Stelle, an der das Werkzeug stand, mit vier Werten je Millisekunde.

**Der Führungsfrequenzgang:**

```text
$ sim-cli bode t-gantry --axis-index 0 --count 8
frequency_hz,gain,gain_db,phase_deg
1.0000,9.943678e-1,-0.049,-11.883
2.1317,9.896735e-1,-0.090,-22.138
4.5440,8.990162e-1,-0.925,-41.913
9.6863,7.555704e-1,-2.435,-74.144
20.6478,5.499561e-1,-5.193,155.537
...
```

`gain` ist die Amplitude des Werkzeugs geteilt durch die Amplitude des Sollwerts. Die Phase, die über −180° hinaus dreht (155,5° bei 20,6 Hz), ist die Eigenschwingung des Gestells, die in der Werkzeugposition enthalten ist. Optionen: `--from HZ` (1), `--to HZ` (200), `--count N` (40), `--amplitude M` (0.0005 m).

**Die Mechanik ohne Regelung:**

```text
$ sim-cli sweep single-axis --from 20 --to 200 --count 12
frequency_hz,gain_rad_s_per_nm,phase_deg
20.0000,4.118754e1,-80.114
...
24.6569,3.311692e1,-80.452
```

Ein sinusförmiges Moment an einem Motor, zusätzlich zu den Haltemomenten, gemessen an der Drehzahl dieses Motors. Riemenresonanzen zeigen sich als Spitzen; die Last, die gegen den gehaltenen Motor schwingt, zeigt sich als Einbruch. Optionen: `--motor N` (Index, 0 ist der erste), `--from` (5), `--to` (500), `--count` (120), `--amplitude NM` (1,5 N m oder 40 % des Spitzenmoments des Antriebs, wo das weniger ist). Frequenzen müssen über null liegen: `--from 0` wird abgelehnt (`Konfigurationswert liegt außerhalb des gültigen Bereichs: frequency`). Bei eingeschalteter Reibung misst eine kleine Amplitude vor allem die Haftreibung und das weiche Umkehrspiel der Getriebe (Lost Motion): Bei 0,05 N m zeigt die Einzelachse mehrere flache Einbrüche zwischen 15 und 57 Hz statt ihres einen bei etwa 84 Hz. Die voreingestellte Amplitude findet ihn an jedem Motor beider Standardkonfigurationen und von `exct-30.toml` (20,9 Hz am T-Portal, 21,8 Hz an der EXCT-30, 81,1 Hz an der Einzelachse; dort senken Spiel, Lost Motion, Schleppmoment und Reibung ihn zusammen um eine Stufe des Frequenzgangs, von 84,3 Hz). Eine größere ist nicht besser: Bei 2 N m zeigt die Einzelachse ihren Einbruch bei 72 Hz. Die Zeilen dürfen in beliebiger Reihenfolge der Frequenz stehen, und `--from` darf über `--to` liegen. Jede Frequenz wird gemessen, wenn die Antwort eingeschwungen ist: Ein Fenster aus ganzen Perioden (mindestens 0,2 s und 5 Perioden) ist eingeschwungen, wenn seine beiden Teile (der erste aus einer geraden Zahl von Perioden, damit eine Antwort, die sich alle zwei Perioden wiederholt, wie es nichtlineare Gelenke geben, als eingeschwungen zählt) Verstärkung und Phase innerhalb von 10 % des Hubs der Drehzahl (ihrer Amplitude als Sinus) gleich ergeben: Eine eingeschwungene Antwort, linear oder nicht (die Oberschwingungen der Reibung fallen über ganze Perioden heraus), hat in jeder ganzen Zahl von Perioden dieselbe komplexe Verstärkung, und der Wert des Fensters liegt dann innerhalb von 5 % von dem jeder Hälfte. Gegen den Hub und nicht gegen die Antwort selbst, weil die Antwort an einem Einbruch fast null ist, während eine beim Start angeregte Mode noch mit ihrer eigenen Frequenz schwingt. Die voreingestellten Frequenzgänge von 16 Maschinen, darunter die Linearachsen, behalten jede Verstärkung, die sie hatten. Ein Fenster, das nicht eingeschwungen ist, zählt zum Einschwingen, und das nächste wird gemessen, bis zwei eingeschwungene Fenster nacheinander übereinstimmen (bis zu 10 Fenster). Vor dem 13. Dezember 2026 wurde das erste Fenster genommen, wie es war: Das Malteserkreuzgetriebe las bei 6,8 Hz 43 rad/s je N m, wo es bei 15 einschwang. Die Prüfung fängt nicht alles: Die Kniehebelpresse las bei 139 Hz damals in ihrem ersten Fenster noch 0,31, wo sie über die vierfache Zeit bei 2,36 einschwang, da ihre große Anlaufbewegung die Hälften innerhalb von 10 % des Hubs übereinstimmen ließ. Nur von konstanten Momenten gehalten, kann eine Maschine bei manchen Frequenzen dorthin driften, wo ihr Modell keine Antwort hat (eine Parallelplattform, in eine singuläre Stellung gekippt: der voreingestellte Frequenzgang des Hexapods mit Drehantrieben zwischen 5 und 8,9 Hz), oder von Stellung zu Stellung wandern und nie einschwingen (derselbe Frequenzgang bis 14,2 Hz, wo eine Änderung der Frequenz um ein Millionstel ihrer selbst die Verstärkung von 83 auf 69 änderte: sein eigener Frequenzgang, gegen seine Konfiguration angepasst, las × 0,696 ± 0,115 statt × 1, jetzt × 1,000 ± 0,043). Diese Frequenzen fehlen in den Zeilen und werden auf dem Fehlerkanal genannt („Im Frequenzgang ausgelassen, ...: 5.00, 5.20 Hz“); fehlt jede Frequenz, wird der Frequenzgang abgelehnt. Die voreingestellten Frequenzgänge, die dadurch Zeilen verloren: der Planarmotor 120 auf 83, der Hexapod mit Drehantrieben auf 96, der ebene Seilroboter auf 101, der Tripod und das Regalbediengerät auf 118, der Hexapod, der räumliche Seilroboter und das SCARA-Paar auf 119; die übrigen behalten alle 120. Die App nennt sie unter ihrer Tabelle, die Webseite neben ihrem Status; in der App hat ein Motor, bei dem jede Frequenz fehlt, keine Linie und wird dort genannt, und der Frequenzgang wird nur abgelehnt, wo das bei jedem Motor so ist, jeder Motor genannt.

**Die Bandsperre:** `--set effects.notch_filter=true`, mit `drive.notch_frequency_hz` und `drive.notch_bandwidth_hz`. Sie wirkt auf den Momentensollwert.

**Input Shaping.** Ein ZVD-Shaper verteilt jeden Sollwert auf drei Stufen im Abstand einer halben Schwingungsperiode, sodass sich die Schwingungen, die sie anregen, gegenseitig auslöschen:

```text
--set effects.input_shaping=true --set profile.shaper_frequency_hz=25 --set profile.shaper_damping=0.03
```

`profile.shaper_type` wählt den Shaper: `"zv"` (zwei Stufen, der kürzeste, lässt 20 % neben der Frequenz 31 % übrig), `"zvd"` (Vorgabe, drei Stufen, 10 %), `"zvdd"` (vier, 3 %), `"ei"` (drei Stufen, lässt V = `profile.shaper_ei_tolerance` bei der Frequenz und etwa höchstens V über ±20 %) und `"ei2"` (Zwei-Höcker-EI, vier Stufen, ein breiteres Band innerhalb V). Weitere Resonanzen gehören in `profile.shaper_modes`, jede mit den anderen gefaltet, und können nur auf einige Achsen wirken; `profile.shaper_axes` begrenzt den ersten und zweiten Shaper ebenso. Eine geformte Achse läuft einer ungeformten nach, eine gerade Bahn durch beide wird krumm: Das Regalbediengerät, dessen Fahrwerk geformt ist und dessen Hubwerk nicht, verlässt eine geplante Gerade bei 2,5 m/s um bis zu 0,13 m (der Bahnfehler der Analyse ist der des Werkzeugs gegen seine Sollwerte und enthält das nicht):

```text
--set 'profile.shaper_axes = ["x"]' --set 'profile.shaper_modes = [{ frequency_hz = 42.0, damping = 0.02, type = "ei", axes = ["z"] }]'
```

Stellen Sie die Frequenz auf die Resonanz des Werkzeugs ein. Am T-Portal ändert sie sich mit der Z-Höhe. Mit `--set effects.shaper_follows_pose=true` (Input Shaper folgt der Pose) übernimmt der Shaper die Frequenz deshalb von der Maschine an der geplanten Pose. Der Shaper nimmt die tiefste Eigenschwingung, die die Maschine meldet, am T-Portal das Gestell, das mit dem Schlitten darauf schwankt (18,7 Hz bei z = 0,05 m und 20,1 Hz bei z = 0,15 m für die Standardkonfiguration bei x = 0,9 m, aus `sim-cli modes t-gantry --axis-index 1 --points 11 --set 'start.pose=[0.9,0.35]'`). Die Einzelachse meldet ihren Schlitten am Riemen (62,5 Hz bei x = 0,5 m). Ein zweiter Shaper (`profile.shaper2_frequency_hz` über 0) folgt ebenso der zweiten Eigenform der Maschine: am T-Portal der Schlitten, der gegen das Gestell schwankt, während die Z-Achse sich neigt, 30,6 Hz bei z = 0,05 m.

**Resonanzen über dem Hub**, um die Shaper-Frequenzen zu wählen: `modes` fragt die Maschine an `--points` Stellen (21, wenn nicht angegeben) über den Hub einer Achse (`--axis-index`, sonst die erste) nach ihren Eigenformen; die übrigen Achsen stehen in der Startpose. Eine Maschine, die keine meldet, schreibt nur die Spalte `position`. Das Bedienfeld Reglereinstellung der App zeichnet dasselbe über die gemessene Achse, unter den eingestellten Shaper-Frequenzen.

```text
$ sim-cli modes t-gantry --axis-index 1 --points 3
position,mode1_hz,mode1_damping,mode2_hz,mode2_damping,mode3_hz,mode3_damping,mode4_hz,mode4_damping
0.000000,17.5366,0.02269,27.8748,0.03631,72.5457,0.08616,115.6824,0.05252
0.250000,20.5272,0.01640,51.3317,0.04206,84.0044,0.07587,203.0705,0.02510
0.500000,19.1571,0.01580,33.8239,0.02878,76.1798,0.08369,92.3573,0.07107
```

Die Z-Achse ist dort am steifsten, wo ihr Schwerpunkt am Schlitten hängt (hier bei z = 0,3 m), und jede Eigenform steigt zu dieser Stelle hin an (mit `--points 11` erreicht die zweite dort 52,1 Hz).

Was es am Zyklus der EXCT-30 bewirkt. In der Konfiguration ist der Shaper eingeschaltet, mit festen 25 Hz und einem zweiten bei 17,5 Hz; der erste Lauf schaltet beide ab:

```text
$ sim-cli analyze t-gantry --config crates/machine-t-gantry/exct-30.toml --set effects.input_shaping=false
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,...,path_error_peak_m,...,dwell_error_peak_m
a,1.852000,...,5.396e-4,...,6.349e-5

$ sim-cli analyze t-gantry --config crates/machine-t-gantry/exct-30.toml
a,2.048000,...,4.456e-4,...,4.027e-5
```

Mit den Shapern steht das Werkzeug beim Verweilen 0,040 mm neben seinem Ziel statt 0,064 mm, und der Zyklus dauert 2,048 s statt 1,852 s.

Das Nachschwingen des Werkzeugs nach einer Verfahrbewegung ist das Signal `axis.x.tool_deflection` aus `run`.

**Eine zweite Resonanz.** `--set profile.shaper2_frequency_hz=62` fügt einen zweiten ZVD-Shaper hinzu (Dämpfung `profile.shaper2_damping`), mit dem ersten gefaltet: neun Kopien des Plans statt drei, und jede Bewegung endet um beide Perioden später. Ein Shaper bei f_s lässt von einer ungedämpften Eigenschwingung bei f den Anteil cos²(π f / (2 f_s)) übrig: einer bei 25 Hz lässt 53 % einer Eigenschwingung bei 62 Hz, beide zusammen lassen von keiner etwas (der Test `a_second_shaper_suppresses_a_second_resonance_by_the_zvd_formula`). 0, wie in den beiden Standardkonfigurationen, heißt kein zweiter Shaper; die EXCT-30 hat einen bei 17,5 Hz. Er bleibt bei seiner Frequenz, wenn der erste der Pose folgt. `optimise` probiert ihn dort, wo eine schnellere Einstellung mit dem Shaper noch allein an `settling` scheitert, bei dieser Frequenz oder, wo sie 0 ist, bei der Resonanz, die die Maschine an der Startpose meldet, wenn diese mehr als 10 % von der Frequenz des ersten Shapers abweicht.

**Feldbus-Totzeit und Jitter.** `--set effects.fieldbus_delay=true` lässt die Antriebe die Motorsollwerte `profile.fieldbus_delay_cycles` Profiltakte zu spät verwenden. `--set effects.fieldbus_jitter=true` (Feldbus-Jitter der Sollwerte) lässt jedes Telegramm 0 bis `profile.fieldbus_jitter_cycles` Takte länger brauchen, gleichverteilt und in jedem Lauf gleich (aus `drive.noise_seed`); ein verspätetes Telegramm lässt den Antrieben das vorige. Bei 1 m/s an der Einzelachse legt ein Takt Jitter den Lagesollwert des Antriebs 0 oder 0,25 rad zurück, je zur Hälfte: ein Effektivwert von 0,18 rad. Das geht mit und ohne die Totzeit.

Grenzen bei dieser Aufgabe:

- Der Sprung ist 1 mm groß. Bei eingeschalteter Reibung zeigt er auch die Haftreibung.
- Der Shaper behandelt höchstens zwei Resonanzen (`profile.shaper2_frequency_hz`, oben). Die Eigenschwingung des Gestells und die Steifigkeit der Regelkreise stecken nicht in der Frequenz, die die Maschine meldet.
- Der Sollwert jeder Bewegung endet eine Schwingungsperiode später. Wo der Zyklus verweilt oder der Greifer arbeitet, warten beide auf den geformten Sollwert. Der Zyklus oben ist deshalb 196 ms länger: zwei Verweilzeiten, jede wartet etwa eine Periode jedes Shapers (1/25 s + 1/17,5 s = 97 ms). Segmente ohne Verweilzeit und ohne Greiferaktion laufen nach Plan weiter.
- Der größte Teil des Bahnfehlers an der EXCT-30 entsteht, weil das Gestell unter den Beschleunigungskräften nachgibt (0,54 mm Spitze ohne die Shaper, 0,45 mm mit ihnen). Dagegen richtet ein Shaper, der auf die Resonanz des Werkzeugs eingestellt ist, wenig aus.
- Es wurde mit keinem realen Antrieb verglichen. Antriebshersteller dokumentieren ihre internen Filter nicht, und die Totzeiten hier sind ganze Takte. Der Feldbus kann Jitter haben (oben), die Regelkreise im Antrieb selbst haben keinen.
- Die Reserven werden mit einem Zehntel des Nennmoments gemessen. Nahe dem Stillstand dämpft die Coulomb-Reibung des Motors (über 0,5 rad/s geglättet) den Kreis bei dieser Amplitude, die Reserven sind mit Reibung also größer; für Konstantfahrt gelten die ohne Reibung.
- Eine Verstärkung, die bei den Nennwerten in Ordnung ist, kann instabil sein, wenn Rotorträgheit, Riemensteifigkeit oder Induktivität abweichen. Das trat an der Konfiguration der EXCT-30 auf; deren Drehzahlverstärkung wurde deshalb von 1,4 auf 0,6 gesenkt (und später für die Reserven oben auf 0,45). Lassen Sie nach der Reglereinstellung `sensitivity` laufen.

**Die Einstellungen in den Antrieb übertragen.** Die Verstärkungen und Filter oben sind Konfigurationsschlüssel in den eigenen Einheiten des Simulators. `sim-cli parameters MASCHINE` listet für jeden Motor die Einstellungen der aufgelösten Konfiguration (Bauteile eingesetzt, das eigene `[drive.<id>]` eines Motors über dem gemeinsamen) mit dem SINAMICS-Parameter, der sie aufnimmt, und ihrem Wert in der Einheit dieses Parameters:

```
sim-cli parameters t-gantry --config crates/machine-t-gantry/exct-30.toml
motor,key,value,unit,parameter,name,parameter_value,parameter_unit,basis
```

Die Spalten `motor,key,value,unit` sind die der Konfiguration, `parameter,name,parameter_value,parameter_unit` die des Antriebs (der Name, wie das Siemens-Dokument ihn druckt). `basis` ist `printed`, wo Größe und Einheit des Parameters die des Dokuments sind und die Umrechnung nur die Einheit ändert (Nms/rad bleibt, 0,02 s sind 20 ms), `derived`, wo der Zusammenhang hier aus dem Gedruckten abgeleitet ist, und `none`, wo es keinen Parameter gibt (die Parameterspalten sind leer; eine Zahl wird nie geraten). Die Familie ergibt sich aus dem Antriebsbauteil der Konfiguration: ein S210-Umrichter aus `converters_s210.csv` oder ein S120-Motor-Module aus `motor_modules_s120.csv` (`--drive` oder `[parts] drive`); `--family s120|s210` nennt sie, wo die Konfiguration keine hat. Eine Konfiguration ohne Katalogantrieb oder mit dem eines anderen Herstellers wird mit einer Meldung abgelehnt, die die beiden Familien nennt (auch die Umrichter 6SL5310 der neuen S210-Generation, die das Dokument nicht behandelt). Nur rotatorische Servomotoren: die Verstärkungen eines Linearmotors haben andere Einheiten (N s/m), ein Schrittmotor oder Asynchronmotor hat keine solche Kaskade. Eine Einstellung, deren Effekt in der Konfiguration aus ist (Kerbfilter, Drehzahlfilter, Überwachung), hat die Simulation nicht benutzt und bekommt keine Zeile. Eine Zeile auf dem Fehlerkanal sagt, dass die Liste eine Hilfe für die Inbetriebnahme ist und an der Firmware-Version des Antriebs zu prüfen: die Zahlen stammen aus dem SINAMICS S120/S150 List Manual 07/2018 (LH1) und der S210-Betriebsanleitung 09/2022, die Seiten stehen in `catalog/siemens/parameters_s120.meta.toml` und `parameters_s210.meta.toml`. Die App zeigt dieselbe Liste unter Konfigurationsdatei, in Python ist es `parameters`, über MCP `drive_parameters`.

| Konfigurationsschlüssel | S120 Servo | S210 | Umrechnung |
| --- | --- | --- | --- |
| `velocity_kp_nm_s_rad` | p1460 (Nms/rad) | p1460 | unverändert: Moment an der Motorwelle je Drehzahlfehler an der Motorwelle |
| `velocity_tn_s` | p1462 (ms) | p1462 | Sekunden × 1000 |
| `kv_1_s` | p2538 (1000 rpm) | keiner | p2538 = Kv / 16,667 (das Handbuch druckt die Einheit 1000 rpm; Kv in 1/s ist das 1000/60-Fache, abgeleitet); braucht das Funktionsmodul Lageregelung |
| `velocity_feedforward_factor` | p2534 (%) | keiner | × 100 |
| `precontrol_balance_s` | p2536 (ms) | keiner | Sekunden × 1000. Nicht p1429: das symmetriert den Drehzahlsollwert des Drehzahlreglers für die Momentenvorsteuerung; der Simulator verzögert den Lagesollwert |
| `current_tn_s` | p1717 (ms) | keiner | Sekunden × 1000 (Tn = L/R gilt in der Wicklung des Simulators wie im Antrieb) |
| `velocity_filter_s` | p1441 (ms) | p1441 | Sekunden × 1000 (in beiden ein Tiefpass erster Ordnung auf der Istdrehzahl) |
| `notch_frequency_hz`, `notch_bandwidth_hz` | Stromsollwertfilter 1: p1657 = 2 (allgemeines Filter 2. Ordnung), p1658 und p1660 = die Frequenz, p1659 = D, p1661 = 0; einschalten mit p1656 Bit 0 | keiner | D = Bandbreite / (2 × Frequenz), aus f_3dB = 2 D f_Kerb des Handbuchs; die Bandbreite des Simulators ist die −3-dB-Breite seiner Kerbe zweiter Ordnung. Die Filter 2 bis 4 sind p1662 bis p1676 |
| `peak_torque_nm` | p1520 und p1521 (Nm) | p1520, p1521 | + und − der Wert; die Grenze des Antriebs ist konstant, die des Simulators fällt zusätzlich mit der Momenten-Drehzahl-Kennlinie |
| `max_speed_rad_s` | p1082 (rpm) | p1082 | × 60/(2π) |
| `off1_ramp_s`, `off3_ramp_s` | p1121, p1135 (s) | p1121, p1135 | die Rampenzeiten des Antriebs laufen von der Maximaldrehzahl p1082, die des Simulators von der Nenndrehzahl: p1121 = Rampe × p1082 / Nenndrehzahl |
| `pulse_off_speed_rad_s` | p1226 (rpm) | keiner | × 60/(2π) |
| `blocked_speed_rad_s`, `blocked_time_s` | p2175 (rpm), p2177 (s) | keiner | × 60/(2π); unverändert |
| `standstill_time_s` | p2543 (ms) | keiner | Sekunden × 1000; braucht das Funktionsmodul Lageregelung |

Kein direkter Parameter, als `none` gelistet, und warum: `current_kp_v_a` (die Verstärkung des Simulators gehört zu seiner einen Wicklung, dem Dreifachen einer Phase, und Siemens druckt keine Konvention für p1715, auf die sich umrechnen ließe; die S210-Dokumente nennen p1715 nur in der Abhilfe eines Alarms, ohne Eintrag), `torque_filter_s` (ein Tiefpass erster Ordnung auf dem Momentensollwert: die Stromsollwertfilter nehmen ein PT2 oder ein allgemeines Filter, kein PT1, und die S210 listet keine; p1414 bis p1416 filtern den Drehzahlsollwert, an anderer Stelle der Schleife), `torque_feedforward_factor` (ein Servo hat keinen Wichtungsparameter: p1402.4 schaltet die Momentenvorsteuerung ein und das Trägheitsmoment, p0341 und p0342 mit p1498 für die Last, legt sie fest; p1496 gibt es nur bei der Vektorregelung), `following_error_window_rad` und `standstill_window_rad` (p2546 und p2542 stehen in den Längeneinheiten des Antriebs, die von der Einstellung p2506 der Achse abhängen), `ss1_time_s` (p9652 ist ein Safety-Integrated-Parameter, hier nicht gelesen) und bei einer S210 jeder Schlüssel, für den sie keine Zeile hat: die S210 hat keinen Lageregler (ihr Kv ist nur lesbar, r5276; die Lageschleife liegt in der übergeordneten Steuerung), in ihren Dokumenten wurden keine Parameter des Stromreglers oder der Stromsollwertfilter gefunden und keine Ruck- oder Beschleunigungsgrenzen. Die Reibkennlinie (p3820 ff.) wird nicht gelistet: sie besteht aus zehn Wertepaaren (Drehzahl, Moment), die die Konfiguration als eigene Listen hält. Weitere Parameternummern, die die Dokumentation nennt, sind keine Einstellungen der ausgelegten Regelkreise und haben keine Zeile: Widerstand und Induktivität der Motorwicklung (p0350, p0356), die Funktionsmodule (p0108, zum Beispiel Bit 6, DSC mit Spline) und die Lebenszeichen-Toleranz eines zyklischen Feldbusses (p0925).

Ein Beispiel von Hand: mit `drive.kv_1_s` 50 1/s an einer S120 ist p2538 gleich 50 / 16,667 = 3,0; mit einer Kerbe von 60 Hz und einer Bandbreite von 20 Hz sind p1658 und p1660 gleich 60 Hz und p1659 gleich 20 / (2 × 60) = 0,167. `--set` gilt wie bei jedem Befehl über den aufgelösten Bauteilen: `--set drive.velocity_kp_nm_s_rad=0.3` zeigt 0,3 in der Liste, wo ein Motor per Name seine Verstärkung nachgeführt bekäme.

### Alle Regelkreise zusammen

`margins` öffnet einen Kreis und lässt die anderen geschlossen. Ziehen mehrere Motoren an derselben Sache, kann jeder Kreis allein gut
aussehen und die Maschine trotzdem nah an der Grenze sein. `sim-cli coupled-margins MASCHINE` misst alle Kreise zusammen, in jeder Pose
des Zyklus:

- `mimo_stable`: 1, wenn die Maschine mit allen geschlossenen Kreisen stabil ist.
- `mimo_disk_margin`, als Verstärkung und Phase `mimo_gain_margin` und `mimo_phase_margin`: um wie viel sich alle Kreise gleichzeitig ändern
  dürfen, jeder auf seine Art, ohne dass die Maschine instabil wird. Bei einer gekoppelten Maschine zählen diese.
- `mimo_common_gain_margin`, `mimo_common_phase_margin`: dasselbe, wenn sich alle Kreise gleich ändern.
- `mimo_sensitivity_peak`, `mimo_complementary_peak`: um wie viel eine Störung schlimmstenfalls verstärkt wird.

`ratings.min_disk_margin` setzt, was mindestens nötig ist (0,67 sind 6 dB und 37° in jedem Kreis); ohne diesen Wert wird nur stabil oder
nicht beurteilt. In der App: Reiter Inbetriebnahme; in Python `coupled_margins`, über MCP `stability_of_all_loops`.
[So wird gemessen](modellreferenz.md#alle-regelkreise-zusammen).

### Einen eigenen Regler am linearen Modell entwerfen

`sim-cli linearise single-axis --out achse.m` schreibt die Mechanik der Maschine um die Ruhelage als ẋ = A x + B u, y = C x + D u: hinein gehen
die Motormomente, heraus kommen Winkel und Drehzahl jedes Motors sowie Ort und Geschwindigkeit des Werkzeugs, jeder Zustand, Eingang und
Ausgang mit Namen. In MATLAB oder Octave erzeugt das Skript die Matrizen und `sys = ss(A, B, C, D, …)`; `--out achse.py` schreibt dasselbe
für NumPy. Der Knopf Lineares Modell… in der App (Reiter Konfigurationsdatei), `linearise` in Python und `linear_model` über MCP liefern dasselbe.

- `--friction none` (Standard) lässt die Reibung weg und mit ihr das Rasten: richtig für eine Maschine in Fahrt. `--friction stuck` behält
  die Kontakte als die steifen Federn, die sie bei Mikrometern um die Ruhelage sind. Der Kopf der Datei nennt die Wahl.
- `--pose 0.3` linearisiert an einer anderen Stelle als der Startlage. Ein Delta hat überall eine andere Trägheit: mehrere schreiben.
- Getriebespiel gilt als geschlossen. Die Regler stehen **nicht** in den Matrizen, weil sie abgetastet und verzögert sind; ihre
  Verstärkungen und Takte stehen daneben in `drives`.
- Einen damit entworfenen Regler danach am vollen Modell prüfen (`step`, `margins`, `analyze`).

### Woher der Fehler kommt

`sim-cli error-budget single-axis` zerlegt den Fehler des Werkzeugs am schlechtesten Halt des Zyklus und im schlechtesten Moment einer Fahrt:
eine Zeile je Ursache (Spiel, Riemen, Spindel, Getriebeverdrehung, Reibung, Welligkeit, Schleppfehler, Wärme, Steigungsfehler, Gestell …)
mit Vorzeichen, sodass die Zeilen und die Zeile `rest` den Fehler ergeben. Die App zeigt dasselbe als Balken im Reiter Auslegung,
„Woher der Fehler kommt“.

- `calculated` ist ein zweiter Weg zur selben Zahl, aus den Daten der Teile ohne den Lauf. Liegen beide weit auseinander, genauer hinsehen.
- `lever` und `change` sind ein Lauf mit geändertem Wert: `belt.stiffness_ea_n × 1.5: −20,3 µm`. Der längste Balken ist nicht immer der
  billigste.
- `rest` ist, was die Ursachen miteinander tun: Reibung, die den Riemen gespannt hält, zählt in beiden Zeilen. Er wird gezeigt und nicht
  verteilt. Ist der Rest groß, sagen die Hebel mehr als die Anteile.
- Zeilen mit `random` (Geberstufen, Rauschen, Nachschwingen am Halt) haben kein Vorzeichen und werden quadratisch addiert.
- Bei einem Arm ist der Fehler der Weg des Werkzeugpunkts im Raum, aus welchem Gelenk er auch kommt.
- Mit einer Tabelle `[tolerances]` in der Konfiguration zeigt die Zeile `geometry`, wie weit [die gebaute Maschine](#wie-genau-die-maschine-gebaut-werden-muss) dort danebenstehen kann. Sie zählt nicht zur Summe: Die simulierte Maschine ist genau ihre Zeichnung.

### Den Fehler eines wiederholten Zyklus weglernen

Eine Maschine, die ihren Zyklus wiederholt, macht jedes Mal denselben Fehler. `sim-cli learn single-axis` korrigiert die Sollwerte nach jedem
Takt um das, was in ihm falsch war (iterativ lernende Regelung), und gibt den Fehler nach jedem Takt aus, auf drei Arten nebeneinander gelesen.

- `--source encoder` (Standard) lernt aus den Gebern der Motoren, die jede Maschine hat. Sie sehen die Riemendehnung nicht: Das Werkzeug kann
  so weit daneben bleiben wie vorher oder schlechter werden; die Spalten `tool_…` zeigen es. `--source scale` lernt aus einem Messsystem an
  der Last, `--source tool` am Werkzeug selbst, was keine Maschine kann: das Beste, was ginge.
- `--gain`, `--cutoff-hz` und `--passes`: wie viel des Fehlers ein Takt wegnimmt, bis zu welcher Frequenz (höchstens 500 Hz) und wie viele Takte lang. Das
  Programm misst zuerst den Regelkreis und senkt die Frequenz, bis jeder Takt den Fehler verkleinern muss; eine Verstärkung, bei der das nie
  gelingt, wird abgelehnt. `--curve` gibt je Frequenz aus, was ein Takt übrig lässt.
- Trotzdem kann ein Takt schlechter sein als der davor, wo ein Antrieb an seine Momentengrenze kommt oder Spiel schlägt. Dann wird vom bisher
  besten Takt aus tiefer gelernt, und der beste Takt ist das Ergebnis.
- Die Prüfungen laufen mit der Korrektur: Ein kleinerer Fehler verdeckt kein überlastetes Getriebe. Rückgabewert 1, wenn eine durchfällt.
- `--table DATEI` schreibt die Korrektur je Achse über den Zyklus.
- Nur für einen Zyklus, der jedes Mal gleich ist: Zufallsteile, ein Band ohne festen Takt und `effects.fieldbus_jitter` werden abgelehnt.

In der App im Reiter Auslegung („Den Zyklus lernen“), in Python `learn`, über MCP `learn_cycle`.

## Eine Antriebsaufzeichnung nachfahren und Parameter anpassen

**Was eine Aufzeichnung ist.** Eine CSV-Datei mit einer Kopfzeile. Benötigte Spalten, bezogen auf die Motorwelle:

| Spalte | Einheit |
| --- | --- |
| `time` | s |
| `motor.<id>.angle_setpoint` | rad |
| `motor.<id>.angle` | rad |
| `motor.<id>.speed` | rad/s |
| `motor.<id>.torque` | N m |

`<id>` ist `a` und `b` am T-Portal und `m` an der Einzelachse. Eine Einheit in eckigen Klammern hinter einem Spaltennamen wird ignoriert (`time[s]`), weitere Spalten ebenso. Eine Datei, die `sim-cli run` geschrieben hat, ist also eine Aufzeichnung. Eine Zeile je Profiltakt (1 ms) gibt die Lagesollwerte exakt wieder, mehrere ebenso: Von Zeilen, die denselben Sollwert bis zum nächsten Takt halten (bis 10 ms), zählt die erste. Mindestens vier Zeilen; eine kürzere Aufzeichnung wird abgelehnt.

**Nachfahren.** Die Lagesollwerte der Aufzeichnung werden in Werkzeugposen umgerechnet und durch den Simulator gefahren:

```text
$ sim-cli run single-axis --cycle --time 2.5 --set effects.payload=false --set mass.carriage_kg=5.5 --out measured.csv
$ sim-cli replay single-axis --trace measured.csv --set effects.payload=false --out overlay.csv
motor,torque_rms_nm,torque_peak_nm,following_error_rms_rad,following_error_peak_rad
m,2.284617e-2,1.009687e-1,4.657526e-4,2.979764e-3
```

Das Nachfahren beginnt im Zustand der Aufzeichnung, gleich, welche Startpose die Konfiguration nennt: in Ruhe an einer Pose vor der ersten Zeile fährt es auf deren Lagesollwert mit deren gemessener Geschwindigkeit hoch (glatt, 0,25 s oder länger, mit höchstens einem Viertel der Beschleunigungsgrenze jeder Achse), so dass eine Aufzeichnung, die aus einer längeren Bewegung geschnitten ist, ohne den Ruck eines Starts aus der Ruhe nachgefahren wird; hinter der letzten Zeile läuft die Bewegung weiter, sie wird nicht in die Ruhe gezwungen. Die Sollwerte einer Aufzeichnung sind die der Antriebe: Der Shaper und der Feldbus der Konfiguration, die vor den Antrieben liegen, wirken nicht ein zweites Mal auf sie. Die Pose, an der das Hochfahren beginnt, muss in den Bereichen der Achsen liegen. Wo die Quelle ihren Sollwert im selben Takt aufzeichnet wie die Lage, mit der er verglichen wird (die Aufzeichnung des Simulators hält den Sollwert, mit dem der Antrieb bis zur Zeile gearbeitet hat, den des Takts davor), bekommt der Sollwert in der Zuordnung `time_offset_s` = ein Lagereglertakt, damit die Schleppfehler vergleichbar werden.

Die „gemessene“ Maschine ist hier der Simulator mit einem Schlitten, der 1,5 kg schwerer ist als in der Konfiguration. Die Tabelle nennt je Motor den Effektivwert und die Spitze der Differenz zwischen gemessenem und simuliertem Drehmoment und Schleppfehler. `--out` schreibt beides nebeneinander, eine Zeile je Zeile der Aufzeichnung:

```text
time,motor.m.torque_measured,motor.m.torque_simulated,motor.m.speed_measured,motor.m.speed_simulated,motor.m.following_error_measured,motor.m.following_error_simulated
```

**Anpassung, Stufe 1: Starrkörperwerte aus einer Aufzeichnung.**

```text
$ sim-cli fit single-axis --trace measured.csv --set effects.payload=false --lang de
quantity,of,config,fitted,standard_error,units
moved_mass_kg,x,9.698500e0,1.120454e1,2.235e-3,kg
viscous_friction_n_s_m,x,7.600666e1,7.590719e1,3.053e-2,N s/m
coulomb_friction_n,x,3.299810e1,3.310480e1,2.714e-2,N
constant_force_n,x,2.374531e-2,1.998067e-2,8.491e-3,N
presliding_stiffness_n_m,x,1.208306e6,8.974143e5,2.777e5,
Bewegte Masse, Achse x: +1.506 kg ± 0.002. Um diesen Betrag sind die mit der Achse bewegten Massen zu ändern. Lastmasse und die Trägheit von Rotor und Scheibe kann die Aufzeichnung nicht trennen.
Viskose Reibung, Achse x: × 0.999 ± 0.000. Die viskose Reibung der Führung der Achse und der Motorwellen ist mit diesem Faktor zu multiplizieren; trennen kann die Aufzeichnung beide nicht.
Coulomb-Reibung, Achse x: × 1.003 ± 0.001. Coulomb- und Haftreibung der Führung der Achse und der Motorwellen sind mit diesem Faktor zu multiplizieren; trennen kann die Aufzeichnung beide nicht.
Konstante Kraft, Achse x: -0.004 N ± 0.008. So viel mehr braucht die gemessene Achse als die Konfiguration: ein Gewicht, eine Neigung oder ein Kabelzug, die der Konfiguration fehlen.
```

Je Achse wird nach der Methode der kleinsten Quadrate angepasst: Kraft = Masse × Beschleunigung + viskose Reibung × Geschwindigkeit + Coulomb-Reibung × Vorzeichen(Geschwindigkeit) + Konstante. Dieselbe Schätzung läuft über die Aufzeichnung (`fitted`) und über die Simulation derselben Sollwerte mit der Konfiguration (`config`). Die Differenz der beiden ist das, worum die Konfiguration danebenliegt: hier +1,506 kg bei wahren 1,5 kg. Die letzte Spalte nennt die Einheit jeder Zeile (die der Achse: kg m², N m s/rad und N m an einer Drehachse). Die Hinweiszeilen gehen auf die Fehlerausgabe. Es wird keine Konfiguration geändert.

Wo die Aufzeichnung sie zeigt, folgen drei Zeilen dazu, was die Reibung über ihren Gleitwert hinaus tut, jede gleich geschätzt auf der Aufzeichnung und auf dem Nachfahren: `held_force_n`, die Kraft, die die Achse nach ihrer letzten Bewegung im Stillstand hält (eine durch null geglättete Reibung hält keine, eine haftende hält, was die Regler beim Halt aufgezogen hatten); `breakaway_force_n`, die Reibung bei 1 bis 5 % der Höchstgeschwindigkeit, während die Geschwindigkeit zu einem Halt oder einer Umkehr fällt, gegen den Coulomb-Wert (darüber, wo die Reibung zur Ruhe hin steigt); `presliding_stiffness_n_m`, aus dem Weg, auf dem die Reibung an jeder Umkehr durch null dreht (Dahls Gesetz: Niveau · ln 2 / σ). Sie werden verglichen, nicht empfohlen: den Vorgleitzustand der Führungen gibt `effects.slide_presliding` an den Schlitten des Gelenkbaukastens, die LuGre-Borsten an der Einzelachse und den Portalen. Die Reibung der Führungen von der des Motors oder einer Spindelmutter trennen kann die Aufzeichnung nicht: beide wirken als Vorzeichen der Geschwindigkeit, die Anpassung gibt ihre Summe. Die drei Zeilen stehen nur da, wo die Aufzeichnung sie hergibt, im CLI, in Pythons `fit` und in der App gleich: die gehaltene Kraft nach einer Strecke im Stillstand von mindestens 0,1 s nach ihren ersten 0,1 s, die auf eine Bewegung folgt; die Losbrechkraft auf mindestens zehn Fenstern (110 Zeilen bei 1 ms) langsamer Strecken zu einem Halt oder einer Umkehr; die Vorgleitsteifigkeit aus mindestens zwei Umkehrungen, die die Aufzeichnung auflöst, und nur, wo ihr Standardfehler unter ihrem Wert liegt. An einer Maschine, deren Reibung keinen Vorgleitzustand hat (eine über die Geschwindigkeit geglättete Coulomb-Stufe, LuGre-Borsten), liest die Vorgleitzeile trotzdem als Dahl-σ ab, wie weit die Achse fährt, während ihre Reibung dreht, Nachgiebigkeit des Antriebsstrangs und Verzug der Regler eingeschlossen: ein Wert zum Vergleich mit dem Nachfahren, keiner zum Einstellen. Nicht bei der Anpassung in den Koordinaten der Motoren (Delta, SCARA, Arm).

**Anpassung, Stufe 1 in den Koordinaten der Motoren: Delta, SCARA, Arm.** Wo die Motoren nicht im Verhältnis zu den Achsen drehen (die Arme des Delta) oder sich die Trägheit, die ein Motor dreht, mit der Stellung ändert (der Ellbogen eines SCARA oder Arms; `trace::per_axis_fit` entscheidet), regressiert `fit --trace` die Motormomente auf das eigene Starrkörpermodell der Maschine in Regressorform, τ = Y(q, q̇, q̈) θ: je Motor k τ_k − τ_k,starr = (θ_Nutzlast − 1) × (Anteil der Nutzlast an τ_k,starr) + ΔJ_k q̈_k + b_k q̇_k + c_k sign(q̇_k) + τ0_k, die starren Momente aus `Machine::rigid_motor_torque` bei den Winkeln, Drehzahlen und Beschleunigungen der Aufzeichnung (die Beschleunigung aus dem Winkel, den ein Geber viel genauer misst als die Drehzahl, die er ableitet). Eine Aufzeichnung, die jede Achse mit mehreren Frequenzen schwingt (hier eine Datei von Posen zu Zeiten alle 10 ms: der Delta von seiner Startpose aus ±0,2 m in x bei 0,6 Hz und in y bei 0,9 Hz, ±0,06 m auf und ab bei 1,1 Hz, über die erste und letzte Sekunde ein- und ausgeblendet, 8 s), eines Delta mit 4 kg Nutzlast statt der 3 der Konfiguration und doppelter Gelenkreibung:

```text
$ sim-cli run delta-d3 --trajectory swing.csv --time 8 --out swing-trace.csv --set mass.payload_kg=4 --set joint.friction_coulomb_nm=0.6 --set joint.friction_viscous_nm_s_rad=0.1
$ sim-cli fit delta-d3 --trace swing-trace.csv --lang de
quantity,of,config,fitted,standard_error,units
payload_factor,payload,9.960955e-1,1.329596e0,2.859e-3,
added_inertia_kg_m2,1,1.197365e-6,1.088356e-6,2.884e-6,
viscous_friction_nm_s_rad,1,5.324031e-3,5.448679e-3,2.689e-5,
coulomb_friction_nm,1,1.073028e-1,1.223297e-1,5.996e-4,
constant_torque_nm,1,-1.216001e-3,-1.213786e-3,9.390e-4,
...
Nutzlast: × 1.335 ± 0.003. Die Masse der Nutzlast ist mit diesem Faktor zu multiplizieren.
...
Coulomb-Reibung an Motor 1: +0.0150 N m ± 0.0006. Um diesen Betrag, an der Motorwelle, ist die Coulomb-Reibung von Motor und Gelenk zu ändern; von den Getriebeverlusten kann die Aufzeichnung sie nicht trennen.
...
```

Der Faktor der Nutzlast ist 1,330 / 0,996 = 1,335 bei wahren 4 / 3; die Coulomb-Reibung der Gelenke, von 0,3 auf 0,6 N m am Gelenk verdoppelt, ist am Motor hinter dem Getriebe von 20 +0,015 N m (0,3 / 20; die Verzahnung des SP+ 100 gilt mit eingeschaltetem Leerlaufmoment als verlustfrei) und ergibt sich an den drei Motoren zu 0,0150 bis 0,0155 ± 0,0009. (Diese Aufzeichnung ist rauschfrei; der Test `the_delta_fit_finds_a_heavier_payload_and_more_joint_friction` passt dieselbe Bewegung mit Rauschen an.) Paare von Werten, deren Schätzungen mit mehr als 0,95 korrelieren, nennt die Fehlerausgabe (`Von dieser Aufzeichnung nicht getrennt: ...`): Bekannt ist nur ihre Summe. Ein Faktor auf den Rest des Starrkörpermodells (Arme, Plattform) wird nicht angepasst: Beim Delta war er eins mit den zusätzlichen Trägheiten und konstanten Momenten der Motoren. Ein Rotor und die Trägheit seines Arms um das Gelenk sind eine zusätzliche Trägheit. Bei Wellgetrieben (denen des SCARA, Wirkungsgrad 0,75) wachsen die Verluste mit dem Moment einer schwereren Nutzlast und zeigen sich als Coulomb-Reibung an dem Gelenk, das sie trägt.

**Glieder eines Arms oder SCARA, und eine Nutzlast, die kommt und geht.** Bei einer Maschine aus einer URDF-Kette hat der Regressor zusätzlich je Glied die Änderung der starren Momente mit verdoppelter Masse, statischem Moment und Trägheit (`link_mass_factor`) und mit geändertem statischem Moment entlang x, y oder z seines Rahmens (`link_first_moment_x_kg_m`, ...), die übrigen Größen des Glieds gehalten; die Momente sind in jeder linear. Welche davon eine Aufzeichnung trennt, findet die Anpassung selbst: Sie nimmt die Werte der Nutzlast und der Motoren, dann die jedes Glieds, und behält einen Wert nur, wo dann keine Varianz von den anderen um mehr als 100 aufgebläht wird (`identify::WEAK`); jeder andere wird in die vor ihm gefaltet und in dem genannt, was er verbindet (`fit-combined`), oder als ganz ohne Wirkung (`fit-no-effect`: das statische Moment eines Glieds entlang der Achse seines eigenen Gelenks). Am SCARA: Der Massenfaktor von Arm 1 fügt der Trägheit von Motor 1 0,3048 / 100² = 3,048e-5 kg m² hinzu und sonst nichts; die von Pinole und Flansch gehen mit 1,5 / 3 und 1 / 3 in den der Nutzlast ein (eine Masse auf einer Achse). Mit Arm 2 1,25- und der Pinole 1,5-mal schwerer als in der Konfiguration ändert sich der Wert der Nutzlast um + 0,445 ± 0,007, was diese Anteile zu 0,441 machen. Am Sechsachsarm (Getriebe starr) ist der Massenfaktor von Glied 2 ein eigener Wert: + 0,577 ± 0,013 bei 1,2-mal Glied 2 und 1,3-mal Glied 3 (0,565 über die Anteile); mit elastischen Getrieben, wie ausgeliefert, + 0,558 ± 0,025, die Last dort, wo die Verdrehung jedes Getriebes sie hält. Mit stillgehaltener Schulter wird er gefaltet und so genannt. Eine während der Aufzeichnung gegriffene oder abgelegte Nutzlast wird in den Momenten gefunden und vorher und nachher angepasst (`payload_step_s`): am Delta ergab ein Griff bei 3,5 s 3,503 s, × −0,01 ± 0,01 vorher und × 0,99 ± 0,01 nachher; ein Griff bei 2,5 s und ein Ablegen bei 5,5 s in einer Aufzeichnung 2,489 und 5,502 s, × 0,006, 0,990, 0,007. Bei der Anpassung je Achse ist ein Wechsel die Änderung des Faktors der Nutzlast auf jeder Achse (`fit-axis-payload-step`). Im Aufzeichnungsfeld der App tragen die Zeilen der Glieder deren Namen, der Wechsel eine eigene Zeile.

**Anpassung, Stufe 2: Riemensteifigkeit aus einem Frequenzgang.**

```text
$ sim-cli sweep single-axis --from 50 --to 130 --count 30 --amplitude 1 --set belt.stiffness_ea_n=3.5e5 --out sweep.csv
$ sim-cli fit single-axis --sweep sweep.csv --amplitude 1 --lang de
quantity,of,config,fitted,standard_error,units
resonance_hz,m,8.067307e1,7.222951e1,1.328e0,Hz
resonance_damping,m,9.815258e-2,1.021875e-1,,
Steifigkeit zwischen Motor und Last: × 0.776 ± 0.033. Die Riemensteifigkeit ist mit diesem Faktor zu multiplizieren. Das gilt erst, wenn die Massen stimmen: diese zuerst berichtigen und erneut messen.
```

Die Datei mit dem Frequenzgang braucht die Spalten `frequency_hz` und `gain_rad_s_per_nm` (Motormoment zu Motordrehzahl). `fit` misst denselben Frequenzgang an der Konfiguration, bei den Frequenzen der Datei, am Motor `--sweep-motor N` (Standard 0) mit `--amplitude NM` (Standard wie bei `sweep`), und vergleicht, wo der Einbruch liegt. Hat der Frequenzgang mehr als einen Einbruch (das T-Portal hat vier, bei etwa 21, 55, 84 und 205 Hz), wird in beiden der mit der niedrigsten Frequenz verglichen. Der „gemessene“ Riemen hat hier das 0,776-Fache der Steifigkeit der Konfiguration (350 000 N von 451 250 N); die Anpassung ergibt 0,776 ± 0,033. Ein Frequenzgang, dessen Einbruch springt, weil sich das Spiel des Getriebes von einer Frequenz zur nächsten öffnet und schließt, wird abgelehnt: Versuchen Sie eine andere Amplitude.

**Anpassung, Stufe 2 ohne Frequenzgang: Riemensteifigkeit aus den Bewegungen.**

```text
$ sim-cli run single-axis --cycle --time 3 --out cycle.csv --set belt.stiffness_ea_n=3.5e5 --set effects.payload=false --set axis.x.max_acceleration_m_s2=20 --set axis.x.max_jerk_m_s3=1000
$ sim-cli fit single-axis --trace cycle.csv --stiffness --set effects.payload=false --lang de
quantity,of,config,fitted,standard_error,units
...
stiffness_factor,belt.stiffness_ea_n,1.000000e0,7.724137e-1,7.468e-3,
ringing_rms_nm,belt.stiffness_ea_n,,2.579872e-2,,
ringing_left_rms_nm,belt.stiffness_ea_n,,1.154222e-3,,
...
Steifigkeit zwischen Motor und Last, aus den Bewegungen: × 0.772 ± 0.007. ...
```

`--stiffness` fährt die Aufzeichnung mit der Riemensteifigkeit (`belt.stiffness_ea_n` oder dem Schlüssel, den `--stiffness-key` nennt) mal einem Faktor nach und nimmt den Faktor, mit dem die Motormomente so nachschwingen wie in der Aufzeichnung: die Momente abzüglich ihres Mittels über ±10 ms, kleinste Quadrate über alle Motoren und Zeilen; neun Nachläufe von 0,25 bis 4, dann zweimal Parabeln durch sieben Nachläufe (24 insgesamt, etwa 1 s bei der Einzelachse). Der Nachlauf hat die Regelkreise, Filter und Reibung der Konfiguration, die das Nachschwingen dämpfen wie an der Maschine. Der Standardfehler kommt aus der Krümmung der Quadratsumme und daraus, wie weit die Nachläufe um die Parabel streuen, oder aus dem Faktor ohne je einen von zehn Abschnitten der Aufzeichnung, wenn das mehr ist. Ein Getriebe mit Spiel macht ihn groß: Am meisten helfen Rampen, so steil die Maschine sie erlaubt (bei der Einzelachse 20 m/s² und 1000 m/s³). Die Zeilen `ringing_rms_nm` und `ringing_left_rms_nm` sind das Nachschwingen in der Aufzeichnung und was der angepasste Nachlauf davon übrig lässt. Eine Aufzeichnung, deren Bewegungen den Riemen nicht genug anregen, wird mit Code 2 abgelehnt (`Keine Steifigkeit aus dieser Aufzeichnung: ...`), wenn der Standardfehler über einem Zehntel des Faktors liegt oder der beste Faktor am Rand von 0,25 bis 4. Bei der Einzelachse mit Rauschen wird eine Bewegung von 2 mm mit 1 m/s³ und 0,2 m/s² abgelehnt; zwei Bewegungen von 0,8 m an den Grenzen der Konfiguration ergeben 0,708 ± 0,015 für 0,7.

Was die Anpassung ermitteln kann und was nicht:

| Wird ermittelt | Wird nicht ermittelt oder nicht getrennt |
| --- | --- |
| Bewegte Masse je Achse (Rotoren und Riemenscheiben als Masse an der Achse gerechnet) | Lastmasse gegenüber der Trägheit von Rotor und Riemenscheibe |
| Viskose Reibung je Achse | Führungsreibung gegenüber der Reibung der Motorwellen |
| Coulomb-Reibung je Achse | Die Dämpfung des Riemens gegenüber der Reibung (die Dämpfung des Einbruchs enthält Reibung und Getriebe) |
| Konstante Kraft je Achse (Gewicht, Neigung, Kabelzug) | Ein Rotor gegenüber seinem Arm oder Glied bei Delta, SCARA oder Arm: eine zusätzliche Trägheit je Motor |
| Ein Faktor für die Steifigkeit zwischen Motor und Last, aus einem Frequenzgang oder aus den Bewegungen einer Aufzeichnung (`--stiffness`) | Welche Feder zwischen Motor und Last danebenliegt: Der Faktor umfasst alle |
| Bei Delta, SCARA oder Arm: die Masse der Nutzlast als Faktor, je Motor zusätzliche Trägheit, viskose und Coulomb-Reibung und konstantes Moment an der Welle | Ein Faktor auf die Massen von Armen und Plattform (er ist eins mit Trägheiten und konstanten Momenten der Motoren); Reibung gegenüber Getriebeverlusten |
| | Totzeiten und Filter des Antriebs: je Motor mit `sim-cli identify` (unten), nicht je Achse |
| | Spiel, Zahnsteifigkeit, Steifigkeit von Gestell und Z-Achse |

**Qualität der Aufnahmen.** Halten Sie Anpassung und Prüfung getrennt. Die Messstudie lehnt wiederholte
Motordaten ab und zeigt den absoluten Effektivwert und Spitzenbetrag des Fehlers sowie seinen Mittelwert
mit Vorzeichen (Modell abzüglich Messung). Das 10-%-Kriterium und der doppelte Effektivwert als Zuschlag
sind Auslegungsannahmen ohne statistisches Vertrauensniveau. Für Linearmotoren heißen die Grenzwerte beim
Nachfahren `force_rms_n`, `force_peak_n`, `following_error_rms_m` und `following_error_peak_m`.
Jeder Grenzwert gilt für die Motoren des zugehörigen Typs. Geben Sie bei gemischten Maschinen mindestens
eine Grenze je Typ an. Unzutreffende Felder bleiben in CSV leer und enthalten in Python NaN.
Lässt die erste Anpassung eine Größe aus, zeigt die Tabelle, soweit möglich, den Kosinus zwischen ihrer
gewichteten Wirkung und der ähnlichsten berücksichtigten Wirkung. Nahe +1 oder −1 sind beide nahezu
proportional. Die paarweise Anzeige allein erfasst keine allgemeinen Abhängigkeiten mehrerer Größen.

**Den Zwilling beurteilen.** `replay --tolerance NAME=GRENZE,...` legt fest, wie weit das Nachfahren von der Aufzeichnung abweichen darf: die Namen sind die Spalten der Tabelle des Nachfahrens (`torque_rms_nm`, `torque_peak_nm`, `following_error_rms_rad`, `following_error_peak_rad`); beurteilt werden nur die Grenzen, die Sie angeben. Die Tabelle hat dann eine Zeile je Motor und Grenze, `motor,quantity,value,limit,result`, mit `ok` oder `FAIL` und dem Code 1 bei einem `FAIL` (siehe die Beendigungscodes oben); ohne die Option ist die Tabelle die oben gezeigte. `fit --within N` beurteilt die Anpassung: zwei Spalten `apart` (der Abstand zwischen angepasstem Wert und Wert der Konfiguration in Standardfehlern, das „Apart“ des Datensatzberichts) und `result` kommen hinzu; eine Zeile mit mehr als N Standardfehlern Abstand sagt `FAIL`, eine Zeile ohne Standardfehler oder ohne Wert der Konfiguration (die Zeilen des Schwingens, die Nutzlaststufen) sagt `not judged`. Code 1, wo eine Zeile durchfällt.

```text
$ sim-cli replay single-axis --trace measured.csv --set effects.payload=false --tolerance torque_rms_nm=0.005,torque_peak_nm=0.02
motor,quantity,value,limit,result
m,torque_rms_nm,2.284617e-2,5.000000e-3,FAIL
m,torque_peak_nm,1.009687e-1,2.000000e-2,FAIL
```

**Eine Anpassung zurückschreiben.** `fit ... --write DATEI` schreibt die Konfiguration (die Datei von `--config` mit den `--set`-Werten und Bauteilen der Befehlszeile, sonst die Standardkonfiguration der Maschine) nach DATEI, wobei jede angepasste Größe, die genau ein Schlüssel von ihr ist, auf den angepassten Wert gesetzt wird, und daneben `bounds.SCHLÜSSEL = [Wert - K * Fehler, Wert + K * Fehler]`, mit K aus `--sigmas K` (standardmäßig 2: etwa 95 % bei normalverteiltem Fehler). Eine Grenze wird dorthin zurückgenommen, wo die Maschine sie annimmt (eine Steifigkeit muss über 0 bleiben). Heute ist das der Faktor auf die Steifigkeit von `--stiffness` (Wert = Wert der Konfiguration mal Faktor, ebenso der Fehler). Der Faktor der Last einer Gelenkanpassung (`payload_factor`) wird nicht geschrieben: auf einem Zyklus, der greift und ablegt, hält die Aufzeichnung die Last nur einen Teil der Zeit, und der Faktor ist ebenso ein Anteil dieser Zeit wie der Masse (der Zyklus des Deltas mit 4 kg gegen seine 3 kg ergab das 0,69 ± 0,27-fache der Konfiguration). Die anderen Größen sind die Werte der Aufzeichnung für das, was mehrere Schlüssel zusammen ausmachen (die bewegte Masse einer Achse ist Schlitten und Last und was sonst bewegt wird; eine Reibung, die Führung und Motor teilen), kein einzelner Schlüssel kann den Unterschied ohne eine Annahme über die Aufteilung aufnehmen; jede wird mit diesem Grund auf der Fehlerausgabe genannt und nicht geschrieben. Ein Schlüssel, den ein genanntes Bauteil (`[parts]`) setzt, wird auch nicht geschrieben, weil das Bauteil ihn überschriebe. Wo die Anpassung scheiterte oder nichts zu schreiben ist, wird nichts geschrieben; DATEI wird nur überschrieben, wo Sie sie nennen (nennen Sie die Eingabekonfiguration, um sie an Ort und Stelle zu aktualisieren). Die Kommentare einer geschriebenen Datei bleiben nicht erhalten, und ihre Schlüssel stehen in ihren Tabellen alphabetisch (die Werte sind dieselben). `verdicts --bands` liest die geschriebenen Grenzen wie alle anderen. Nicht bei `fit --dataset`.

Grenzen bei dieser Aufgabe:

- **Der Greifer.** Eine Aufzeichnung sagt nicht, wann eine Nutzlast kommt und geht. Die Aufzeichnung eines Zyklus wird deshalb mit der Nutzlast so nachgefahren, wie die Konfiguration sie am Start hat. Die Zyklusaufzeichnung einer Maschine, die greift, angepasst gegen eine Konfiguration mit eingeschalteter Nutzlast, liefert ein falsches Ergebnis: Der Standardzyklus der Einzelachse, 3 s lang aufgezeichnet, ergibt −0,83 kg. Zeichnen Sie ohne Nutzlast auf oder schalten Sie sie wie oben ab.
- `start.pose` der Konfiguration muss dort liegen, wo die Aufzeichnung beginnt.
- Eine Achse, die die Aufzeichnung nicht in beide Richtungen bewegt, wird nicht angepasst (`Achse x: nicht angepasst. Die Aufzeichnung muss sie in beide Richtungen bewegen.`). Eine Richtung allein kann Coulomb-Reibung nicht von einer konstanten Kraft trennen.
- Eine falsche Reibung zeigt sich als einige Prozent falsche Masse und umgekehrt; das liegt an den Getriebeverlusten. Ändern Sie die Konfiguration und passen Sie erneut an.
- Der Steifigkeitsfaktor gilt erst, wenn die Massen stimmen.
- Ein Frequenzgang mit kleiner Amplitude zeigt bei eingeschalteter Reibung keinen Einbruch. Ein Frequenzgang mit 0,05 N m ergibt `Keine Steifigkeit angepasst: Der gemessene Frequenzgang oder der der Konfiguration zeigt keinen Einbruch mit beiden Flanken im gemessenen Bereich.` Das ist ein Fehler wie jeder andere: `fit` endet mit dem Code 2, nachdem es geschrieben hat, was eine Aufzeichnung ergab. Der Frequenzgang muss außerdem den Einbruch und seine beiden Flanken enthalten. Seine Frequenzen müssen über null liegen.
- All das wurde an Aufzeichnungen geprüft, die der Simulator selbst erzeugt hat, mit zusätzlichem Rauschen. Eine Aufzeichnung eines realen Antriebs wurde nicht gelesen.

**Aufzeichnungen aus den Werkzeugen der Hersteller.** `replay`, `fit` und `identify` nehmen neben `--trace DATEI` auch `--map DATEI`: eine Zuordnungsdatei (TOML), die sagt, welche Signale eines Exports Lagesollwert, Lage, Drehzahl, Moment und Momentsollwert sind und wie ihre Einheiten (LU, Inkremente, mm, 1/min, %, ‰) in rad, rad/s und N m an der Motorwelle umzurechnen sind. Gelesen werden:

| Format | Export | Was belegt ist |
| --- | --- | --- |
| `sinamics` | Trace in Startdrive / TIA Portal, „Messung exportieren“ als CSV | Siemens beschreibt den Aufbau der CSV-Datei nicht; er ist angenommen. Das eigene Format `.ttrecx` ist nicht beschrieben und wird nicht gelesen. |
| `twincat` | TwinCAT 3 Scope View, Export als CSV mit vollem Kopf | Der Aufbau echter Exporte von Scope 3.4. `.svdx` ist nicht beschrieben und wird nicht gelesen. |
| `codesys` | CODESYS-Trace als `.trace`, `.txt` oder `.trace.csv` | Echte Exporte einer auf CODESYS V3.5 SP20 beruhenden Umgebung. |
| `csv` | jede andere Tabelle | |

Trenner (Komma, Semikolon, Tab) und Dezimalkomma werden erkannt, ebenso Einheiten in `[..]` oder `(..)` hinter dem Namen, eine Einheitenzeile, Kopfzeilen mit Angaben über der Tabelle, Zähler, die überlaufen (`wrap`), und Signale mit eigener Abtastzeit oder eigenem Zeitversatz (`time_offset_s`). Eine Vorlage mit einem Block je Format liegt in [datasets/template/map.toml](../../datasets/template/map.toml).

In der App steht die Zuordnungsdatei im Feld „Zuordnung“ neben der Aufzeichnung unter „Nachfahren und anpassen“. Die Motoren der Zuordnung müssen die der Maschine sein, in ihrer Reihenfolge.

**Identifikation ohne Konfiguration.**

```text
sim-cli identify --trace trace.csv --map map.toml --out bericht.csv --overlay vergleich.csv
```

passt den Antriebsstrang eines Motors aus seiner eigenen Aufzeichnung an, ohne Konfiguration der Maschine: Gesamtträgheit am Motor, viskose und Coulomb-Reibung, Stribeck-Reibung (nur wo die Aufzeichnung den Abfall deutlich zeigt), die Vorgleitsteifigkeit σ0 des LuGre-Modells, ein konstantes Moment, und Verstärkung, Verzögerung und Totzeit vom Momentsollwert zum Moment (Stromregelkreis, wo der Sollwert zugeordnet ist) und vom Lagesollwert zur Lage (Lageregelkreis). Das ist die Stufe 3 der Anpassung. `--motor N` wählt den Motor.

Steifigkeit und Dämpfung zwischen Motor und Last als Zweimassenmodell kommen aus einem gemessenen Frequenzgang (`--sweep DATEI`), aus einer Aufzeichnung mit Rauschanregung (`--from HZ --to HZ`) oder aus dem Nachschwingen nach einem Momentsprung (`--step-from S --step-to S --motor-inertia KGM2`).

Jeder Wert steht mit seinem Standardfehler und seinem 95-%-Intervall in der Tabelle, und jedes Modell sagt, wie gut es die Aufzeichnung trifft (`*_fit_percent`). In der App erscheint dieselbe Tabelle unter „Was der Trace für sich sagt, je Motor“.

Welche Testbewegungen aufzuzeichnen sind, mit welcher Abtastzeit, und wie das Ergebnis zu lesen ist, beschreibt [Einen Antriebsstrang vermessen](messanleitung.md). Gemessene Datensätze werden in [datasets/](../../datasets/README.md) veröffentlicht und mit `sim-cli check-dataset ORDNER` geprüft, auch auf personenbezogene Angaben.

Geprüft ist das an synthetischen Aufzeichnungen (LuGre-Reibung, Geberauflösung, Rauschen, Verzögerung des Stromregelkreises) und an Dateien, die nach dem Aufbau der Herstellerexporte gebaut sind. Eine Aufzeichnung eines realen Antriebs wurde noch nicht gelesen.

### Wie sicher sind die angepassten Werte?

`fit` gibt einen besten Wert mit Standardfehler. `posterior` gibt den Bereich an, den jeder Wert haben kann, und welche Werte die Aufzeichnung nicht auseinanderhält. Es fährt die Aufzeichnung mit vielen Kombinationen aus den genannten Bereichen nach und behält die häufiger, die ihr nahe kommen. In `datasets/isw-ball-screw-axis`:

```text
$ sim-cli posterior screw-axis --config machine.toml --trace s-profile-v300.csv --map map.toml --parameter slide.friction_coulomb_n=20:400 --parameter slide.friction_viscous_n_s_m=0:3000 --parameter mass.carriage_kg=300:600 --steps 120 --draws draws.csv
kind,name,prior_low,prior_high,config,low_5,median,high_95,learned,holds
parameter,slide.friction_coulomb_n,2e1,4e2,9.77e1,1.443542e2,1.783364e2,2.045803e2,0.829,
parameter,slide.friction_viscous_n_s_m,0e0,3e3,7.23e2,3.440326e2,4.644761e2,5.885424e2,0.914,
parameter,mass.carriage_kg,3e2,6e2,4e2,3.347838e2,3.582015e2,3.862674e2,0.805,
Rows of channel 1: 6219 / 71 independent ones
The recording tells these two mostly together, correlation of slide.friction_coulomb_n, slide.friction_viscous_n_s_m: -0.93
Independent draws, and moves taken: 117 (61 %)
```

- `low_5` bis `high_95` enthält die mittleren 90 % dessen, was übrig bleibt. `learned` nahe 0: Die Aufzeichnung sagt nichts über diesen Wert.
- Eine starke Korrelation: Bekannt ist nur die Kombination. Nicht einen Median ohne den anderen übernehmen, und eine Bewegung aufzeichnen, die beide trennt, etwa mehrere Geschwindigkeiten für Coulomb- und viskose Reibung.
- `--predict N` rechnet den Zyklus der Maschine mit N der Kombinationen. Jedes Prüfurteil hat dann einen Bereich der Reserve und den Anteil der Kombinationen, die die Grenze halten (`holds`). `--draws DATEI` schreibt die Kombinationen.
- Wenige unabhängige Ziehungen (weit unter 100) oder wenige angenommene Schritte (weit unter 20 %): `--steps` erhöhen.
- Es kostet `--walkers` mal `--steps` Nachfahrten: hier 1920, etwa zehn Minuten auf acht Kernen.

Die Bereiche gelten für die Maschine, wie die Konfiguration sie beschreibt. Wo ein Gesetz des Modells nicht passt, verbiegen sich die Werte, um es auszugleichen: Mit Medianen aus einem solchen Lauf wurden an dieser Achse drei Aufzeichnungen besser und drei schlechter (docs/de/validierung.md). Angepasste Werte also an einer Aufzeichnung prüfen, die nicht beteiligt war. Python: `ks.posterior`.

### Wie genau ist mein Modell?

`sim-cli measure meine-maschine --plan fahrten --lang de` schreibt zwei Messfahrten und eine Anleitung: `fit`, langsame und schnelle Bewegungen jeder Achse
allein, und `check`, dieselben Achsen mit anderen Geschwindigkeiten. Beide an der echten Maschine ohne Nutzlast fahren und von jedem Motor Lagesollwert, Lage, Drehzahl und Moment
aufzeichnen. Dann

```bash
sim-cli measure meine-maschine --trace fit.csv --check check.csv --write abgeglichen.toml --report genauigkeit.pdf --lang de
```

gleicht Reibung und Massen an der ersten Aufzeichnung ab und sagt, wie weit die Momente des Modells bei der zweiten danebenliegen, die es nicht kennt, vorher und
nachher. `--map` liest den eigenen Export eines Antriebs, wie bei `fit`. Ein gleichbleibender Zug an einem Motor, durch ein Kabel oder eine Feder, wird gefunden und mit seiner Größe genannt. Über 10 % des Spitzenmoments einer Aufzeichnung fällt
das Modell durch, und wo die Gegenprobe schlechter wurde, wird nichts übernommen. Wie die Achsen aufeinander wirken, prüft nur eine Aufzeichnung, die sie gemeinsam bewegt: den eigenen
Zyklus, leer gefahren, als weiteres `--check` angeben. Am Ende steht, ob die Momentreserve im Zyklus das Doppelte dieses Fehlers
deckt. In der App: Reiter Inbetriebnahme; in Python `measuring_runs` und `measure`. Wie man gut misst, steht in
[Einen Antriebsstrang vermessen](messanleitung.md).

Eine Aufzeichnung verrät nicht, welche von zwei gemeinsam bewegten Massen falsch ist: Die erste bekommt die Änderung, die anderen werden genannt. Federn
werden nicht abgeglichen; für Resonanzen einen Frequenzgang messen. Bei einem Hexapod dauert die Auswertung viele Minuten. Erprobt ist das Verfahren an simulierten
Aufzeichnungen absichtlich schwerer gemachter Maschinen, ohne Rauschen, und noch nicht an einer echten Maschine.

### Die echten Armlängen und Nullpunkte

Für Deltas, Hexapods und andere Maschinen, deren Genauigkeit an ihren Maßen hängt: `sim-cli calibrate delta-linear --plan 40 --out posen.csv` schreibt
Werkzeugposen zum Anfahren. Jede mit Lasertracker oder Messarm messen, die Spalten measured ausfüllen, und

```bash
sim-cli calibrate delta-linear --poses posen.csv --write kalibriert.toml --report kalibrierung.pdf --lang de
```

nennt die Länge jedes einzelnen Arms, die Gelenkorte und den Nullpunkt jedes Motors mit Standardfehler, dazu den Lagefehler vorher und nachher. Ein
Fünftel der Posen bleibt aus dem Abgleich heraus und wird nur geprüft. Auch das Koordinatensystem des Messgeräts wird bestimmt; `--known-frame` sagt, dass es das der Maschine ist. Auch Arme werden in
Werkzeugkoordinaten gemessen. Eine einzige schlechte Messung verfälscht alle Werte: Eine Pose weit neben den anderen wird genannt. Wurden die zurückgehaltenen Posen nicht besser, wird nichts übernommen. Ein Maß, das
die Posen nicht von einem anderen trennen können, wird genannt und nicht geraten. Die Konfiguration hat ein Maß für alle Arme und bekommt den Mittelwert; die einzelnen Längen und die Nullpunkte gehören in Ihre Steuerung. Einen Nullpunkt **addiert** man zum Geberwinkel: wahrer Winkel = Geberwinkel + Nullpunkt. Eine Änderung, die kleiner ist als ihr eigener Standardfehler, wird genannt: Sie kann bloßes Messrauschen sein. Längen und Winkel zählen danach, wie genau jede Art gemessen wurde. Nicht gefunden werden schiefe Gelenke, Durchbiegung unter Last und Längen aus einer
URDF-Datei (deren Nullpunkte schon). In der App: Reiter Inbetriebnahme; in Python `calibration_poses` und `calibrate`, über MCP
`calibrate_geometry`.

## Sehen, wohin Moment und Energie gehen

Sechs Ansichten nehmen jeweils einen Effekt für sich heraus, statt ihn im Momentverlauf zu lassen: wofür jeder Motor sein Moment braucht, wohin die Energie eines Zyklus geht, was die Reibung jeder Führung tut, wie warm Wicklungen, Getriebe und Führungen werden, was jeder Riemenabschnitt trägt und was ein Effekt ändert, wenn man ihn ausschaltet. Wie jede Größe berechnet wird, steht in der [Modellreferenz](modellreferenz.md#effektansichten).

**Momentenaufteilung.** `--breakdown DATEI` schreibt je Motor Spitze und Effektivwert der vier Anteile seines Moments über den analysierten Durchlauf, und die des Moments selbst:

```text
$ cargo run -q --release -p sim-cli -- analyze t-gantry --breakdown breakdown.csv
$ cat breakdown.csv
motor,part,peak_torque_nm,rms_torque_nm,torque_unit
a,inertia,3.944933e-1,9.184195e-2,N m
a,gravity,1.390654e-1,1.211371e-1,N m
a,friction,3.329708e-1,2.335440e-1,N m
a,rest,8.726200e-2,1.156734e-2,N m
a,torque,7.830811e-1,2.859826e-1,N m
b,...
```

- **inertia** (Trägheit): was jede bewegte Masse beschleunigt, und die Rotoren und Riemenscheiben, die sich mit der Last drehen.
- **gravity** (Schwerkraft): was die Last gegen ihr Gewicht hält. Beim T-Portal hält jeder Motor (m_z + m_Trume) g r / (2 i) = 0,139 N m (m_Trume die 0,13 kg der senkrechten Riementrume), einer nach oben, einer nach unten.
- **friction** (Reibung): Führungen, Motorwellen und Bremsen, Getriebeverluste, Umlenkrollen, Energiekette.
- **rest** (Rest): alles andere, vor allem Riemen und Getriebe: die Last, die am Riemen hinter den Motoren zurückbleibt, Schwingen, Lose. Dazu Welligkeit und Rastmoment, Zahneingriff, Prozesskraft und Endanschläge.

In jedem Augenblick ergeben die vier Anteile zusammen das Motormoment. Ihre Spitzen und Effektivwerte tun das nicht: Sie fallen zu verschiedenen Zeiten an. Ein Rest, der gegen das Moment groß ist, heißt: Riemen oder Getriebe tragen viel; im starren Modell ist er fast null.

**Energiebilanz.** `--budget DATEI` schreibt, wohin die über den Durchlauf aus der Einspeisung bezogene Energie ging, in Joule und als Anteil daran:

```text
$ cargo run -q --release -p sim-cli -- analyze t-gantry --budget budget.csv
$ cat budget.csv
item,energy_j,share
supply,4.521755e2,1.000000
copper.a,1.063429e1,0.023518
copper.b,9.395859e0,0.020779
emf.a,2.740780e1,0.060613
emf.b,2.511804e1,0.055549
resistor,0.000000e0,0.000000
discharge,0.000000e0,0.000000
line_module,9.043509e0,0.020000
power.guide_x,5.243811e1,0.115969
power.guide_z,1.901667e1,0.042056
...
power.shaft_a,3.176587e1,0.070251
power.shaft_b,3.176582e1,0.070251
power.gearbox_a,1.177991e2,0.260516
power.gearbox_b,1.177917e2,0.260500
power.belt,1.947305e-3,0.000004
...
windings,-5.465294e-7,-0.000000
capacitors,-8.203424e-4,-0.000002
energy.kinetic,6.650769e-7,0.000000
energy.potential,1.280238e-6,0.000000
energy.elastic,-1.343740e-6,-0.000000
payload,-2.206481e-4,-0.000000
unaccounted,-6.332159e-5,-0.000000
```

| Zeile | Bedeutung |
| --- | --- |
| `supply` | Energie aus der Einspeisung. Mit `effects.dc_link` was der Gleichrichter (oder das Line Module) aus dem Netz in den Zwischenkreis bezogen hat; ohne, was die Antriebe bezogen haben, weniger was sie zurückgespeist haben |
| `copper.<motor>` | Kupferverlust jeder Wicklung |
| `emf.<motor>` | Nur wo `drive.back_emf_constant_v_s_rad` von der Drehmomentkonstante abweicht: der Magnet- und Eisenverlust, der daraus folgt, (kE − kt) · i · ω; bei einem Schrittmotor das Rastmoment, das seine Magnete geben und zurücknehmen |
| `resistor` | Der Bremswiderstand (mit `effects.dc_link`) |
| `discharge` | Mit `effects.dc_link`: was die Zwischenkreise abgeschalteter Antriebe über ihre Entladewiderstände verloren haben (`ratings.dc_link_discharge_time_constant_s`) und der Gleichrichter nachgeliefert hat; 0, solange die Antriebe an sind |
| `mains` | Mit `effects.regenerative_supply`: was das Line Module ins Netz zurückgespeist hat |
| `line_module` | Mit `effects.dc_link`: was der Gleichrichter oder das Line Module von dem verloren hat, was es aufgenommen hat (2 % am T-Portal), mit `effects.regenerative_supply` auch von dem, was es zurückgespeist hat |
| `power.<ort>` | Jeder Verlust der Maschine: Führungsreibung je Führung, Umlenkrollen, Energiekette, Wellenreibung und Bremse je Motor, Getriebe je Motor, Riemendämpfung, Dämpfung von Rahmen und Z-Führung, Endanschläge, und `power.other` für Welligkeit, Rastmoment, Zahneingriff und Prozesskraft (diese können Energie abgeben wie aufnehmen) |
| `windings`, `capacitors` | Was die Induktivität der Wicklungen und die Zwischenkreiskondensatoren am Ende mehr halten als am Anfang |
| `energy.kinetic`, `.potential`, `.elastic` | Was die Maschine am Ende des Durchlaufs mehr hält als am Anfang; bei einem wiederholten Zyklus nahe null |
| `payload` | Energie, die mit der abgesetzten Nutzlast ging, weniger der, die mit der aufgenommenen kam |
| `obstacles` | Mit `effects.crash` und einem bewegten Hindernis: die Arbeit, mit der die bewegten Hindernisse geschoben haben, negativ, weil sie sie zuführen |
| `crash` | Mit `effects.crash`: die Arbeit, die das Zurückdrücken der Hindernisse der Maschine genommen hat (was ihre Dämpfung verlor und ihre Federn halten) |
| `unaccounted` | Was die Zeilen von der Einspeisung übrig lassen. Unter 0,1 % davon auf jeder Konfiguration, auch den verlustfreien. Die elektrische Seite allein (Einspeisung gegen Kupfer, Widerstand, Netz, Line Module, Wicklungen, Kondensatoren und die Arbeit der Momente an den Wellen) wird auf ein Millionstel der Einspeisung geprüft: Der Wicklungsstrom wird zusammen mit der Mechanik integriert |

Beim Standard-T-Portal nehmen die Getriebe die Hälfte der Energie aus der Versorgung, die Führungen ein Sechstel, die Motorwellen ein Siebtel und die Zeilen `emf` ein Neuntel; Wicklungen und Gleichrichter nehmen je einige Prozent, die Riemendämpfung fast nichts und der Bremswiderstand nichts.

**Reibung je Führung.** Die App zeichnet je Führung die Reibkraft beim stationären Gleiten über der Geschwindigkeit (Coulomb-Niveau, viskoser Anteil und der Stribeck-Anstieg zum Stillstand hin) bei der jetzigen Führungslast, und den Punkt, an dem die Führung gerade ist. Ein Punkt neben der Kurve ist eine Führung, die nicht stationär gleitet: beim Losbrechen, Umkehren oder Halten. Die Kommandozeile hat diese Ansicht nicht; `sim-cli run` schreibt dieselben Signale (`axis.<id>.friction_speed`, `_coulomb`, `_viscous`, `_stiction`, `_load_scale`).

Die Momentanteile, Verlustleistungen und Energieanteile sind ebenfalls Signale: `sim-cli run` schreibt sie, die Scopes der App können sie zeigen und eine SPS kann sie lesen.

**Temperaturen.** Die App zeichnet die Übertemperatur jeder Motorwicklung über das Zeitfenster der Oszilloskope und, mit dem Effekt „Erwärmung von Getriebe und Führung“ (`effects.part_heating`, standardmäßig aus), die jedes Getriebes und jeder Führung. Jedes davon erwärmt sich mit seinem eigenen Verlust (`power.gearbox_*`, `power.guide_*`) über einen Wärmewiderstand, mit einer Zeitkonstante und bis zu einer zulässigen Übertemperatur; alle drei stehen in `[thermal]` der Konfiguration. Die Tabelle zeigt für jedes die Übertemperatur jetzt, ihren Endwert, wenn der analysierte Zyklus lange wiederholt wird (für ein Bauteil: Wärmewiderstand mal mittlerer Verlust), die zulässige Übertemperatur und den Anteil des Endwerts daran, über 100 % mit „(über dem Zulässigen)“ markiert. Der Anteil ist der des Endwerts, weil die Übertemperatur jetzt viele Minuten lang nur wenige Prozent davon ist; `gearbox-thermal` und `guide-thermal` prüfen denselben Endwert. Ein Direktantrieb (EXCT-30: Getriebeübersetzung 1) hat kein Getriebe, das sich erwärmt; sein `power.gearbox_*` ist die Dämpfung der Kupplung und heißt so. In der 3D-Ansicht nehmen Motorgehäuse, Getriebe, der Schlitten und (T-Portal) die Z-Achse die Farbe ihrer Übertemperatur gegenüber der zulässigen an: blau kalt, gelb bei der Hälfte, rot bei der zulässigen, magenta darüber; die Ansicht zeichnet diese Skala. Mit den Standard-Zeitkonstanten von 20 bis 40 Minuten zeigt eine Minute der Oszilloskope nur einen langsamen Anstieg; wer ein Bauteil einschwingen sehen will, verkürzt seine Zeitkonstante. Mit dem Effekt „Temperaturen wirken auf Reibung, Getriebeverluste und Riemensteifigkeit“ (`effects.thermal_feedback`, standardmäßig aus) erwärmen sich die Bauteile ebenso und wirken zurück: die viskose Reibung einer Führung folgt der Viskosität ihres Schmierstoffs (das 0,28-Fache bei 30 K über 20 °C), ein Getriebe verliert weniger, wenn sein Öl dünner wird (ein Getriebe mit 95 % hat bei 30 K 96,8 %, wenn die Hälfte seines Verlusts als viskos gilt), und die Steifigkeit des Riemens folgt ein wenig der Umgebungstemperatur. Die Werte stehen in `[thermal_feedback]`: Umgebungstemperatur, Bezugstemperatur, für die Reibung und Wirkungsgrad der Konfiguration gelten, Viskositätsverlauf des Schmierstoffs, viskoser Anteil des Getriebeverlusts und Steifigkeitsverlust des Riemens je Kelvin. Der Effekt ersetzt `effects.temperature`, dessen zwei von Hand gesetzte Faktoren nicht verwendet werden, solange er an ist. In einem Zyklus von Sekunden erwärmen sich die Bauteile mit den Standard-Zeitkonstanten von 20 bis 40 Minuten kaum; die Ergebnisse des Zyklus ändern sich daher nur, wo die Umgebungs- von der Bezugstemperatur abweicht. Wer ein Bauteil dort einschwingen sehen will, wo Verlust und Wärmeabfuhr sich ausgleichen, verkürzt seine Zeitkonstante. Die Kommandozeile schreibt die Übertemperaturen mit `run` (Signale `motor.<id>.winding_temperature`, `temperature.<bauteil>`).

**Riemenzähne und Trume.** Mit `effects.belt_tooth_jump` (standardmäßig aus) steigen die Zähne des Riemens aus den Lücken einer Motorscheibe, wenn die Zugkraft dort übersteigt, womit die Kraft im Leertrum sie hält (`belt.tooth_jump_factor` mal Zähne im Eingriff mal Teilung durch Radius, mal Kraft im Leertrum: teilen sich beide Trume die Zugkraft gleich, mit den Standardwerten etwa das 1,5-Fache der Vorspannung), und der Riemen rutscht einen Zahn weiter oder zurück. Die Signale `pulley.<motor>.tooth_jumps` zählen die Sprünge, `pulley.<motor>.tooth_slip` ist der Schlupf des Riemens über der Scheibe; `power.tooth_jump` ist, was die Sprünge verbrauchen, in der Energiebilanz. Jeder Sprung im Zyklus lässt `belt-tooth-jump` durchfallen. Mit `effects.belt_span_vibration` (standardmäßig aus) hat jedes freie Trum seine erste Quereigenfrequenz, Wurzel(Kraft / Masse je Meter) / (2 · Länge), als Signal `belt.span.<i>.frequency`, und `belt.span_detuning` gibt an, wie weit die nächstliegende davon von dem entfernt ist, was der Antrieb anregt: Zahneingriff (Riemengeschwindigkeit durch Teilung) sowie Drehmomentwelligkeit und Rastmoment der Motoren. `belt-span-resonance` fällt durch, wo ein Trum bei konstanter Geschwindigkeit der Achsen näher als `ratings.belt_span_resonance_band` (10 %) an einer Anregung läuft. Berechnet werden nur die Frequenzen, nicht wie weit ein Trum ausschwingt.

**Riemenabschnitte.** Je Abschnitt die Riemenkraft (die Vorspannung gestrichelt) und die Dehnung in mm über das Zeitfenster der Oszilloskope, und eine Tabelle beider Werte jetzt mit der zulässigen Kraft (`ratings.belt_max_tension_n`) und dem Anteil daran. Die zulässige Kraft ist nicht eingezeichnet: beim Fünffachen der Vorspannung würde sie die Linien flach drücken. Die Dehnung ist die Länge des Abschnitts weniger seines ungedehnten Riemens, ein Abschnitt bei Vorspannung ist also auch gedehnt (0,18 mm auf 0,3 m bei 300 N und EA = 5·10⁵ N). Die 3D-Ansicht färbt jeden Abschnitt nach derselben Kraft: das eigene Dunkelgrau des Riemens bei Vorspannung, darüber zu Rot hin (rot bei doppelter Vorspannung), darunter zu Blau hin (blau, wenn er schlaff ist); die Ansicht zeichnet diese Skala mit ihren Zahlen. `sim-cli run` schreibt die Signale `belt.<i>.tension` und `belt.<i>.stretch`.

Der Vergleich nutzt die Zeitpunkte des eingeschalteten Laufs im gemeinsamen Intervall. Der ausgeschaltete
Lauf wird linear interpoliert. Die CLI nennt Stichprobenzahlen und Zeitspanne auf der Fehlerausgabe.
Ungültige Zeitachsen, fehlende Überdeckung oder eine Antriebsabschaltung verhindern einen erfolgreichen Vergleich.

**Ein Effekt ein und aus.** `compare --effect NAME` lässt den analysierten Durchlauf des Zyklus zweimal laufen, mit `effects.NAME` ein und aus, gleich wie die Konfiguration ihn hat, und schreibt die gewählten Signale nebeneinander, einmal je Millisekunde; `--differences DATEI` schreibt je Signal Spitze und Effektivwert von ein weniger aus:

```text
$ cargo run -q --release -p sim-cli -- compare t-gantry --effect guide_friction --signal motor.a.torque --signal motor.b.torque --out compare.csv --differences diff.csv
$ head -3 compare.csv
time[s],motor.a.torque.on[N m],motor.a.torque.off[N m],motor.b.torque.on[N m],motor.b.torque.off[N m]
0,4.338834790e-2,8.700283961e-2,-1.393724446e-1,-1.123783171e-1
0.001,4.325381729e-2,8.703229087e-2,-1.393194156e-1,-1.122197710e-1
$ cat diff.csv
signal,unit,peak_difference,rms_difference
motor.a.torque,N m,1.055117e-1,4.672877e-2
motor.b.torque,N m,1.003155e-1,4.625140e-2
```

Ohne `--signal` wird jedes Signal geschrieben. In der App wählt der Teil „Effekt ein und aus“ der Effekt-Ansichten den Effekt und eine Größe der Oszilloskope (Moment, Drehzahl, Schleppfehler, ...), lässt den Vergleich im Hintergrund mit der Konfiguration laufen, wie sie ist, und legt beide Läufe übereinander: ein durchgezogen, aus gestrichelt in derselben Farbe, eine Farbe je Achse oder Motor, mit einer Tabelle der Differenz. Ein Effekt, der den Zeitablauf des Zyklus ändert (Eckenverschleifen, Input Shaping), wird nur über die Zeit verglichen, die beide Durchläufe haben.

## Fehler und Verschleiß einspeisen

Ein Teil kann ausfallen, verschleißen oder driften, während die Simulation läuft: eine Führung, die ihre Schmierung verliert, ein Riemen, der reißt, ein Motor, der Magnetfluss verliert, ein Geber, der hängt, ein Netz, das einbricht, eine Nutzlast, die schwerer ist, als die Steuerung denkt. Die Steuerung erfährt es nicht (außer mit `fault_options.controller_knows`), der Lauf zeigt also, was die Maschine tut und was die Antriebsüberwachung daraus macht.

```text
$ sim-cli faults single-axis
part	kind	result
motor.m	magnet_loss	ok
motor.m	current_limit	ok
...
cooling	fouling	error-fault-needs-effect: effects.part_heating
```

In der App hat der Reiter Parameter einen Abschnitt Fehler: jeder Fehler der Konfiguration mit Schwere, Start und Anstieg, Entfernen und eine Auswahl von Teil und Art zum Hinzufügen; einen Fehler, den die Maschine nicht aufnehmen kann, lehnt sie mit dem Grund ab, und die Konfiguration bleibt, wie sie war.

`faults MASCHINE` listet jedes Teil und jede Art, die die Maschine annimmt (mit `--set` oder `--config` des Laufs); `ok`, wo diese Konfiguration sie annimmt, sonst den Grund: ein Effekt, der eingeschaltet werden muss, ein Konfigurationswert, den die Maschine nicht hat, oder ein Ausfall, für den es kein Modell gibt (`error-fault-not-modelled`: eine zweite gebrochene Stange am vierarmigen Delta).

**Gebrochene Teile.** `link.<n>` der Arme (Sechsachser, SCARA, Palettierer, Arm auf Schiene) nimmt `bent` (verbogen), `crack` (Riss) und `link_break` (Bruch) an, `bar.2` des Palettierers `bar_break`, `rod.<n>` der Deltas `rod_break` (D3, D4, linear, H4), `arm.<Motor>` des D3 und D4 `arm_break`, und `cable.<n>` eines Seilroboters `anchor_shift` (Umlenkrolle verschoben) und `spooling` (Seil liegt auf den eigenen Windungen). Ein Bruch kommt ab Schwere 0,5 und heilt nicht von selbst (in eine laufende Simulation eingespeist, macht Schwere 0 die Maschine wieder ganz, nicht aber eine abgefallene Stange, solange die Plattform wegen eines anderen Bruchs noch lose ist); was abbricht, fällt frei bis zum Boden (dem unteren Ende des Arbeitsbereichs) und wird gezeichnet. Unterwegs stößt es an Hindernisse und an die anderen Teile der Maschine, rutscht an ihnen ab oder bleibt auf ihnen liegen; die Maschine spürt seinen Stoß nicht, und keine Kollisionsprüfung sieht es. Die Antriebe laufen weiter, denn die Steuerung weiß nichts davon: Ob einer auslöst, entscheidet seine Überwachung (`effects.drive_monitoring`), und wie ausgeliefert tut es meist keiner. Ein Antrieb überwacht seinen eigenen Motor, und der folgt auch ohne Stange oder Glied, oft mit weniger Last: Sein Schleppfehler bleibt an den Armen unter 0,1 rad und an den Deltas meist unter 0,8 rad, das Fenster ist 1 rad. Das Drehmomentband (`drive.torque_band`, ab Werk aus) sieht mehr: Mit 0,3 löst es nach einem Bruch bei 0,3 s am Linear-Delta nach 0,01 s und am D3 nach 0,35 s aus, mit 0,1 am Sechsachser und am Palettierer binnen 0,02 s, im gesunden Zyklus jeweils nicht; das verlorene Glied des SCARA und eine verlorene Stange des D4 oder des H4 findet es nicht. `fault_options.controller_knows` wird mit einem Bruch abgelehnt: Für eine Maschine, die ihre Posen nicht mehr erreicht, gibt es keine Planung.

```
$ sim-cli run delta-d3 --cycle --time 1 --fault rod.1:rod_break:1:0.3 --out trace.csv
$ sim-cli run palletiser --cycle --time 2 --fault link.3:link_break:1:0.5 --out trace.csv
```

```text
$ sim-cli run single-axis --cycle --time 1.5 --set effects.drive_monitoring=true --fault guide:friction:1:0.5 --out trace.csv
Fehler: konfiguriert (Teil Art, Schwere jetzt ab Start) guide friction, 1.00 from 0.5000 s
Fehler: keine Antriebsüberwachung hat ausgelöst
```

`--fault TEIL:ART[:SCHWERE[:START_S]]` (Schwere 1 und Start 0, wo sie fehlen; mehrfach möglich) speist den Fehler ein. Er ist ein Eintrag der Liste `[[fault]]` der Konfiguration: Fehler eines Teils und einer Art dort und die von `[maintenance]` wirken alle zusammen (zwei Reibungsfehler multiplizieren sich), gleich in welcher Reihenfolge. Der Bericht nennt je Fehler die Überwachung, die ihn fand, und wie lange nach dem Start, oder sagt, dass keine ausgelöst hat. Einen Fehler, den die Maschine nicht annehmen kann, bricht den Lauf mit dem Grund ab und ändert nichts. Die Schwere reicht von 0 (gesund) bis 1 (so schlimm, wie die Art geht); das Gesetz, das sie in eine Änderung des Teils übersetzt, steht in `faults.toml` und `wear.toml` und wird je Konfiguration durch `[fault_law.NAME]` ersetzt; die mitgelieferten Gesetze sind Schätzwerte, siehe [Was nicht validiert ist](validierung.md#was-nicht-validiert-ist).

**Woran man einen Fehler erkennt.** `sim-cli diagnose MASCHINE --fault ...` fährt zwei Durchgänge des Zyklus mit den Fehlern und ohne sie und nennt das Signal, das sich am meisten unterscheidet (Moment, Strom, Drehzahl und Schleppfehler jedes Motors, Position jeder Achse; der Effektivwert des Unterschieds über der Spanne des gesunden Signals), und wo man darin sucht: ein Muster in der Last eines Motors, das so oft je Umdrehung wiederkehrt, mit seiner Frequenz bei der höchsten Drehzahl des Laufs, oder ein Stück des Wegs, an dem die Last bei jeder Überfahrt anders ist. Hat der Fehler eine eigene Geometrie (der Kugelüberlauf eines Lagers, der Ort einer Delle), sagen die letzten Zeilen zum Vergleich, was sie vorhersagt. Diese Geometrie ist ein Beispiel (`[fault_law]`: ein Lager 6205, eine Planetenstufe mit 18 Zähnen am Sonnenrad), nicht das Teil in Ihrer Maschine: Tragen Sie die eigene ein, bevor Sie mit einem gemessenen Spektrum vergleichen. In der App macht der Knopf Diagnose im Abschnitt Fehler dasselbe, in Python `diagnose`, über MCP `diagnose_faults`; `--report DATEI.pdf` (oder .html) schreibt es als Bericht. Eine Aufzeichnung der echten Maschine wird dabei nicht gelesen: Dafür gibt es `replay` und `identify`.

```text
$ sim-cli diagnose single-axis --fault bearing:inner_race --lang de
Zeigt ihn am besten (Unterschied als Anteil der Spanne des gesunden Signals): motor.m.following_error (RMS: gesund 3.6219e-3 rad, mit Fehler 4.7213e-3 rad, Unterschied 3.0808e-3 rad; 14.7 %)
In der Last dieses Motors nach einem Muster suchen, das je Umdrehung wiederkehrt (Ordnung, Frequenz bei der höchsten Drehzahl des Laufs, Höhe an der Motorwelle, Anteil an dem, was Drehzahl und Beschleunigung nicht erklären): 5.42 × m (216.7 Hz), 1.801e-1 N m, 83 %
Die Geometrie in [fault_law] gibt diese Ordnung oder ein Vielfaches davon (vorgegeben ist ein Beispiel, nicht das Teil dieser Maschine: ein Lager 6205, eine Planetenstufe mit 18 Zähnen am Sonnenrad; die eigene eintragen): 5.415 × m (216.7 Hz)
Danach: motor.m.current (RMS: gesund 3.7515e-1 A, mit Fehler 4.3815e-1 A, Unterschied 7.8114e-2 A; 5.7 %)
Danach: motor.m.torque (RMS: gesund 3.9958e-1 N m, mit Fehler 4.6638e-1 N m, Unterschied 8.2945e-2 N m; 5.7 %)
```

Sticht weder ein Muster noch eine Stelle heraus, sagt sie das: Eine Änderung des Niveaus (mehr Reibung, ein schwächerer Motor) hat keine, eine Last, die sich anders ändert, heißt nicht eindeutig, und eine unter der Auflösung des Stroms im Antrieb zu klein. Ein Motor, der im Zyklus nur ein, zwei Umdrehungen macht (die Arme eines Deltas), zeigt selten ein Muster; eine längere oder gleichmäßige Fahrt zeigt es besser. Zwei Achsen, die zusammen fahren, lassen sich nach der Stelle nicht unterscheiden, und ein Zahn, der im ganzen Weg nur einmal herumkommt, sieht wie eine Stelle aus. Verglichen wird eine Simulation mit sich selbst; an einer echten Maschine ist der gesunde Lauf eine Messung aus der Zeit, als sie neu war.

**Aufnahmen, um eine Erkennung zu lehren.** `sim-cli faults MASCHINE --dataset ORDNER` schreibt beschriftete Aufnahmen, um ein Programm, das Fehler erkennt, zu trainieren und zu prüfen. `--samples N` Maschinen (10) werden aus den `[bounds]` der Konfiguration gezogen; jede fährt ihren Zyklus gesund und noch einmal mit jedem Fehler aus `--fault`, ohne einen mit jedem, den die Konfiguration annimmt, mit jedem Anteil seiner Schwere aus `--severities 0.5,1`. Mit `--onset` beginnt der Fehler irgendwo in der Aufnahme, `--time` und `--sample-s` geben ihre Länge (zwei Durchläufe des Zyklus) und den Abstand der Abtastwerte (1 ms) an, `--seed` zieht andere Maschinen.

```text
$ sim-cli faults single-axis --set effects.sensor_noise=true --set effects.drive_monitoring=true \
      --samples 4 --severities 0.5,1 --dataset aufnahmen --lang de
Aufnahmen: 852
Fehlerarten, die diese Konfiguration nicht annimmt (die Gründe stehen in dataset.toml): 81
Aufnahmen, die eine gezogene Maschine nicht annahm (die Gründe stehen in runs.csv): 8
Aufnahmen, deren Fehler kein Messwert zeigt (difference unter 0.001 in runs.csv); sie kann keine Erkennung lernen: 175
```

Im Ordner liegen ab `runs/00000.csv` die Aufnahmen: die Zeit, je Motor, was sein Antrieb misst (Winkelsollwert und Winkel des Gebers, Drehzahlsollwert und Drehzahl, Momentensollwert, Strom der Stromsensoren, Spannung, Zwischenkreisspannung), und zuletzt die Beschriftung `fault.severity`, 0, bis der Fehler beginnt. `runs.csv` hat eine Zeile je Aufnahme: von welcher Maschine sie ist (`draw`), Teil, Art, Schwere und Beginn des Fehlers, was die Antriebe abgeschaltet hat und wann, wie weit die Messwerte vom gesunden Lauf derselben Maschine liegen (`difference`, bezogen auf die Spanne des gesunden Signals, und in welchem Signal) und jeden Wert, mit dem die Maschine gezogen wurde. `dataset.toml` sagt, womit der Datensatz gemacht ist, nennt die Spalten und die ausgelassenen Fehler mit Grund. Dieser Lauf braucht 22 s und 260 MB. In Python heißt das `ks.fault_dataset`; die App und der MCP-Server haben es nicht.

Worauf zu achten ist: Die Aufnahmen eines `draw` sind dieselbe Maschine; in Training und Prüfung also nach `draw` teilen, nie nach Aufnahme, sonst wird eine Erkennung dafür gelobt, dass sie die Maschine kennt. `effects.sensor_noise` einschalten, sonst lernt sie aus Stellen, die kein Antrieb hat. Zuerst `difference` ansehen: Eine Bremse, die nicht mehr schließt, zeigt sich nicht in einem Zyklus, der sie nie schließt. Die Gesetze, die aus einer Schwere eine Änderung machen, sind Beispiele, solange in `[fault_law]` keine eigenen stehen. `crates/sim-py/examples/fault_detection.py` ist ein ausgearbeitetes Beispiel ([Python-Modul](python.md#datensätze-von-fehlern)).

**Fehler an einer Stelle.** Eine Delle in der Schiene, Schmutz, eine gerissene Litze im Riemen, ein Zahn der Zahnstange: `--set 'fault=[{part="guide", kind="dent", position_m=0.3}]'` sagt, wo an der Achse; ohne `position_m` ist es die Mitte des Wegs. `belt:bald_spot` (ein Stück Riemen ohne Zähne, das nur auf der Riemenscheibe rutscht) und `belt:tracking_off` (ein Riemen, der bis an die Bordscheibe läuft) nehmen die Angabe auch.

**Riemen, Führungen und Spindeln, die nicht genau laufen.** `belt:flange_rub`, `belt:contaminated`, `idler:runout` und `screw:bent` zeigen sich im Motormoment oder in der Lage des Schlittens, eine krumme Spindel erst nahe ihrer kritischen Drehzahl. `guide:play` und `guide:rail_bowed` zeigen sich quer zum Weg, an den Achsen, die die Führung trägt; eine Maschine mit nur einer Linearachse lehnt sie ab. Mit `gearbox:ratcheting` springt ein Wellgetriebe bei zu viel Moment um ganze Zähne weiter.

**Motoren, Antriebe und Netz.** Bei `motor.m:turn_short` (Windungsschluss), `motor.m:transistor_open`, `motor.m:hall_stuck`, `motor.m:current_offset` und am Asynchronmotor `motor.m:rotor_bar_broken` (gebrochener Läuferstab) schwankt das Moment mit dem elektrischen Winkel des Motors; `sim-cli diagnose` nennt die Ordnung, die aus den Polpaaren folgt. `motor.m:ground_short` (Erdschluss) schaltet die Antriebe sofort ab. `motor.m:drive_fan_stopped` (Lüfter steht) zeigt sich erst nach Minuten. Mit `brake:engages_late` fällt eine senkrechte Achse ein Stück, bevor die Bremse hält. `supply:phase_loss`, `supply:mains_high`, `supply:regen_failed`, `dc_link:resistor_undersized` und `dc_link:resistor_fouled` brauchen den simulierten Zwischenkreis (`effects.dc_link`); fehlt einem Fehler sein Effekt, nennt die Meldung ihn.

**Sensoren, Schalter und der Takt der Steuerung.** `load_encoder:dirt` (Schmutz auf dem Maßstab) verschiebt die Achse jenseits der schmutzigen Stelle. `reference_switch.x:moved` (verrutschter Referenzschalter) verschiebt sie überall, ab der nächsten Referenzfahrt (beim Start oder beim Einschalten); bei `reference_switch.x:lost` bleiben die Antriebe aus. Mit `limit_switch.x:lost` läuft eine Achse über ihr Ende hinaus; dafür müssen die Endschalter in der Konfiguration stehen (`limit_switch.overtravel_m`). `motor.m:temperature_sensor_low` braucht eine Abschalttemperatur (`drive.motor_temperature_trip_rise_k`). Bei `fieldbus:plc_slow`, `fieldbus:clock_drift` und `motor.m:sync_lost` kommen die Sollwerte zu spät. Am Wickler verschiebt `dancer:sensor_drift` den Tänzer aus seiner Mitte.

**Lose Teile.** `pulley:slip`, `pinion:slip`, `coupling:slip` und `gearbox:teeth_stripped` übertragen nur ein begrenztes Moment und rutschen darüber; `clamp:slip` lässt den Riemen am Schlitten nach, bei `clamp:plate_loose` rutscht seine Klemmplatte zwischen ihren Schrauben, bei `web:slip` schwimmt die Bahn auf der Walze des Wicklers. `pulley:bore_wear`, `screw:nut_loose`, `screw:bearing_play` und `joint:pin_wear` sind Spiel. Was gerutscht ist, bleibt gerutscht: Der Motorgeber sieht es nicht, das Werkzeug steht also neben seinem Ziel, bis die Achse neu referenziert wird (`load_encoder` sieht es). Die Reibungswärme steht in der Zeile `fault` der Energiebilanz. `--fault pulley.a:slip:0.5` lockert nur einen Antrieb. Die Werte bei Schwere 1 sind Schätzwerte, siehe die [Konfigurationsreferenz](../config-reference.md#fault-fault_options-and-fault_law).

**Fundament, Gestell und Boden.** `base:not_level` (schief aufgestellt), `frame:warmed` (warmes Gestell) und, mit `effects.base_compliance`, `floor:vibrates` (der Boden schwingt) gehen an jeder Maschine. Die ersten beiden sehen die Antriebe nicht: Das Werkzeug steht im Raum daneben, oder die Motoren halten gegen eine Schräge. `stop:moved` (verschobener Anschlag) zeigt sich erst, wo eine Achse ihren Anschlag erreicht, `hose:stiff` und `hose:snagged` (Schlauch zu steif oder hängen geblieben) im Moment eines Armgelenks.

**Arme, Deltas und Seilroboter.** `link.2:bearing_play` (Lagerspiel), `joint:bolts_loose` (lose Schrauben), `link.2:tube_filled` (Wasser im Rohr) und `link.2:yields` (ein Zusammenstoß verbiegt das Glied, und es bleibt verbogen) gibt es an Armen. Ein Delta nimmt `arm.<motor>:length_error` und je Stange `rod.1:bent`, `rod.1:joint_worn`, `rod.1:joint_seized`, `rod.1:springs_weak` und `rod.1:joint_released`; ein Seilroboter `cable.<winde>:slack`, `stretched`, `frayed`, `pulley_detached` und `caught`. `sim-cli faults MASCHINE` nennt die Namen, die Ihre Maschine hat.

**Greifer und was sie halten.** `gripper:cup_leaks` (undichter Sauger), `gripper:supply_low` (zu wenig Vakuum), `gripper:jaws_worn` und `gripper:spring_weak` (Backen ohne Reibung oder Kraft) brauchen die Werte des Greifers in `[gripper]`; ein Teil, das mehr verlangt, als übrig ist, fällt. `payload:slips` lässt ein Teil rutschen, das auf seinem Werkzeug steht (`payload.product.support = "stands"`); das Signal `fault.part_slid` sagt, wie weit. `payload:stuck` hält es im Greifer fest. `valve.<zylinder>:stuck` lässt ein Pneumatikventil stehen, wo es steht.

**Verschleiß der ganzen Maschine.** `maintenance.level` (0 gut gewartet, 1 vernachlässigt) oder `maintenance.hours` (das Alter; 20 000 h sind eine Lebensdauer) setzt jede Verschleißart, für die die Maschine Werte hat, auf einmal auf diese Schwere. Eine vernachlässigte Maschine braucht für denselben Zyklus mehr Energie und liegt weiter von ihren Sollwerten.

**In eine laufende Simulation.** Aus Python `sim.inject_fault(part, kind, severity)` (der Fehler beginnt jetzt; ein abgelehnter löst eine Ausnahme mit dem Grund aus und ändert nichts), `ks.faults(config)` liefert die Tabelle und `ks.fault_run(config, ...)` den Bericht; der MCP-Server hat `list_faults`, `inject_fault` (ein Eintrag der Fehlerliste der Sitzung, wie `--fault`: er wirkt zusätzlich, eine Wiederholung verstärkt also, und Schwere 0 hebt nichts auf), `clear_faults` und `run_with_faults`. Eine SPS schreibt `TEIL:ART[:SCHWERE[:START_S]]` auf den OPC-UA-Knoten `command.fault` (eine Ablehnung steht in `status.refused`); eine FMU hat den String-Eingang `command.fault` (START_S auf der Uhr des Importeurs; einer vor dem Start des Experiments zählt als dieser Start). Ein so eingespeister Fehler (Python, OPC UA, FMU) ersetzt den eingespeisten Fehler seines Teils und seiner Art, der vor ihm begann, ab seinem Beginn, derselbe Fehler noch einmal addiert sich also nicht, und Schwere 0 hebt ihn auf (einer, der früher beginnen soll, hebt keinen noch kommenden auf); die Fehler der Konfiguration und von `[maintenance]` bleiben und wirken mit ihm zusammen (`fault[].injected` in der [Konfigurationsreferenz](../config-reference.md#fault-fault_options-and-fault_law)).

Alle Schlüssel: [`[[fault]]`, `[fault_options]` und `[fault_law]`](../config-reference.md#fault-fault_options-and-fault_law); die Modelle und ihre Prüfungen: [Fault injection](modellreferenz.md#fehlereinspeisung).

## Signale aufzeichnen, Antriebe sperren

```text
$ sim-cli run single-axis --cycle --time 2.5 --out trace.csv
```

Schreibt jedes Signal als CSV, eine Spalte je Signal mit der Einheit in der Kopfzeile (`axis.x.position[m]`, `motor.m.torque[N m]`, ...).

| Option | Wirkung |
| --- | --- |
| `--move a,b` | Eine Punkt-zu-Punkt-Bewegung zu dieser Pose, alle Achsen synchron |
| `--cycle` | Den konfigurierten Zyklus fahren |
| `--trajectory FILE`, `--path FILE [--time-optimal]` | Siehe [Eine Bahn fahren](#eine-bahn-fahren-und-den-bahnfehler-ablesen) |
| keine davon | Die Maschine steht in ihrer Startpose |
| `--time SECONDS` | Simulierte Zeit. Standard 2 |
| `--every STEPS` | Jeden N-ten Basisschritt schreiben (eine ganze Zahl ab 1). Standard 16, das ist eine Zeile je Millisekunde |
| `--disable-at SECONDS` | Die Antriebe zu diesem Zeitpunkt sperren |
| `--stop-at SECONDS [--stop-category 0\|1\|2]` | Die Maschine zu diesem Zeitpunkt in dieser Stoppkategorie anhalten (ohne Angabe 0; siehe [Not-Halt](#wie-weit-fährt-sie-nach-einem-not-halt)) |

Die Signale (in Klammern der Name, unter dem die App die Größe zeigt):

| Signal | Einheit | Bedeutung |
| --- | --- | --- |
| `time` | s | Simulierte Zeit |
| `payload` | 0 bis 1 | Der Anteil der Nutzlast, den die Maschine trägt: 1 angehängt, 0 nicht, mit `effects.gripper_time` über die Schließzeit des Greifers steigend und über seine Öffnungszeit fallend (der Anteil der Steuerung: Kran und Gelenkarm nehmen die Last als Sprung, wenn der Greifer fertig ist; Getragener Anteil) |
| `axis.<id>.position`, `.velocity` | m, m/s | Position und Geschwindigkeit des Werkzeugs (am T-Portal in X: der Werkzeugspitze über dem Boden, also Schlitten auf dem Träger plus `frame.deflection` plus `axis.x.tool_deflection`) |
| `axis.<id>.position_setpoint`, `.velocity_setpoint`, `.acceleration_setpoint` | m, m/s, m/s² | Lagesollwert, Geschwindigkeitssollwert und Beschleunigungssollwert der Steuerung, nach dem Input Shaping und vor der Feldbus-Totzeit, wie der letzte Profiltakt sie gesetzt hat |
| `setpoint_age` | s | Wie lange der Profiltakt diese Sollwerte zum Zeitpunkt der Abtastung schon hält (0 bis ein Takt): der Plan jetzt ist Lage + (Geschwindigkeit + Beschleunigung · Alter / 2) · Alter, wogegen der [Lagefehler des Werkzeugs](modellreferenz.md#lagefehler-des-werkzeugs) gemessen wird |
| `axis.<id>.following_error` | m | Schleppfehler der Motoren, auf die Werkzeugachsen umgerechnet |
| `motor.<id>.angle`, `.speed` | rad, rad/s | Winkel und Drehzahl der Motorwelle, vor dem Getriebe |
| `motor.<id>.torque`, `.torque_command` | N m | Drehmoment aus dem Wicklungsstrom und der Momentensollwert des Drehzahlreglers dafür, nach der Momentengrenze |
| `motor.<id>.current`, `.voltage`, `.electrical_power` | A, V, W | Strom, Spannung und elektrische Leistung der Wicklung |
| `motor.<id>.winding_temperature` | K | Übertemperatur der Wicklung |
| `motor.<id>.dc_link_voltage`, `.braking_resistor_power` | V, W | Zwischenkreisspannung und Leistung am Bremswiderstand. Mit `effects.shared_dc_link` für jeden Motor gleich |
| `motor.<id>.speed_command`, `.following_error`, `.angle_setpoint` | rad/s, rad, rad | Lageregler: Drehzahlsollwert, Schleppfehler, Winkelsollwert (der, mit dem der Regler verglich: feininterpoliert, symmetriert) |
| `motor.<id>.torque_feedforward`, `.torque_feedback`, `.speed_from_position` | N m, N m, rad/s | Ausgang des Drehzahlreglers in seinen zwei Teilen, Vorsteuerung (starres oder Trägheitsmodell, Reibung) und PI-Regler, und der Anteil des Lagereglers am Drehzahlsollwert (Kv mal Schleppfehler) |
| `gearbox.<motor id>.output_torque` | N m | Getriebe-Abtriebsmoment, an der Riemenscheibe. Das beurteilen die Prüfungen `pulley-torque`, `gearbox-peak` und `gearbox-continuous` |
| `belt.<n>.tension` | N | Riemenkraft im Riementrum n |
| `axis.<id>.belt_stretch` | m | Riemendehnung: Werkzeugposition minus dem, was die Winkel der Riemenscheiben ergeben |
| `axis.<id>.friction` | N | Reibkraft der Führung |
| `belt.slack_time` | s | Zeit ohne Riemenkraft: Sekunden, die irgendein Riementrum ohne Riemenkraft war, aufsummiert |
| `pulley.<id>.radial_load` | N | Radialkraft des Riemens auf die Scheibenwelle |
| `axis.<id>.guide_load` | N | Führungsbelastung |
| `frame.deflection` | m | Auslenkung des Gestells in X (T-Portal) |
| `axis.x.tool_deflection` | m | Auslenkung der Werkzeugspitze gegenüber dem Schlitten in X (T-Portal) |

**Antriebe sperren.** Mit `--disable-at` geben die Antriebe ab diesem Zeitpunkt kein Moment mehr ab. Die Motor-Haltebremsen fallen ein (`effects.holding_brake`, an beiden Maschinen, im elastischen und im starren Modell):

```text
$ sim-cli run t-gantry --move 0.5,0.2 --time 1.5 --disable-at 0.5 --out disable.csv
```

In diesem Lauf steht die Z-Achse bei 0,498 s auf 0,2275 m und bewegt sich; bei 1,498 s ruht sie auf 0,2245 m. Eine Bremse, die bei Drehzahl einfällt, rutscht mit ihrem Haltemoment (`motor.brake_torque_nm`) und nicht mehr, bis die Achse steht. Mit `--set effects.holding_brake=false` sinkt die Achse mit etwa 0,2 m/s weiter und steht bei 1,498 s auf 0,0036 m, kurz über dem unteren Ende ihres Verfahrwegs. Eine laufende Bewegung oder ein laufender Zyklus wird verworfen und nicht fortgesetzt. Solange die Antriebe gesperrt sind, kühlen ihre Wicklungen ab (mit `effects.winding_heating`, um den Faktor e je `motor.thermal_time_constant_s`), und ein Zwischenkreis über dem Netzniveau, nach einer Abschaltung, entlädt sich über seinen Entladewiderstand mit `ratings.dc_link_discharge_time_constant_s` (130 s, eine Schätzung) bis auf das Netzniveau.

## Eine SPS über OPC UA anbinden

```sh
cargo run --release -p sim-opcua -- t-gantry --port 4840 --lang de
```

Das gibt `OPC-UA-Server erreichbar unter opc.tcp://127.0.0.1:4840/` und den Ordner seiner Zertifikate (`Zertifikate in ...\pki: ...`) aus und lässt die Maschine in Echtzeit laufen, bis der Server beendet wird. Der Name der Maschine (oder `--machine-file`), `--config`, `--set` und `--trajectory`, gelesen wie von `sim-cli`, `--port` (Standard 4840), `--lang`, `--host` (Standard 127.0.0.1), `--cycle-ms` (Standard 10) und die Sicherheitsoptionen `--pki`, `--trust-all`, `--user`, `--user-cert` und `--renew-certificate` sind die einzigen Argumente. Eine Maschine, die der Simulator nicht hat, eine Konfiguration, ein Port, eine Sprache, eine Adresse oder ein Takt, die nicht lesbar sind, und jedes andere Wort werden mit einer Meldung und dem Code 2 abgelehnt. PLCopen-Bausteine je Achse, der Echtzeittakt und seine Messung, Beispiele für TwinCAT und CODESYS und der Dauertest stehen in [SPS-Inbetriebnahme](sps.md).

| Eigenschaft | Wert |
| --- | --- |
| Endpunkt | `opc.tcp://127.0.0.1:PORT/` |
| Sicherheit | None, und Basic256Sha256, Aes128_Sha256_RsaOaep und Aes256_Sha256_RsaPss mit Sign und mit SignAndEncrypt; anonym außer mit `--user` oder `--user-cert` (siehe [Sicherheit](sps.md#sicherheit)) |
| Namensraum | `urn:kinematics-simulation` |
| Knoten-IDs | Zeichenketten in diesem Namensraum, wie in der Tabelle unten |
| Aktualisierungsrate | Jedes Signal wird einmal je Takt der Simulationsschleife veröffentlicht: 100-mal je Sekunde beim voreingestellten `--cycle-ms 10` |

| Knoten | Typ | Zugriff | Bedeutung |
| --- | --- | --- | --- |
| `signal.<signal id>` | Double | lesen | Jedes Signal der [Signaltabelle](#signale-aufzeichnen-antriebe-sperren), z. B. `signal.axis.x.position`, `signal.motor.a.torque` |
| `command.target.<axis id>` | Double | schreiben | Fahrziel der nächsten Punkt-zu-Punkt-Bewegung, z. B. `command.target.x`. Zeigt die geplante Position, bis es geschrieben wird |
| `command.move` | Boolean | schreiben | `true` startet die Fahrt zu den Zielen |
| `command.setpoint.<axis id>` | Double | schreiben | Laufend übertragener Lagesollwert von der SPS. Der Simulator interpoliert über `profile.setpoint_interval_s` dorthin. Zeigt den Sollwert, dem die Steuerung folgt |
| `command.cycle` | Boolean | schreiben | `true` startet den Zyklus, `false` hält ihn nach dem laufenden Segment an |
| `command.disable` | Boolean | schreiben | `true` sperrt die Antriebe; die Bremsen fallen ein |
| `command.enable` | Boolean | schreiben | `true` gibt die Antriebe wieder frei |
| `command.stop_category` | Int32 | schreiben | 0, 1 oder 2 hält die Maschine in dieser Stoppkategorie an (siehe [Not-Halt](#wie-weit-fährt-sie-nach-einem-not-halt)); zeigt −1, bis es geschrieben wird |
| `command.path` | String | schreiben | Eine Bahn im Text einer Bahndatei (siehe [Eine Bahn fahren](#eine-bahn-fahren-und-den-bahnfehler-ablesen)), ein Stück je Zeile. Zeigt, was geschrieben wurde |
| `command.fault` | String | schreiben | Ein Fehler, der ab jetzt eingespeist wird, als `TEIL:ART` oder `TEIL:ART:SCHWERE` (Teile und Arten wie in `sim-cli faults`). Einen, den die Maschine nicht annehmen kann (ein Effekt aus, ein Wert fehlt, ein nicht modellierter Ausfall), zeigt `status.refused`, und nichts ändert sich. Derselbe Text noch einmal ist kein zweiter Fehler. Ein eingespeister Fehler ersetzt den eingespeisten desselben Teils und derselben Art, der vor ihm begann, ab seinem Beginn (Schwere 0 hebt ihn auf); die eigenen Fehler der Konfiguration bleiben. `:START_S` als viertes Wort legt den Beginn fest (s der Simulationsuhr). |
| `command.path_time_optimal` | Boolean | schreiben | `true` legt die Bahn so schnell aus, wie die Motoren erlauben (wie `--time-optimal`), `false` innerhalb der Achsgrenzen (Standard) |
| `command.run_path` | Boolean | schreiben | `true` legt `command.path` von dort aus, wo die Maschine steht, und fährt sie |
| `status.busy` | Boolean | lesen | Eine Bewegung, eine Bahn oder der Zyklus läuft („In Bewegung“), oder eine Bahn wird geplant |
| `status.planning`, `status.behind` | Boolean | lesen | Eine Bahn wird neben der Schleife geplant; die Schleife kommt mit der Echtzeit nicht mit ([was ein Client dann sieht](sps.md#wenn-die-schleife-zurückbleibt-oder-steht)) |
| `status.refused` | String | lesen | Schlüssel des zuletzt abgelehnten Befehls, oder leer |
| `status.cycle_s`, `status.cycle_period_s`, `status.jitter_max_s`, `status.jitter_rms_s`, `status.overruns`, `status.cycles`, `status.realtime_factor`, `status.steps`, `status.client_*`, `command.reset_pacing` | | lesen (Zurücksetzen: schreiben) | Der Echtzeittakt und die Lese- und Schreibabstände der Clients, wie [SPS-Inbetriebnahme](sps.md) sie beschreibt |

So verhalten sich die Befehle:

- Die Regelkreise der Antriebe bleiben im Simulator. Die SPS sendet Ziele oder Lagesollwerte, kein Drehmoment.
- Zahlen dürfen als Double, Float, SByte, Byte, Int16, UInt16, Int32, UInt32, Int64 oder UInt64 geschrieben werden (64-Bit-Ganzzahlen bis 2^53). Alles andere wird mit `BadTypeMismatch` beantwortet.
- Sollwerte mehrerer Achsen, die innerhalb derselben 10 ms geschrieben werden, gelten zusammen als ein Sollwert.
- Eine Achse, die nicht geschrieben wird, bleibt, wo sie ist. `command.target.<axis id>` zeigt die geplante Position, bis es geschrieben wird, und wieder, sobald die Fahrt befohlen ist, für die es geschrieben wurde. `command.setpoint.<axis id>` zeigt den Sollwert, dem die Steuerung folgt; das ist die geplante Position, solange kein Sollwert unterwegs ist. Nach einer Fahrt oder einem Zyklus schickt ein Schreiben auf eine Achse die anderen also nicht dorthin zurück, wo sie vorher standen.
- Eine Bahn wird erst geschrieben und dann gestartet: `command.path` (und `command.path_time_optimal`) zusammen mit `command.run_path` oder davor schreiben. Zusammen geschrieben, gelten `command.path` und `command.path_time_optimal` in beliebiger Reihenfolge im Schreibvorgang: gefahren wird die zuletzt geschriebene Bahn. Die Befehle eines Schreibvorgangs werden in der geschriebenen Reihenfolge ausgeführt, und die Bahn wird ausgelegt, wenn sie an der Reihe ist, von dort aus, wo die Maschine dann steht (etwa nach einem davor geschriebenen `command.enable`), genau wie `sim-cli run --path` sie auslegt, und in Echtzeit gefahren.
- `status.refused` enthält einen Schlüssel wie `error-busy`, `error-target-out-of-range`, `error-setpoint-too-far` oder `error-disabled`. Für eine Bahn: `opcua-error-path-line` (eine Zeile, die sich nicht lesen lässt), `error-path` (etwa ein Kreisbogen an einer Maschine mit einer Achse), `error-path-first-arc`, `error-path-range` (außerhalb des Hubs), `error-path-long` (mehr als zehn Millionen Posen), `error-path-torque`, `error-cycle-limits`, `error-path-tension`, `error-path-guide`, `error-path-rating`, `error-path-singular`, `error-path-collision` und `error-path-self-collision` (nur zeitoptimal), `error-busy`, `error-disabled`. Er bleibt stehen, bis ein Befehl derselben Art (Fahrt, Bahn, Sollwert, Zyklusstart, Halt, Sperren, Freigeben) angenommen wird. Angenommene Befehle anderer Art, etwa laufend übertragene Sollwerte, lassen ihn stehen.
- Ein laufend übertragener Sollwert wird abgelehnt, solange eine Bewegung oder der Zyklus läuft.
- Ein Sollwert, der vom letzten (oder, wenn keiner unterwegs ist, vom Standort der Achse) weiter entfernt liegt, als die Achse mit ihrer Höchstgeschwindigkeit in einem `profile.setpoint_interval_s` fährt (8 mm an der X-Achse des T-Portals), wird mit `error-setpoint-too-far` abgelehnt und nicht ausgeführt. Eine SPS, die weiter zurückliegt, holt mit einer Fahrt auf. Laufend übertragenen Sollwerten, einer je Intervall, folgt die Achse mit deren Geschwindigkeit, bis zur Höchstgeschwindigkeit; ein Sollwert, der zu früh kommt, trifft die Achse vor dem letzten an, und sie folgt ihm um so viel schneller.
- Kommt der Rechner mit der Echtzeit nicht mit, bleibt die Simulation zurück, statt Arbeit aufzustauen.

Grenzen bei dieser Aufgabe:

- **Nicht an einer realen SPS geprüft.** Der Client in den Tests ist mit derselben Bibliothek geschrieben wie der Server. Das Zusammenspiel mit Clients von Siemens, Beckhoff oder CODESYS, deren Datentypen, Sicherheitseinstellungen und Zyklus-Jitter sind ungeprüft.
- Der Server bindet sich an eine Adresse (127.0.0.1, wenn `--host` keine andere nennt) und bietet die Konfiguration an, mit der er gestartet wurde (`--config`, `--set`); während er läuft, lässt sie sich nicht ändern.
- Ein Benutzername (`--user`) oder Benutzerzertifikate (`--user-cert`), darüber hinaus keine Benutzerkonten; keine Methoden.
- Bahnen: `status.refused` nennt den Schlüssel, nicht die Zeile, die sich nicht lesen ließ. Posen zu Zeitpunkten laufen nur aus `--trajectory` beim Start; einen Knoten dafür gibt es nicht. Eine Bahn wird neben der laufenden Simulation ausgelegt (`status.planning`): Bis sie fährt, steht die Maschine und gilt als beschäftigt, bei einer langen zeitoptimalen Bahn bis zu Minuten.
- Der Server schreibt seine Schlüssel in einen Ordner `pki` im Arbeitsverzeichnis oder in den, den `--pki` nennt.

## Das Modell in Simulink / Modelica über FMI nutzen

```sh
cargo build --release -p sim-fmi                                   # die Binärdatei der FMU, target/release/sim_fmi.dll
sim-cli fmu t-gantry --config crates/machine-t-gantry/exct-30.toml --out exct30.fmu
```

`fmu` schreibt die Maschine mit ihrer Konfiguration (der Standardkonfiguration, oder `--config`, `--motor`, `--supply`, `--gearbox` und `--set` wie bei jedem Befehl) als FMU für FMI 2.0 Co-Simulation. Die FMU rechnet dieselbe Simulation wie `sim-cli run`: Antriebe, Regler, jeden eingeschalteten Effekt. Importiert wird sie in Simulink (FMU-Block), OpenModelica (`File > Import > FMU` oder `importFMU`), Dymola (`File > Import > FMU`) oder jedem anderen Werkzeug für FMI 2.0; ein Regler- oder SPS-Modell dort sendet die Lagesollwerte und liest die Signale zurück. FMI 2.0 ist die Vorgabe, weil jedes dieser Werkzeuge 2.0 Co-Simulation importiert; `--fmi 3` schreibt stattdessen eine FMU für FMI 3.0 Co-Simulation, mit denselben Variablen und den Binärdateien unter `binaries/<Architektur>-<System>` (zum Beispiel `binaries/x86_64-windows`). Der Knopf FMU… der App (Reiter Konfigurationsdatei) schreibt dieselbe FMU im Hintergrund, und die Verwaltungsschale damit. [FMI-Export](fmi.md) beschreibt beide Versionen, den FMU-Zustand, die Ableitungen, warum es kein Model Exchange gibt, wie die FMUs geprüft wurden und wie man sie importiert.

Was in der FMU steht:

| Datei | Inhalt |
| --- | --- |
| `modelDescription.xml` | Die Variablen unten, erzeugt aus der Signalliste und der Konfiguration der Maschine, mit Einheiten und Beschreibungen in der Sprache von `--lang` |
| `resources/config.toml` | Die Konfiguration wie auf der Kommandozeile angegeben, Katalogteile eingesetzt |
| `resources/model.txt` | Maschinenkennung und Sprache |
| `binaries/win64/sim_fmi.dll` | Der Simulator. Eine Binärdatei für jede Maschine; die Ressourcen sagen, welche sie rechnet |

Ohne weitere Angabe nimmt `fmu` die neben `sim-cli` gebaute Binärdatei (`target/release/sim_fmi.dll`, unter Linux `libsim_fmi.so`); fehlt sie, bricht es ab und sagt, wie sie gebaut wird. `--binary DATEI` nennt sie stattdessen und darf mehrfach stehen: Eine `.dll` kommt nach `binaries/win64`, eine `.so` nach `binaries/linux64`, eine `.dylib` nach `binaries/darwin64` (die Endung in beliebiger Schreibung: `SIM_FMI.DLL` wird als `sim_fmi.dll` abgelegt); zwei für dieselbe Plattform werden abgelehnt. Eine FMU für Windows und Linux entsteht, indem `sim-fmi` unter Linux gebaut (`cargo build --release -p sim-fmi`) und beide Dateien übergeben werden: `--binary sim_fmi.dll --binary libsim_fmi.so`. Eine Maschinendatei (`--machine-file`) kommt als `resources/machine.toml` in die FMU, und die FMU baut ihre Maschine daraus.

| Variable | Typ | Kausalität | Bedeutung |
| --- | --- | --- | --- |
| `time` | Real | independent | Simulierte Zeit, s, ab der Startzeit des Experiments. Nur in der Modellbeschreibung für FMI 3.0 vereinbart; FMI 2.0 lässt sie aus der Liste, wo sie implizit ist (Importer wie der von OpenModelica lehnen sie ohne Startwert ab, den FMI 2.0 ihr verbietet), und ihre Wertreferenz 0 antwortet trotzdem |
| jedes andere Signal der [Signaltabelle](#signale-aufzeichnen-antriebe-sperren) | Real | output | Z. B. `axis.x.position`, `motor.a.torque`, `belt.1.tension`, mit seiner Einheit |
| `command.setpoint.<Achskennung>` | Real | input | Lagesollwert, wie `command.setpoint.<Achskennung>` über OPC UA. Startwert: die Startpose |
| `command.enable` | Boolean | input | `false` schaltet die Antriebe ab (Bremsen fallen ein), `true` wieder ein. Startwert `true` |
| `command.cycle` | Boolean | input | Wechsel auf `true` startet den konfigurierten Zyklus, Wechsel auf `false` hält ihn am Ende seines Segments an |
| `command.target.<Achs-ID>`, `command.move` | Real, Boolean | input | `command.move` fährt beim Wechsel auf `true` zu den Zielen (Startwert: die Startpose) |
| `command.path`, `command.path_file`, `command.trajectory_file`, `command.run_path` | String, String, String, Boolean | input | `command.run_path` plant beim Wechsel auf `true` die Bahn (Text einer Bahndatei oder die genannte Datei) ab der Stelle, an der die Maschine steht, und fährt sie; ist `command.trajectory_file` gesetzt, fährt es stattdessen diese Datei von Posen zu Zeitpunkten (gelesen wie von `sim-cli run --trajectory`) |
| `command.stop_category` | String | input | Wie `command.enable` beim Wechsel auf `false` die Antriebe anhält: "0" (Startwert) nimmt das Moment sofort weg, "1" bremst an der Schnellhalterampe, "2" bremst und hält mit Moment (siehe [Not-Halt](#wie-weit-fährt-sie-nach-einem-not-halt)) |
| `command.fault` | String | input | Ein Fehler, der ab dem nächsten Kommunikationspunkt eingespeist wird, `TEIL:ART[:SCHWERE[:START_S]]` wie in `sim-cli faults`; ein neuer Text ist ein neuer Fehler. Einen, den die Maschine nicht annehmen kann, meldet das Log als Warnung, und nichts ändert sich (siehe [fmi.md](fmi.md)). Ein eingespeister Fehler ersetzt den eingespeisten desselben Teils und derselben Art, der vor ihm begann, ab seinem Beginn (Schwere 0 hebt ihn auf); die eigenen Fehler der Konfiguration bleiben. `START_S` ist der Beginn in s auf der Uhr des Importeurs (der von der Startzeit von `fmi2SetupExperiment` an zählt). |
| `command.mode.<Motor-ID>`, `command.torque.<Motor-ID>`, `command.velocity.<Motor-ID>` | String, Real, Real | input | Die Betriebsart des Antriebs, "position" (Startwert), "velocity" oder "torque", und sein Drehzahl- oder Momentensollwert vom eigenen Regler ([unten](#eigenen-regler-prüfen)) |
| `time_optimal` | Boolean | parameter | `true` legt Bahnen so schnell aus, wie die Motoren erlauben (wie `--time-optimal`), `false` (Startwert) innerhalb der Achsgrenzwerte |
| `machine` | String | parameter | Die Maschinenkennung |
| `config_file` | String | parameter | Eine Konfigurationsdatei statt der in der FMU; leer (der Startwert) für die in der FMU |
| `effects.<Name>` | Boolean | parameter | Jeder Effektschalter, Startwert wie in der Konfiguration; ein hier gesetzter Wert gilt vor dem der Konfigurationsdatei |

Die Namen sind die Signalkennungen wie in den CSV-Spalten (Namenskonvention „flat“). Die Wertreferenz einer Variablen ist ihr Platz in der Liste, `time` als 0 gezählt (`command.stop_category` und `command.fault` stehen zuletzt, nach den Effekten, damit die übrigen ihre behalten).

Wie ein Schritt abläuft:

- Die FMU rechnet selbst im Grundschritt `sim.dt_s` (62,5 µs in den mitgelieferten Konfigurationen) mit ihrem eigenen Integrator. Ein Kommunikationsschritt, der kein ganzzahliges Vielfaches davon ist, wird abgelehnt (`fmi2Error`, mit Meldung), ebenso ein Schritt ab einer anderen Zeit als der, bei der die Simulation steht, eine Zeit oder Schrittweite, die keine endliche Zahl ist, und ein Schritt von mehr als 4294967295 Grundschritten (etwa 3 Tage simulierter Zeit bei 62,5 µs). `fmi2SetupExperiment` lehnt eine Startzeit ab, die keine endliche Zahl ist, ebenso eine Stoppzeit oder Toleranz, die als definiert übergeben wird. Interpoliert wird nichts. Ausgänge werden ab dem Initialisierungsmodus gelesen, wie FMI 2.0 es vorsieht; `fmi2GetReal` davor wird abgelehnt.
- Zu Beginn jedes Kommunikationsschritts geht ein geänderter Sollwerteingang als ein Sollwert an den Regler, der über `profile.setpoint_interval_s` (10 ms) dorthin interpoliert, genau wie beim Sollwert einer SPS über OPC UA. Der Kommunikationsschritt sollte deshalb dieses Intervall sein: Es ist die Schrittweite des Standardexperiments der Modellbeschreibung. Bei kürzeren Schritten beginnt jeder neue Sollwert eine neue Interpolation von dort, wo die letzte angekommen war; das folgt dem Strom mit etwas Verzug. Mit `profile.setpoint_interval_s` gleich dem Kommunikationsschritt in der Konfiguration stimmen beide überein.
- Einen Sollwert, den der Regler ablehnt (zu weit für ein Intervall, `error-setpoint-too-far`; außerhalb des Hubs), meldet die FMU als Warnung, der Schritt läuft ohne ihn, und `fmi2DoStep` gibt `fmi2Warning` zurück. Eine Achse, deren Eingang nicht gesetzt wird, bleibt, wo der Regler sie hat.
- Parameter lassen sich bis zum Ende der Initialisierung setzen. Eine Konfigurationsdatei, die die Liste der Signale oder ihre Einheiten ändert, wird am Ende der Initialisierung mit dem ersten abweichenden Signal abgelehnt: Für diese Konfiguration eine neue FMU exportieren.
- Ihre Signale sind Bit für Bit die von `sim-cli run` mit denselben Sollwerten zu denselben Zeiten (geprüft).
- Nach einer Abschaltung wegen Überspannung im Zwischenkreis mit einem Bremswiderstand, der für die Bremsenergie zu klein ist, löst ein sofort wieder auf `true` gesetztes `command.enable` erneut aus, und wieder, bis die nach der Abschaltung austrudelnde Achse steht: Ihre Bewegungsenergie fließt in den Zwischenkreis, sobald die Antriebe sie bremsen. Beobachtet wurden 7 bis 57 erneute Abschaltungen über 6 bis 60 ms, bevor der Zwischenkreis auf Netzniveau zur Ruhe kommt und die Antriebe eingeschaltet bleiben. Das ist die Physik eines zu kleinen Widerstands, kein Fehler der FMU; warten, bis die Achse steht, oder den Widerstand auslegen (`sim-cli verdicts`).

Grenzen bei dieser Aufgabe:

- Geprüft mit fmpy und OMSimulator (Prüfung gegen das FMI-Schema, Simulation verglichen mit `sim-cli run`; die Befehle stehen in [FMI-Export](fmi.md#prüfung)). In OpenModelica 1.27.1 mit OMSimulator gerechnet (FMI 2.0; sein Modelica-Import nimmt nur Model Exchange); der Import in Simulink oder Dymola ist ungeprüft.
- Nur Co-Simulation, kein Model Exchange ([warum](fmi.md#warum-es-kein-model-exchange-gibt)). Ein FMU-Zustand hält eine Momentaufnahme der Simulation und ist sofort gesetzt; ein serialisierter wiederholt jeden Schritt seit der Initialisierung, sein Setzen dauert also so lange, wie bis zu ihm zu simulieren ([FMU-Zustand](fmi.md#fmu-zustand)). Die Richtungsableitungen sind null, weil kein Ausgang direkt von einem Eingang abhängt. Keine asynchronen Schritte.
- Eingänge sind Lagesollwerte und die Auslöser für Zyklus, Fahrt und Bahn ([FMI-Export](fmi.md#zyklus-fahrten-und-bahnen)); ein einmal gesetzter Sollwerteingang übernimmt die Achsen von Zyklus, Fahrt oder Bahn. Moment- und Drehzahlsollwerte je Motor gehen über Momenten- und Drehzahlregelung hinein ([Eigenen Regler prüfen](#eigenen-regler-prüfen)); der Stromregler bleibt in der FMU.
- Meldungen und Beschreibungen in einer Sprache, der von `--lang` beim Schreiben der FMU.
- Eine 64-Bit-Binärdatei für Windows, solange keine für Linux wie oben hinzukommt; keine 32-Bit-Binärdateien.

## Eigenen Regler prüfen

Der eingebaute Antrieb schließt Lage-, Drehzahl- und Stromregelkreis selbst. Um ein eigenes Regelgesetz an der
simulierten Mechanik zu prüfen, einen Antrieb in Momentenregelung (das eigene Moment ersetzt den Ausgang seines
Drehzahlreglers) oder Drehzahlregelung (die eigene Drehzahl ersetzt den Ausgang seines Lagereglers) setzen, wie ein
echter Servoantrieb sie bietet; Momentengrenze, Stromregler, Wicklung und Zwischenkreis bleiben drin, Strom-, Spannungs-
und thermische Grenzen sind also wahr.

- In Python: `sim = ks.Sim(cfg)`, dann je Takt des eigenen Reglers `out = sim.step(torque=[...], time=0.001)` mit den
  Signalen am Ende des Schritts in `out`; `sim.analyze()` und `sim.verdicts()` beurteilen den Lauf wie den des
  eingebauten Antriebs ([Python-Modul](python.md#eigenen-regler-prüfen); das Beispiel
  `crates/sim-py/examples/own_controller.py` rechnet einen PD gegen die eingebaute Kaskade).
- In Simulink oder Modelica: die Eingänge `command.mode.<Motor-ID>` ("torque" oder "velocity") und
  `command.torque.<Motor-ID>` / `command.velocity.<Motor-ID>` der FMU ([FMI-Export](fmi.md#eigener-regler-momenten--und-drehzahlregelung)).

Ein Wechsel der Betriebsart lässt das Moment nicht springen, wo die Regler des Antriebs übernehmen; solange ein Antrieb
nicht in Lageregelung ist, werden Zyklus, Fahrten, Bahnen und Sollwerte abgelehnt.

## Die App bedienen

```sh
cargo run --release -p sim-app
```

`sim-app --machine-file DATEI` startet mit einer Maschine aus einer Datei ([Maschinendateien](maschinendateien.md)), `sim-app --catalog VERZEICHNIS` liest den Katalog aus einem Verzeichnis statt des eingebauten. `sim-app --set pfad=wert` (mehrfach möglich) startet mit einem beliebigen Wert der Konfiguration geändert, über seinen Pfad mit Punkten und mit dem Wert in TOML-Schreibweise, wie `sim-cli --set` ihn nimmt: `cargo run --release -p sim-app -- --set mass.payload_kg=3.0`. Es gilt nach `--machine-file`; ein Schlüssel, den die Konfiguration nicht hat, ein Wert anderen Typs oder einer, den die Maschine ablehnt (außerhalb seines Bereichs), beendet den Start mit der Meldung der Befehlszeile. „Speichern“ schreibt den Wert dann an seine Stelle und behält Reihenfolge und Kommentare der Datei.

Die App merkt sich Sprache, Farbschema, Qualität, Bewegungsunschärfe, Glättung, Raytracing und Teilefarben der 3D-Ansicht, den Klang und seine Lautstärke, ob alle ihre Bedienelemente gezeigt werden, was um die Maschine steht, Ihren CAD-Ordner, die Schalter rpm und mm, die Geschwindigkeit und die zuletzt geöffnete (oder gespeicherte; auch eine JSON-Maschinendatei, über die „Speichern“ weiterhin nie TOML schreibt) Konfigurations- oder Maschinendatei mit ihrer Maschine, in `settings.toml` im Ordner `KinematicsSimulation` des Konfigurationsordners des Benutzers (`%APPDATA%` unter Windows, `$XDG_CONFIG_HOME` oder `~/.config` unter Linux, `~/Library/Application Support` unter macOS); `SIM_APP_SETTINGS=DATEI` nennt eine andere Datei. Umgebung und Kommandozeile gehen vor dem Gespeicherten: `SIM_APP_LANG`, `--machine-file`, `--set`. Ohne beides ist die Sprache die des Systems (`LC_ALL`, `LC_MESSAGES` oder `LANG` unter Linux und macOS; unter Windows Englisch). Eine Einstellungsdatei, die nicht lesbar oder von einer anderen Version ist, wird mit einer Meldung übergangen und bleibt, wie sie ist: In ihr wird nichts gespeichert, bis sie korrigiert oder gelöscht ist (gelöscht, beginnt der nächste Start neu und speichert eine neue); eine gespeicherte Konfigurationsdatei, die es nicht mehr gibt, ergibt eine Meldung und die Standardmaschine. Ein Lauf mit `SIM_APP_SCREENSHOT` liest und schreibt die Datei nicht, außer `SIM_APP_SETTINGS` ist gesetzt.

Das Fenster hat oben eine Leiste (Maschine, Sprache, Ablauf, Einheiten, Farbschema und die knappsten Prüfungen), in der Mitte die 3D-Ansicht, links die Einrichtung (Bewegung, Effekte, Parameter, Konfigurationsdatei), rechts die Werkzeuge (Analyse, Effekt-Ansichten, Suche, Bahn, Aufzeichnung, Frequenzgang, Reglereinstellung, Läufe, Moment & Fehler, Regelkreis) und unten die Oszilloskope. Die Tabellen unten gehen die Bedienelemente nach ihrer Wirkung durch; in welchem Feld eines steht, folgt aus dieser Aufteilung.

**3D-Ansicht.** Jedes Teil wird in seiner wahren Größe als das gezeichnet, was seine id in der Szene sagt: Motoren mit Rippen, Flansch, Geberkappe und Stecker, Planetengetriebe, Zahnscheiben mit Bordscheiben, Zahnstangen und Ritzel mit Evolventenzähnen in der Teilung der Konfiguration, Roboterarme als lackierte Gussteile mit Deckeln und rundem Werkzeugflansch, Aluminiumprofile mit T-Nuten und Endkappen, Führungsschienen, verschraubte Platten, Stäbe mit Kugelgelenken, geschlagene Seile, Motorkabel und Luftschläuche als eine glatte Linie mit Verschraubungen, Steckern und Anschlüssen, Energieketten Glied für Glied mit dem, was sie führen. Was eine Maschine handhabt, sieht aus wie das, was es in seiner Größe gibt: ein bearbeiteter Metallblock, ein flacher Beutel, ab 0,1 m auf jeder Seite ein zugeklebter Karton, ab 0,9 m eine Holzkiste, immer mit einem grünen Band, und ein gezeichneter Greifer hält es. Was an einem Gestell stillsteht, ist verbunden, wie man es bauen würde: Stahl geschweißt, mit Knotenblechen und am Boden auf Fußplatten mit Ankern, Profile mit verschraubten Winkeln. Ihre Werkstoffe (eloxiertes Aluminium, bearbeiteter und geschliffener Stahl, lackierter Guss, Gummi) spiegeln wie gemessene Metalle; das Studio, das sich in ihnen spiegelt, erzeugt die App selbst. Diese Einzelheiten sind gezeichnet, nicht konstruiert: Keine Naht, keine Schraube und kein Blech ist berechnet. An der Simulation ändert das nichts. Auch die Klemmenkästen, in denen die Kabel enden, die Regale eines Regalbediengeräts mit ihren Behältern und das Aggregat einer hydraulischen Achse sind nur für das Bild gezeichnet; Tank, Motor, Pumpe und Speicher des Aggregats sind so groß, wie Volumenstrom, Druck und Gasvolumen der Konfiguration es verlangen. Von so weit weg, dass er schmaler als anderthalb Bildpunkte wäre, wird ein Stab, ein Seil oder ein Kabel so breit gezeichnet und dafür entsprechend blasser, so dass er weder zerfällt noch flimmert. Riemenscheiben, Motorwellen und Umlenkrollen drehen sich. Der Riemen ist ein gezahntes Band, das mit seinen Zähnen um sie läuft, in der Teilung, die die Konfiguration nennt (`belt.tooth_pitch_m`; 5 mm, wo sie keine nennt), und die Scheiben haben ebenso viele; nahe der Kamera ist jeder Zahn ein Körper, so hoch, wie es die Teilung verlangt; die grauen Marken darauf, 40 mm auseinander, zeigen seinen Lauf von weitem. Riementrume färben sich oberhalb der Vorspannung rot und unterhalb blau. Beschriftungen zeigen die Drehzahl jedes Motors in 1/min und die Position jeder Achse. Wo sich Beschriftungen drängen, behält die eines Motors zuerst ihren Platz, dann die übrigen Werte der Maschine, dann Kräfte und Verfahrgrenzen. Eine Beschriftung steht neben der Maschine, wo Platz ist, nie über einer anderen, höchstens 165 Pixel von ihrem Punkt (eine dünne Linie verbindet sie), und bleibt dort, während die Maschine fährt. Höchstens acht werden ausgeschrieben, die zugeschalteten Kräfte und Verfahrgrenzen nicht mitgezählt: sind es mehr, nur die der Motoren, und die übrigen sind, wie eine ohne Platz, kleine dunkle Punkte an ihrem Ort, die die Beschriftung zeigen, solange der Zeiger darauf steht. Eine Maschine, deren feste Teile in der Luft hängen (die Grundplatte eines Deltas), steht auf einem schlichten grauen Gestell, eine knapp über dem Boden auf Füßen; eine Achse, die nur aus einem Balken besteht, wird 0,35 m hoch aufgebaut: Sie werden gezeichnet wie der Boden, gehören weder zur Maschine noch zu ihrem Modell und lassen sich nicht anklicken. Ziehen mit der linken Maustaste dreht die Ansicht, mit der rechten oder mittleren verschiebt sie, das Mausrad zoomt; die Kamera gleitet dorthin, wohin man sie schickt, und schießt nicht darüber hinaus. Sie dreht sich um den Punkt der Maschine, an dem man zieht, und zoomt auf das, was unter dem Zeiger ist. Auf einem Touchscreen dreht ein Finger, zwei verschieben und zoomen; auch das Zusammenziehen auf einem Trackpad zoomt. Ein Gamepad dreht mit dem linken Stick, verschiebt mit dem rechten und zoomt mit den Triggern; eine 3D-Maus (SpaceMouse; unter Windows) bewegt die Kamera in alle Richtungen zugleich, solange das Fenster die Tastatur hat. „Eigene Ansichten“ merkt sich den Ort der Kamera unter einem Namen, je Maschine, mit den Einstellungen: V merkt eine, 1 bis 9 zeigen sie. Ein Doppelklick auf ein Teil bringt die Kamera zu ihm, einer ins Leere zeigt wieder die ganze Maschine. „Drehteller“ dreht die Kamera zum Vorführen langsam um die Maschine. Ein Ziehen, das auf einem Bedienfeld beginnt, lässt die Kamera in Ruhe, und solange Sie die Kamera nicht bewegt haben, nimmt sie die Maschine neu ins Bild, wenn sich Fenster, Bedienfeld oder Maschine ändern, mit allem, was deren Achsen erreichen. Ist eine Bahn geplant (der Teil „Bahn“ im rechten Bedienfeld), zeichnet die Ansicht die geplante Bahn als breite gelbe Linie dort, wo das Werkzeug fahren wird, und darüber als schmalere hellblaue Linie die Bahn, die die Werkzeugspitze wirklich fährt, sobald die Maschine sie abfährt. Die Bedienelemente der Ansicht färben diese gefahrene Bahn nach der Geschwindigkeit des Werkzeugs oder nach seinem Bahnfehler: seinem Abstand von der Bahn, die der Plan gezeichnet hat (die Sollwerte, denen die Antriebe folgen), derselbe Abstand, dessen Spitze die Analyse der Bahn als Bahnfehler angibt. Bis zum 14. November wurde er vom neuesten Sollwert des Plans gemessen, der sich einmal je Profilzyklus (1 ms) bewegt, während das Werkzeug weiterfährt, und las bis zu Geschwindigkeit mal Zyklus zu hoch (1,09 mm, wo die Analyse 0,76 mm angab, auf einem Quadrat des T-Portals). „Feste Skala“ setzt das obere Ende der Skala von Hand, damit zwei Läufe gleich zu lesen sind; beim Bahnfehler zeichnet „Toleranz“ weiter abliegende Punkte rot. Die Zeitleiste unter der Ansicht fährt durch die aufgezeichneten Szenen: Die gefahrene Bahn endet zur gezeigten Zeit, und der Vergleichslauf (der Geist) wird zur selben Zeit gezeigt. „Kräfte“ zeichnet die Kraftpfeile der Maschine in Rot und um die Achse jedes drehenden Motors sein Moment zur gezeigten Zeit in Violett, mit den Werten. „Plan“ zeichnet auch eine blasse Linie dort, wo der Plan das Werkzeug vorher hatte. Fährt die Maschine ihren Zyklus und keine Bahn, zeigt eine Linie den Weg des Werkzeugs über das Zeitfenster der Verläufe, am Ende verblassend und auf Wunsch nach der Geschwindigkeit gefärbt (nach dem Bahnfehler nur auf einer Bahn). Ein Teil, das ein Hindernis berührt, wird rot, und ein Teil, auf das ein Fehler der Konfiguration wirkt, färbt sich ab dessen Beginn rötlich, mit dem Fehler daneben (Fehler an etwas, das die Ansicht nicht zeigt, etwa der Versorgung, werden nicht markiert). Vier Schalter unter den Bedienelementen der Ansicht helfen beim Lesen: „Achsen“ zeichnet x (rot), y (grün) und z (blau) der Maschine, wie die Kamera sie sieht, in die linke untere Ecke; „Raster“ zeichnet ein Raster auf den Boden in Zellen von 1, 2 oder 5 mal einer Zehnerpotenz, deren Größe in mm daneben steht; „Verfahrweg“ zeichnet für jede Achse, die das Werkzeug in der Ansicht bewegt, die Linie von ihrer unteren bis zu ihrer oberen Grenze (die anderen Achsen dort, wo die Maschine gestartet ist), mit den Grenzen an ihren Enden; „Parallel“ zeichnet ohne Perspektive, so dass die Knöpfe Vorne, Seite und Oben maßgetreue Ansichten geben. Alle vier sind zuerst aus. „Qualität“ bestimmt, wie viel die Ansicht der Grafikkarte abverlangt: Niedrig zeichnet eine einfache Schattenkarte, für einen Laptop; Mittel, die Voreinstellung, kommt mit weichen Schatten, die weiter weg von dem, was sie wirft, breiter werden (wie unter einer Softbox), Abdunklung in Ecken und wo Teile sich berühren, einem Schimmer auf Glanzlichtern, und zeichnet durchscheinende Körper, die sich überdecken, in der richtigen Reihenfolge; Hoch hat glattere Schatten, die Maschine als Spiegelbild im Boden und glattere Kanten (2,25-fache Zahl der Bildpunkte). Auf einer RTX 5080 braucht die Grafikkarte dafür bei 2560 x 1440 etwa 0,5, 1,2 und 2,7 ms je Bild. Die Wahl bleibt mit den Einstellungen erhalten. Ein Rechner ohne eigene Grafikkarte (der mit dem Prozessor oder dessen eingebauter Grafik zeichnet) beginnt mit Niedrig, bis Sie etwas anderes wählen. Solange die Simulation pausiert und nichts berührt wird, zeichnet sich das Fenster nur etwa viermal je Sekunde neu (und sofort bei jeder Eingabe), so dass es kaum Prozessor- oder Grafikzeit braucht; es zeichnet jedes Bild, solange die Simulation läuft, die Zeitleiste abspielt, die Kamera gleitet oder sich dreht, die Ansicht aufgenommen wird oder ein Hintergrundauftrag läuft. Die Motorleitungen eines Portals aus einer Maschinendatei laufen in Energieketten neben Balken und Brücke, die feststehender Motoren am Balken entlang zu einem Kasten. Das Regal zwischen der Kamera und einem Regalbediengerät wird weggelassen, sodass das Gerät von beiden Seiten zu sehen ist.

**Was sich bewegt, und wie.** Jedes Teil steht und dreht sich so, wie es die Kinematik der Maschine verlangt: Motoren und Getriebe schwenken mit dem Arm, auf dem sie sitzen, Spindeln, Rollen, Trommeln und Riemenscheiben drehen sich mit ihrer Achse, und die Zähne des Riemens stehen in den Lücken der Scheiben. Die Ansicht zeichnet ein Bild zwischen den zwei Szenen der Simulation, die vor und nach ihrem Zeitpunkt liegen (die Simulation liefert alle 5 ms Laufzeit eine, in Zeitlupe genauso viele je Sekunde), eine Vierzigstelsekunde hinter der neuesten. So sieht eine Bewegung bei jeder Bildrate gleichmäßig aus. Die Zeitleiste und ihre Zeitlupe mischen die aufgezeichneten Szenen genauso: bis zu 1000 über das Zeitfenster der Oszilloskope, weniger bei einer Maschine mit sehr vielen Teilen (höchstens etwa 100 MB). Eine Marke auf einer Welle, die sich von einem Bild zum nächsten um mehr als eine Achtelumdrehung dreht, verblasst und ist bei einer Viertelumdrehung verschwunden: Sonst schiene sie zu stehen oder rückwärts zu laufen, wie ein Rad im Film.

**Schnelle Bewegung.** Zwei Schalter unter den Bedienelementen der Ansicht, mit den Einstellungen gemerkt, nur für die laufende Ansicht (ein Video hat seinen eigenen Verschluss). „Bewegungsunschärfe“, zuerst aus, verwischt, was sich bewegt, wie eine Kamera, deren Verschluss die Hälfte jedes Bildes offen ist. Die Zähne einer Zahnscheibe oder eines Riemens und das Gewinde einer Spindel, die von einem Bild zum nächsten um mehr als ihre halbe Teilung weiterlaufen, werden dann als ihr Mittel über eine Umdrehung gezeichnet: ein glatter Körper mit einem Schleier darum, so dicht, wie die Zähne den Ring füllen, ein Riemen als glattes Band. In ihrem augenblicklichen Winkel gezeichnet schienen sie zu stehen oder rückwärts zu laufen. „Über die Zeit glätten“, zuerst aus, glättet die Kanten über die letzten Bilder und nicht in einem: Dünne Stangen und Linien flimmern weniger, und bei hoher Qualität zeichnet die Grafikkarte weniger als die Hälfte der Pixel. Ein leichtes Schärfen danach nimmt zurück, was das Mitteln weich macht. Dünne Seile und Kabel, die sich bewegen, werden dadurch blasser; darum ist es zuerst aus. Es braucht Perspektive und mittlere oder hohe Qualität.

**Raytracing, während die Maschine läuft.** „Raytracing“ berechnet das Licht der Ansicht, indem die Grafikkarte Strahlen verfolgt: weiche Schatten einer breiten Lampe, Licht, das ein Teil auf das andere wirft, Teile und Boden, die sich ineinander spiegeln. Es braucht eine Karte und einen Treiber mit „Ray Queries“ (bei NVIDIA: RTX); sonst ist der Schalter grau, und sein Tooltip sagt, warum. Es baut auf `bevy_solari` von Bevy auf, das seine Autoren experimentell nennen. Wenige Lichtwege je Pixel sind körnig, daher mittelt die App sie über höchstens die letzten 20 Bilder und über benachbarte Pixel derselben Fläche: Ein schneller Schatten oder eine schnelle Spiegelung zieht etwas nach, und ein feines Muster in einer Spiegelung geht verloren. Durchsichtige Körper, die Farben der Riemen, Linien und Zeichen werden ohne dieses Licht gezeichnet oder nicht richtig gespiegelt. Die parallele Ansicht und ein Schnitt werden ohne es gezeichnet. Der Boden ist etwas heller als sonst, da er unter flachem Winkel mehr spiegelt. Für ein Standbild braucht *Bild mit Raytracing* im Export keine Grafikkarte und ist genauer.

**Spannung und Wärme in den Teilen.** „Teile zeigen“ färbt jedes Teil nach dem, was in ihm vorgeht, von Blau (nichts) bis Rot (das obere Ende der Skala in der Legende der Ansicht; es wächst in runden Schritten und bleibt dann). Die Farben zeigen, was das Modell berechnet, und nicht mehr; ein Teil, von dem es nichts weiß, ist grau. Was jede Anzeige braucht:

| Gezeigt | Wo | Braucht |
|---|---|---|
| Spannung: Biegung über Länge und Höhe des Balkens | X-Balken des T-Portals | `effects.beam_sag` oder seine Eigenform, und `beam.section_modulus_m3` |
| Spannung: Zug und Biegung um beide Achsen | Stäbe eines Gestells | `[[stand.member]]`; ihre Verdrehung fehlt, wie im Nachweis des Gestells |
| Spannung: Zug oder Druck, im ganzen Stab gleich | Stäbe, Beine, Pleuel und Laschen von Deltas, Hexapoden, Tripod, Parallel-SCARA, Schubkurbel und Kniehebelpressen; Seile der Seilroboter und des Brückenkrans | der `[[section]]` des Teils, mit dem diese Maschinen ausgeliefert werden; ein Paar paralleler Stäbe teilt sich die Kraft gleich |
| Spannung: Zug, Biegung und Verdrehung | Glieder eines Arms | die Rohre aus `[link_bending]`, nicht der Effekt: aus den Kräften und Momenten, die die Körper dahinter halten und bewegen. Mit `effects.link_bending` stattdessen die Biegung aus dem Schwingen der Glieder, ohne den Zug. Entlang eines Glieds verläuft das Moment als Gerade. Nicht für einen Arm mit Parallelogrammstangen |
| Spannung: Biegung über Höhe und Tiefe | Mast des Regalbediengeräts | `effects.mast_flex` (ausgeliefert an) |
| Temperatur: Wicklung, Nutisolation, Ständer und Gehäuse in einem aufgeschnitten gezeichneten Motor | jeder Motor | `effects.motor_thermal_nodes`; der Flansch hat die Temperatur des Gehäuses, das Modell hat keine eigene für ihn |
| Eine Temperatur für das ganze Teil | Motoren ohne diese Knoten, erwärmte Getriebe und Führungen | `effects.winding_heating`, `effects.part_heating` |
| Eingeschwungene Temperatur („Wärme, eingeschwungen“) | Motoren; Getriebe und Führungen mit `effects.part_heating` | eine Analyse des Zyklus: was sich nach Stunden einstellt, sofort und ohne sich mit dem Lauf zu ändern |

Die Spannung ist die Vergleichsspannung (von Mises) des Querschnitts als Balken. Die Spitzen an Gelenken, Schrauben und Kerben sind nicht darin. Biegung lässt die Mitte eines Balkens spannungsfrei, daher bleibt sie zwischen zwei farbigen Rändern blau.

**Ton.** „Klang der Maschine“ in den Einstellungen macht hörbar, was sich dreht und schaltet; es ist zuerst aus, hat seine Lautstärke daneben und schweigt, solange die Simulation pausiert. Die Frequenzen sind berechnet: Momentenwelligkeit und Rasten des Motors aus ihren Ordnungen, die Pulsfrequenz des Umrichters mit ihren Seitenlinien im Abstand der elektrischen Frequenz und ihrem Doppelten, der Zahneingriff des Getriebes, die Zähne des Riemens auf der Zahnscheibe, die Kugeln in der Mutter einer Spindel und das Rauschen der Motorlager um die Frequenz, mit der die Kugeln den Außenring überrollen; eine Haltebremse und ein Ventil sind zu hören, wenn sie schalten. In Zeitlupe liegen sie um ebenso viel tiefer. Wie laut jeder Anteil ist, folgt nach einer Schätzung dem Strom und der Drehzahl (`crates/sim-app/sound.toml`): Der Ton sagt nichts über den Schalldruckpegel der Maschine.

**Kraftpfeile.** „Kräfte“ zeigt an jeder Maschine, was ihr Modell berechnet, dort, wo die Kraft wirkt, und in ihrer Richtung: den Zug von Riemen, Seilen und Bahnen, die Kräfte in Stäben, Beinen und Gelenken, den Schub einer Spindel, einer Zahnstange oder eines Linearmotors, die Last der Führungen, den Kontakt einer Kurve, einer Presse oder eines Werkzeugs und das, was die Nutzlast hält. Ein Pfeil wird mit der Größenordnung der Kraft länger (0,03 m bei 10 N, 0,2 m bei 1000 N). Der violette Pfeil um die Welle eines Motors zeigt, in welche Richtung das Moment den Läufer beschleunigt. Ein Drehtisch hat keine Kraft zu zeigen, nur das Moment seines Motors.

**Verformungen.** Der Faktor, um den Verformungen größer gezeichnet werden, gilt für alles, was sich im Modell der Maschine biegt, dehnt, verdreht oder durchhängt, und ebenso für die Marke des Werkzeugs, seinen Weg und die Pfeile.

**Was nur gezeichnet ist.** Motorkabel, Schläuche, Energieketten, Kupplungen, Lagerböcke, Halter und Endanschläge zeigen, wie eine echte Maschine aussieht; das Modell kennt sie nicht. Sie sind im CAD-Export enthalten, aber keine Prüfung von Hindernissen, Abständen oder Eigenkollision zählt sie mit. Wo die Konfiguration keine Maße nennt, richten sie sich nach den Teilen daneben.

**Um die Maschine herum.** Vier Schalter unter den Bedienelementen der Ansicht (unter „Mehr“) stellen die Maschine dorthin, wo sie stehen wird; alle sind zuerst aus, und die App merkt sie sich. Keiner gehört zum Modell: Nichts stößt mit ihnen zusammen, und sie werden weder angeklickt noch gemessen noch exportiert. Sie stehen außerhalb von allem, was die Achsen erreichen.

- **Halle**: eine Fabrikhalle mit Wänden, Fenstern, Stahlstützen, einem Tor, einem Dach mit Leuchten und einer gelben Linie am Boden. Die Wände zwischen Kamera und Maschine werden weggelassen.
- **Schaltschrank**: 800 mm breit, 500 mm tief, 2,1 m hoch, hinter der Maschine. Er ist nicht nach den Antrieben bemessen; deren Stückliste steht im Reiter Inbetriebnahme.
- **Schutzzaun**: 2 m hoch, um alles, was die Maschine erreicht, im Sicherheitsabstand, den die Studie „Sicherheitsabstand“ für die im Reiter Inbetriebnahme eingestellte Schutzeinrichtung berechnet. Beim Einschalten startet die Studie; der Abstand steht neben dem Schalter. Solange es keinen gibt oder nachdem sich die Konfiguration geändert hat, wird kein Zaun gezeichnet. Ein Sicherheitsnachweis ist er nicht.
- **Person**: 1,75 m groß, neben der Maschine, als Größenvergleich.

**In die Maschine hineinsehen.** Diese Werkzeuge stehen bei den Bedienelementen der Ansicht, auf einer Taste und in der Befehlspalette; keines ändert die Simulation.

- **Schnitt** (X) schneidet die Maschine auf: Was auf einer Seite einer Ebene quer zu x, y oder z liegt, wird nicht gezeichnet, und die Schnittflächen sind geschlossen und schraffiert. Ein Schieber bewegt die Ebene; „Andere Seite“ nimmt die andere Hälfte weg. Auch Schatten und Exporte sind geschnitten.
- **Messen** (M) liest zwischen zwei angeklickten Stellen den Abstand, seinen Anteil entlang x, y und z und den Winkel zwischen den Flächen oder Achsen dort ab (ein Klick nahe einer Ecke nimmt die Ecke, auf der Rundung eines Zylinders zählt seine Achse) oder mit „Teile“ den kleinsten Abstand zwischen den gezeichneten Oberflächen zweier Teile. Der Wert geht mit den Teilen mit, während die Maschine fährt. Der Abstand zu Hindernissen in der Rechnung benutzt die einfacheren Quader der Kollisionsprüfung und kann etwas kleiner sein. Esc legt das Werkzeug weg.
- **Ausblenden und allein zeigen.** Ein Teil anklicken, dann blendet H es aus, I zeigt es allein, Umschalt+H zeigt wieder alles. Ein ausgeblendetes Teil wird simuliert und geprüft wie zuvor.
- **Werkzeug folgen** (F): Die Kamera kommt bis auf 2,5 m an das Werkzeug heran und geht mit ihm mit, so ist auch der Haken eines Hallenkrans gut zu sehen; drehen, zoomen und verschieben geht weiterhin.
- **Reichweite** zeigt alle Orte, an die die Maschine ihr Werkzeug bringen kann, als durchscheinenden Körper: innerhalb der Verfahrwege, des Arbeitsbereichs und der Anschläge ihrer Gelenke, gefärbt wie die Karte des Arbeitsraums. Die Oberfläche stimmt etwa auf den Abstand, der daneben steht. Gerechnet wird im Hintergrund.
- **Legenden** neben der Ansicht sagen, was die Farben für Temperatur, Riemenkraft, Last und Reichweite bedeuten.

**Bilder und Videos.** „Bild oder Video“ (Strg+E) erzeugt sie im Hintergrund, bis 8192 Pixel je Seite; die App bleibt bedienbar, ein Balken zeigt den Fortschritt, und Abbrechen beendet es und behält nichts.

- Ein *Bild* ist das, was die Ansicht gerade zeigt, als Mittel aus 64 Bildern mit glatten Kanten und weichen Schatten. Es dauert Sekunden. „Durchsichtiger Hintergrund“ lässt Boden und Raum weg. „Tiefenschärfe“ hält scharf, worum sich die Kamera dreht (ein Doppelklick auf ein Teil setzt es), und macht weicher, was davor und dahinter liegt; auch beim Bild mit Raytracing, und nur mit Perspektive.
- Ein *Bild mit Raytracing* verfolgt das Licht Weg für Weg auf dem Prozessor, mit denselben Teilen, Materialien, Lampen und demselben Schnitt: echte Abdunklung, Schatten und Spiegelungen zwischen den Teilen, und ohne Grafikkarte. Es zeigt die Maschine ohne Beschriftungen. Viermal so viele Wege halbieren das Korn; 1920 x 1080 mit 128 Wegen dauert auf acht schnellen Kernen etwa 20 bis 40 s. Einige Prozessoren bleiben für die App frei.
- Ein *Video* simuliert die Bewegung für jedes Bild neu und wird nicht vom Bildschirm aufgenommen; es läuft deshalb auf jedem Rechner gleichmäßig. Schnelle Teile verwischen wie in einer Kamera: Jedes Bild ist das Mittel mehrerer Augenblicke, während der Verschluss offen ist. MP4- und WebM-Dateien brauchen das Programm ffmpeg, das nicht zur App gehört; nummerierte PNG-Dateien nicht. Mit 3840 x 2160 und 16 Augenblicken dauert ein Bild auf einer schnellen Grafikkarte 2 bis 3 s, 10 s mit 60 Bildern je Sekunde also etwa eine halbe Stunde; 1280 x 720 geht etwa achtmal so schnell.

„Aufnahme“ unter den Bedienelementen der Ansicht nimmt dagegen die Ansicht auf, wie Sie sie benutzen, mit 30 oder 60 Bildern je Sekunde (in den Einstellungen zu wählen), als nummerierte PNG-Dateien. Beim Stoppen macht ffmpeg daraus eine MP4-Datei, oder Blender, wo nur das installiert ist; ohne beide bleiben die Bilder. Für ein Bild, zu dem der Rechner nicht kam, steht das davor länger, so dass das Video in Echtzeit bleibt.

**Zwei Läufe nebeneinander.** „Vergleich“ lässt eine zweite Simulation derselben Maschine laufen, in der eines anders ist, und zeichnet sie durchscheinend: ein Effekt andersherum geschaltet, ein Wert geändert (`drive.kv_1_s = 40`), eine Variante des offenen Projekts oder eine andere Konfigurationsdatei. Sie beginnt dort, wo die Maschine steht, oder fährt deren Zyklus mit, bekommt dieselben Befehle, und die beiden werden im Takt gehalten. Der Text an ihrem Werkzeug sagt, was anders ist und wie weit die beiden Werkzeuge in diesem Moment auseinander sind, in mm, gleich wie stark die Verformungen vergrößert gezeichnet werden. Haben die beiden noch keinen Befehl gemeinsam bekommen, steht dort kein Abstand.

Dasselbe ohne Fenster, für Skripte; das Programm endet, wenn die Datei geschrieben ist:

```
sim-app --export-picture delta.png --machine delta-d3 --size 3840x2160 --view 35,20 --at 0.4 --no-marks
sim-app --export-picture gantry.png --machine-file my-gantry.toml --traced --samples 512
sim-app --export-video delta.mp4 --machine delta-d3 --seconds 2 --speed 0.25 --fps 60 --samples 16
```

`--view` sind Grad um die Maschine herum und über dem Horizont, `--transparent` lässt den Hintergrund einer PNG-Datei weg, `--depth-of-field` macht ein Bild vor und hinter dem weicher, worauf die Kamera eingestellt ist, `--samples` sind die Augenblicke je Videobild oder die Lichtwege eines Bildes mit Raytracing, und `--set` ändert vorher Werte der Konfiguration. Ein Video, dessen Datei auf `.png` endet, wird ein Ordner mit nummerierten Bildern.

**Eigene CAD-Dateien.** Ein Teil anklicken: „Datei wählen …“ zeichnet es aus einer `.glb`-, STEP- oder STL-Datei, für dieses Teil oder für alle seiner Art, passend zum Quader des Teils gedreht und gesetzt; „x, y, z drehen“ dreht es um Vierteldrehungen, „Einfache Form“ nimmt sie weg. Nur das Bild ändert sich: Die Rechnung und die Kollisionsprüfung behalten die Maße der Konfiguration. „Durchsicht“ macht solche Teile durchscheinend.

Bei einem Motor oder Getriebe, das die Konfiguration aus dem Katalog nennt, zeigt das angeklickte Teil auch seine Bestellnummer, einen Knopf zur Seite des Herstellers mit den CAD-Daten und „Mein CAD-Ordner …“. Die App lädt selbst nichts aus dem Netz: Die Hersteller erlauben keine Weitergabe ihrer Dateien, und die meisten verlangen eine Anmeldung oder die Zustimmung zu ihren Bedingungen; Sie laden die Datei deshalb in Ihrem Browser. Entpackt in Ihrem CAD-Ordner wird sie an der Bestellnummer in ihrem Namen erkannt und an jeder Maschine, die das Teil hat, anstelle der einfachen Form gezeichnet. Ein Motor wird nach Welle und Flansch ausgerichtet, wie der Katalog sie nennt; eine Datei ohne diese Welle und diesen Flansch gehört zu einem anderen Teil und wird mit einer Meldung abgelehnt. Wie Namen verglichen werden, steht auch bei den [Maschinendateien](maschinendateien.md#netze-für-die-3d-ansicht). Was in die Konfiguration geschrieben wird, welche Dateien gelesen und welche abgelehnt werden, steht bei den [Maschinendateien](maschinendateien.md#netze-für-die-3d-ansicht).

**Worauf das Fenster wartet.** Der Teil der App, der das Fenster zeichnet, rechnet nichts Längeres selbst. Eine gewählte Maschine oder Datei, eine Lektion, ein Vorschlag und eine Änderung im Schema werden im Hintergrund vorbereitet: Die gezeigte Maschine läuft weiter, bis die andere ihren Platz einnimmt, ein drehendes Zeichen in der oberen Leiste sagt das, und „Abbrechen“ daneben behält die gezeigte Maschine. Änderungen und Starts in dieser Zeit werden nicht angenommen, denn sie gingen mit ihr verloren; eine Meldung sagt das. Anhalten wirkt weiterhin sofort. Tabellen und Bilder, die aus der Konfiguration berechnet werden (die Karte des Arbeitsraums, die Reibkurven, die Teileliste, der Körper dessen, was die Motoren können, die geplanten Zeiten der Segmente), zeigen nach einer Änderung die Werte von vorher, bis die neuen da sind, mit demselben Zeichen. Während Sie ein Ziel, einen Fehler oder einen Schieber ziehen, zählt nur die neueste Stellung: Die übersprungenen dazwischen werden nicht simuliert. Die Analysen nutzen alle Prozessoren bis auf drei (bei weniger als sechs die Hälfte) und lassen dem Fenster, dem Zeichnen und der Simulation den Vortritt. „Bildzeiten“ unter den Schaltern der Ansicht zeigt, wie lange die letzten 600 Bilder gedauert haben: den Median, die Zeit, in der 95 % und 99 % von ihnen blieben, und das längste, für das ganze Bild, die Arbeit des Fensters mit ihren drei Teilen (Simulationsdaten, Bedienfelder, 3D-Szene) und das Zeichnen.

**Linkes Bedienfeld, von oben nach unten:**

| Bedienelement | Wirkung |
| --- | --- |
| Maschine | Wechselt die Maschine. Startet die Simulation mit der Standardkonfiguration dieser Maschine neu. Hat die Konfiguration Änderungen, die keine Datei hat (die Marke „geändert“ unter der Leiste), fragt sie vorher: „Speichern“ schreibt die Konfiguration in die Datei, die das Konfigurationsfeld nennt (in eine, nach der der Dateidialog fragt, wo das Feld leer ist), und wechselt dann, „Verwerfen“ wechselt, „Abbrechen“ bleibt. Dieselbe Frage kommt beim Schließen des Fensters und beim Öffnen einer Konfigurations- oder Maschinendatei über solchen Änderungen („Öffnen“ und „Öffnen…“): Dort schreibt „Speichern“ in die Datei, aus der die Konfiguration zuletzt geöffnet oder in die sie zuletzt gespeichert wurde (der Dateidialog fragt, wo es keine gibt oder wo es eine JSON-Maschinendatei war), nie in die Datei, die geöffnet werden soll; diese wird danach geöffnet |
| Rückgängig, Wiederholen (oben im linken Bereich) | Nehmen die letzte Änderung der Konfiguration zurück und machen sie noch einmal, auch mit Strg+Z und Strg+Y oder Strg+Umschalt+Z, solange kein Textfeld die Tasten hat: Jede Änderung eines Parameters, ein Effektschalter, ein benanntes Bauteil, ein „Wert setzen“ und die übernommenen Einstellungen des Optimierers ist ein Schritt, die letzten 50 bleiben, und ein Ziehen an einem Wert ist ein Schritt, nicht einer je Bild. Die Simulation startet wie nach jeder Änderung mit der Konfiguration neu. „geändert“ steht, solange die Konfiguration von der Datei, aus der sie geöffnet oder in die sie gespeichert wurde, oder vom Standard der Maschine abweicht; wer bis dorthin zurücknimmt, löscht die Marke |
| Sprache | English oder Deutsch, im laufenden Betrieb umschaltbar |
| Pause / Weiter | Hält die Simulation an und setzt sie fort |
| Geschwindigkeit (1 = Echtzeit) | Simulierte Sekunden je realer Sekunde, 0,01 bis 10, auf einem logarithmischen Schieber. Es ist ein Wunsch: Ein langsamer Rechner oder ein schweres Maschinenmodell bleibt dahinter zurück, ohne Arbeit aufzustauen |
| 1/min, mm (obere Leiste) | Eine Wahl der Einheiten für jedes Diagramm und die Tabellen der Läufe und der Betriebspunkte: Motordrehzahlen in 1/min statt rad/s, Längen in mm statt m. Ohne sie skalieren die Oszilloskope eine SI-Einheit mit einem Vorsatz auf eine lesbare Größe (µm, mm) |
| Hell (obere Leiste) | Das helle Farbschema statt des dunklen, für die Bedienfelder und das Studio um die Maschine. Farben mit einer Bedeutung (geplant, gefahren, über einer Grenze, warm) bleiben gleich |
| Ansicht: Vorne, Seite, Oben, Schräg | Voreingestellte Kamerapositionen |
| Mehr… / Weniger (Ansicht) | Öffnet oder faltet die übrigen Bedienelemente der Ansicht (Einblendungen, Eigenform, Vergleich, Farben der Bahn und Überhöhung) unter den Kamerapositionen. Sie sind zuerst gefaltet; die App merkt sich die Wahl. Die erste Zeile hat die Kamerapositionen, Aufnahme und die Qualität |
| Bewegung: ein Ziel je Achse | Ziel der nächsten Bewegung |
| Ziel anfahren | Punkt-zu-Punkt-Bewegung, alle Achsen synchron |
| Zyklus starten | Fährt den konfigurierten Zyklus, bis er angehalten wird |
| Nach Segment anhalten | Fährt das laufende Segment zu Ende und bleibt dann stehen. Einen Schnellhalt gibt es nicht |
| Antriebe sperren / Antriebe freigeben | Antriebe aus (die Bremsen fallen ein) und wieder ein |
| Meldungen | Alles, was die App sagt: abgelehnte Befehle und Konfigurationswerte, Dateien, die nicht geöffnet oder geschrieben werden konnten, beendete Aufträge. Oben im linken Bereich auf jedem Reiter, die neueste zuerst, mit ihrer Anzahl, wenn es mehrere sind, und der Schaltfläche Leeren |
| Effekte | Ein Kontrollkästchen je Schalter in `[effects]`. Wirkt sofort, ohne Neustart |
| Parameter | Jeder Zahlenwert der Konfiguration, nach Tabellen gruppiert. Ändern durch Ziehen; der Wert gilt sofort in der laufenden Simulation. Ein Wert, den die Simulation ablehnt, wird unter „Meldungen“ genannt und zurückgenommen. Fährt man über einen Wert oder seinen Namen, zeigt sich sein Konfigurationspfad (der Schlüssel, den `--set` nimmt). „Filter“ listet nur die Werte, deren Name oder Pfad das Eingetippte enthält (Groß- und Kleinschreibung gleich); die Gruppen mit einem Treffer öffnen sich. Weicht ein Wert vom Standard der Maschine ab, listet „Gegenüber dem Standard geändert“ jeden, wie er war und ist. Oben nimmt „Wert setzen: Schlüssel = Wert“ jeden Schlüssel der Konfiguration wie `--set` (`mass.payload_kg = 3.0`, `effects.crash = true`, `parts.motor = "1FK2104-4AF"`), übernommen mit „Setzen“ oder der Eingabetaste; ein Schlüssel, den die Konfiguration nicht hat, ein Wert anderen Typs oder ein Wert, den die Simulation ablehnt, wird gleich unter dem Feld mit der Meldung der Befehlszeile beantwortet, und die Konfiguration bleibt, wie sie war |

**Oszilloskope und Werkzeuge:**

| Bedienelement | Wirkung |
| --- | --- |
| Zeitfenster [s] | Sekunden Verlauf, die die Oszilloskope zeigen, 0,2 bis 60 |
| Einfrieren | Hält die Kurven im Fenster fest; die Simulation läuft weiter. Nur das Fenster wird behalten, ein größeres Fenster danach zeigt nicht mehr |
| CSV exportieren | Schreibt jedes Signal über das sichtbare Zeitfenster in eine Datei, die der Dateidialog des Systems erfragt, anfangs `traces-<Datum>_<Uhrzeit>.csv` genannt, im Hintergrund (eine Minute des Sechsachsarms sind rund hundert Megabyte Text); eine Meldung sagt, wann sie geschrieben ist |
| Live, Läufe (Leiste der Oszilloskope) | Live: die Oszilloskope der laufenden Maschine. Läufe: die behaltenen Läufe (siehe Läufe unten) als Diagramme je Größe, jeder Motor in seiner Farbe und jeder Lauf in seiner Linie (durchgezogen, gestrichelt, gepunktet), und unter jedem die Läufe abzüglich der Referenz auf deren Zeit. Alle teilen Zeitachse und Cursor |
| Fenster als Lauf behalten | Behält, was die Oszilloskope zeigen (jedes Signal über das Fenster), als Lauf |
| Als SVG speichern…, Als PNG speichern… | Ein Rechtsklick auf ein Diagramm (Oszilloskope, Läufe, Aufzeichnung gegen Simulation, Betriebspunkte, Bahn, die Diagramme der Effekt-Ansichten) speichert es: als SVG, gezeichnet wie der Auslegungsbericht seine Diagramme zeichnet, oder als PNG, ein Bild des Diagramms, wie das Fenster es zeigt. Noch nicht bei Frequenzgang, Reglereinstellung, Reibung und Optimierer |
| Läufe | Läufe nebeneinander, höchstens acht (der älteste geht): jeder analysierte Zyklus und jede gefahrene Bahn (beurteilt, mit ihren Prüfungen), die gemessene Aufzeichnung und ihre Nachrechnung, das Fenster der Oszilloskope („Fenster als Lauf behalten“), der Vergleichslauf neben der Maschine („Vergleichslauf behalten“, solange er läuft), und der Zyklus einer anderen Konfiguration: „Änderungen“ nimmt Werte wie `--set`, getrennt durch `;` (`parts.motor = "1FK2208-4AF"; drive.velocity_kp = 0.2`), „Konfigurationsdatei“ eine Konfigurations- oder Maschinendatei einer beliebigen Maschine als Ausgang (leer: die gezeigte Konfiguration), und „Zyklus aufzeichnen“ rechnet ihn im Hintergrund. Ein Lauf derselben Maschine, Art und Bezeichnung wie ein behaltener tritt an dessen Stelle. Jeder Lauf lässt sich zeigen oder ausblenden, zur Referenz machen oder vergessen. „Kennzahlen“ stellt sie nebeneinander: Dauer, bestandene und nicht bestandene Prüfungen, je Motor Spitzen- und Effektivmoment, höchste Drehzahl, größter und effektiver Schleppfehler, Effektivmoment vom Nennmoment, Spitzenmoment vom Spitzenmoment des Antriebs und die netto bezogene elektrische Energie, und Spitzen- und Effektivwert des Lagefehlers des Werkzeugs; nach den Spalten der Läufe je eine für jeden anderen Lauf mit seinem Wert weniger dem der Referenz („Δ“ und die Bezeichnung des Laufs; in der Zeile der Prüfungen seine nicht bestandenen weniger denen der Referenz). Läufe verschiedener Maschinen werden nach Größe verglichen: Moment, Drehzahl und Schleppfehler eines Motors nach seinem Platz in der Liste der Maschine (Motor 1 mit Motor 1), der Lagefehler des Werkzeugs als Länge der Schleppfehler der Achsen in Metern. Die Zeit jedes Laufs zählt ab seinem Beginn |
| Oszilloskope (Überschrift) | Welche Größen gezeichnet werden |
| Konfigurationsdatei: Datei, Öffnen, Speichern | Ein Dateiname, eingetippt. „Öffnen“ lädt sie als Konfiguration der gezeigten Maschine, wie `--config FILE`: Sie ersetzt die laufende Konfiguration und startet die Simulation neu, wie ein Wechsel der Maschine. Eine Konfiguration einer anderen Maschine (die die gezeigte Maschine ablehnt und eine andere liest) wechselt zu dieser Maschine und wird dort geöffnet. Eine Datei, die nicht lesbar ist oder die keine Maschine annimmt (ein falsch geschriebener Schlüssel, ein Wert außerhalb seines Bereichs), wird unter „Meldungen“ beantwortet, und die laufende Konfiguration bleibt. „Speichern“ schreibt die Konfiguration, wie sie jetzt ist, mit jeder Änderung aus den Feldern „Effekte“ und „Parameter“ und an den Bauteilnamen. Wo nur Werte geändert wurden, behält die Datei die Kommentare und den Aufbau der Datei, aus der die Konfiguration gelesen wurde (der geöffneten Datei oder der Standardkonfiguration der Maschine); wo eine Liste geändert wurde, wird sie schlicht geschrieben, ohne Kommentare. Ein Wechsel der Maschine leert das Dateifeld, und „Speichern“ schreibt nicht über eine Datei, die die Konfiguration einer anderen Maschine enthält: Es meldet das unter Meldungen und lässt die Datei, wie sie ist; ebenso nicht über eine Maschinendatei (mit einer `[machine]`-Tabelle), außer die Konfiguration wurde aus dieser Datei geöffnet. Jede Datei, die die App schreibt (Konfiguration, Einstellungen, Bericht, CSV, Diagramm), wird zuerst neben das Ziel in eine temporäre Datei geschrieben und dann darüber umbenannt; ein fehlgeschlagenes Schreiben lässt die alte Datei unversehrt |
| Konfigurationsdatei: Öffnen…, Speichern unter… | Dasselbe mit dem Dateidialog des Systems, der dort beginnt, wohin das Feld zeigt. Das Fenster wartet, solange der Dialog offen ist |
| Konfigurationsdatei: Neue Maschine… | Ein geführter Anfang für eine eigene Maschine aus einer der 22 Maschinendateien in `machines/`: Riemenachsen und Portale, Spindeln, Zahnstangen, Linearmotoren, Deltas, ein SCARA, ein Scherenhubtisch. Der Dialog fragt die Maße der Vorlage (die ihres `[design]`, an denen Massen und Riemen hängen), Massen und Nutzlast und die höchste Geschwindigkeit und Beschleunigung der Achsen, jeweils mit Einheit und erlaubtem Bereich; ein Wert außerhalb wird rot, und Erstellen bleibt aus. Motor, Versorgung, Getriebe, Antrieb, Riemen und Achse kommen aus den Kataloglisten (leer: die der Vorlage). „Erstellen und öffnen“ öffnet die Maschine wie eine Maschinendatei, noch ohne Datei: „Speichern unter…“ schreibt sie. Jeder andere Wert bleibt der der Vorlage, eine Schätzung ([estimate]), wenn sein Kommentar nicht [catalogue] sagt |
| Konfigurationsdatei: Schaltplan… | Die Maschinendatei als Kästen (Motor, Getriebe, Scheibe, Riemenabschnitt, Achse, Körper, Führung, ...) und Linien dazwischen; die Werte des gewählten Kastens stehen daneben. Siehe [Eine Maschine ohne Text bauen](#eine-maschine-ohne-text-bauen). Eine Maschine, die zum Programm gehört, hat keinen Schaltplan: mit Neue Maschine… beginnen |
| Konfigurationsdatei: In 3D weiterbauen | Dieselbe Maschinendatei in der 3D-Ansicht weitergebaut: die Enden der Achsen ziehen, einen Wagen anklicken und eine Achse daraufsetzen |
| Konfigurationsdatei: Motor-Artikelnummer, Netzspannung, Getriebe, Artikelnummer des Antriebs, Riemen, Achse, Bauteile einsetzen | Die Bauteile, die `[parts]` der Konfiguration benennt, so gezeigt, wie die Konfiguration sie hat. Neben jedem Feld steht eine Liste „Katalog“ der Artikel, die zu dem passen, was davor benannt ist (die Motoren und Antriebe der Netzspannung, die Getriebe des Motors, die Standardriemen als Profil und Breite, die Achsen), durch Tippen darin eingegrenzt; ein Klick setzt den Artikel ins Feld, in das man weiter tippen kann. „Bauteile einsetzen“ benennt das Eingetippte in der laufenden Konfiguration, wie `--motor`, `--supply`, `--gearbox`, `--drive`, `--belt` und `--axis` und wie „Einsetzen“ der Motorsuche: einen Motor mit seiner Artikelnummer (`1FK2104-5AK`), die Netzspannung `230v`, `400v` oder `s120`, ein Getriebe als Baugröße-Flansch-Übersetzung (`NRK070-04-5`), einen Antrieb mit seiner Artikelnummer (`6SL3210-5HE11-5UF0`), einen Riemen als Profil-Breite (`AT5-25`), eine Achse mit Namen (`EXCT-30`, `ELZI-40`); ein leeres Feld benennt keines. Ein Name, den der Katalog nicht hat, wird unter „Meldungen“ abgelehnt; eine Konfiguration ohne `[parts]` bekommt die Tabelle |
| Analyse: Zyklus analysieren und beurteilen | Die Zyklusanalyse und die Prüfungen, als drei Tabellen: die Kennwerte der Maschine (Zykluszeit, Bahnfehler, Abstand vom Ziel beim Verweilen, kleinste Riemenkraft, Zeit mit schlaffem Trum, Radialkraft auf eine Scheibenwelle, Führungsbelastung, Lebensdauer der Führung), die Belastung je Motor (Spitzenmoment, Effektivmoment, kubisch gemitteltes Moment, Übertemperatur der Wicklung, aufgenommene und rückgespeiste Energie, Energie und mittlere Leistung am Bremswiderstand, höchste Zwischenkreisspannung) und eine Zeile je Prüfung Eine Größe, die nur mit ihrem Effekt berechnet wird (Bremswiderstand und höchste Zwischenkreisspannung mit `dc_link`, die Rückspeisung ins Netz mit `regenerative_supply`, die Übertemperatur von Ständer und Gehäuse mit `motor_thermal_nodes`, das thermische Abbild des Antriebs mit `drive_overload`), steht als „–“, solange der Effekt aus ist, und der Zeiger darauf sagt, welcher Schalter sie braucht; ebenso eine Lebensdauer oder die Zahnlast des Riemens, wo Maschine oder Konfiguration dafür keine Nenngröße oder Last geben, statt einer 0, die als berechnet gelesen würde. |
| Analyse: mit Fehlerbändern, Stichproben | Angekreuzt fährt „Zyklus analysieren und beurteilen“ den Zyklus zusätzlich mit jedem Wert aus `[bounds]` an seiner unteren und oberen Grenze (zwei weitere Zyklen je Wert) und zeigt eine vierte Tabelle: je Prüfung den kleinsten und den größten Wert, das Ergebnis im ungünstigsten Fall und „Bestandene Läufe [%]“. Dasselbe wie `sim-cli verdicts --bands`. Steht im Zahlenfeld „Stichproben“ neben dem Kontrollkästchen eine Zahl über 0, wird der Zyklus stattdessen so oft mit allen Werten aus `[bounds]` zugleich zwischen ihren Grenzen gefahren, und die Tabelle trägt die Überschrift „Die Prüfungen mit allen unsicheren Werten zugleich zwischen ihren Grenzen“. Dasselbe wie `--bands --samples N`; die App nimmt immer den Startwert (`--seed`) 1. Mit „ungünstigste Ecke“ (nur zusammen mit den Fehlerbändern) sucht sie zusätzlich je Prüfung die ungünstigste Ecke der Grenzen und zeigt eine Tabelle mit dem ungünstigsten Wert, dem Grenzwert dort, dem Ergebnis und den Werten an ihrer oberen und an ihrer unteren Grenze. Dasselbe wie `--bands --worst`; das braucht viele Zyklen mehr |
| Analyse: Betriebspunkte | Nach „Zyklus analysieren und beurteilen“: ein Diagramm je Motor (kleine Vielfache), jedes vom eigenen Antrieb dieses Motors: das Motormoment über der Motordrehzahl einmal je Millisekunde des Zyklus, eingefärbt vom Anfang des Zyklus (dunkelblau) bis zu seinem Ende (helles Rosa), über der Spitzenkennlinie (gestrichelt: das Spitzenmoment, abfallend oder feldgeschwächt, wie das Antriebsmodell es gibt, an 241 Drehzahlen abgetastet), dem Bemessungsmoment S1 (gepunktet, in beide Richtungen bis zur Bemessungsdrehzahl), der Spannungsgrenze bei der niedrigsten Zwischenkreisspannung des Zyklus (rot: was R, L und kE der Wicklung bei dieser Spannung lassen, `DriveParams::voltage_limited_torque`) und der Stromgrenze des Umrichters (rot gestrichelt, `ratings.drive_max_current_a` mal Kt). Die große Marke ist der Effektivpunkt: das Effektivmoment bei der mittleren Betragsdrehzahl. Darunter dieselben Punkte als rollbare Tabelle. Dasselbe wie `sim-cli analyze --points`. Eine S3-Linie gibt es nicht: kein Katalog, den der Simulator liest, gibt S3-Daten |
| Moment & Fehler | Die Ansichten eines behaltenen Laufs, der Referenz (oben in der Liste gewählt oder unter Läufe zur Referenz gemacht; „Fenster als Lauf behalten“ behält das Fenster der Oszilloskope für sie). Moment über Drehzahl je Motor: wie die Betriebspunkte oben, mit den Punkten jedes eingeblendeten Laufs in eigener Marke über den Kennlinien des Referenzlaufs. Lagefehler des Werkzeugs ([die eine Definition](modellreferenz.md#lagefehler-des-werkzeugs), wie in den Kennzahlen der Läufe und in der Analyse): quer zur Bahn (der Konturfehler) und längs der Bahn (positiv, wenn das Werkzeug nachläuft) in m, der Plan in diesem Augenblick weniger dem Ort, an dem das Werkzeug wirklich ist (mit Riemendehnung und Durchbiegung, anders als der geberseitige Schleppfehler der Antriebe), zerlegt gegen die Richtung ihrer Geschwindigkeitssollwerte; bei einem analysierten Zyklus oder Pfad auch der Abstand zur gezeichneten Bahn je Millisekunde aus der Analyse (gepunktet); die Toleranz der eingefärbten Bahn der 3D-Ansicht als rotes Band; ein Histogramm des Fehlers quer zur Bahn; der Winkelfehler getrennt bei einer Maschine mit Achsen in rad. Momentenanteile, gestapelt: je Motor sein Moment für Trägheit, Schwerkraft, Reibung und den Rest (Riemen, Kupplung, Prozess) nacheinander addiert, die letzte Linie ist das Motormoment; und die Vorsteuerung des Drehzahlreglers gegen seine Regelung (den PI-Anteil). Auslastung: je Motor in % jeder Grenze über der Zeit: Moment vom bei seiner Drehzahl verfügbaren, Strom (q und d) von der Grenze des Umrichters, beide Knoten des Überlastabbilds des Umrichters von seiner Abschaltschwelle (mit `effects.drive_overload`), Erwärmung von Wicklung und Gehäuse von der Bemessungserwärmung (mit `effects.winding_heating`), Zwischenkreisspannung von ihrer Überspannungsabschaltung mit der Bremsschwelle gepunktet (mit `effects.dc_link`). Spektrum: von Schleppfehler und Moment jedes Motors über den Lauf (Hann-Fenster, die neueste Zweierpotenz an Abtastwerten, Amplituden logarithmisch) mit den Resonanzen der Maschine (`Machine::modes` in der Startpose) als gelbe Linien, und je Motor das Spektrogramm des Schleppfehlers (Rahmen von 256 ms alle 128 ms). Wird die Zeitleiste verschoben, zeigt die 3D-Ansicht den Fehler des Werkzeugs in diesem Moment als Pfeil von der Bahn zum Werkzeug, so viel länger wie die Auslenkungen |
| Effekt-Ansichten | Klappt auf, wenn ein Zyklus analysiert wurde; ihr eigener Knopf „Zyklus analysieren und beurteilen“ tut dasselbe wie der im Teil Analyse. „Wofür jeder Motor sein Moment braucht“: je Motor ein Plot über das Zeitfenster der Oszilloskope mit den vier Anteilen seines Moments (Trägheit, Schwerkraft, Reibung, Riemen und Rest) und gestrichelt dem Moment selbst, das sie zusammen ergeben; Zeitachse und Cursor teilt er mit den Oszilloskopen. „Momentanteile über den analysierten Zyklus“: je Anteil und Motor Spitze und Effektivwert, wie `sim-cli analyze --breakdown` sie schreibt. „Energiebilanz des analysierten Zyklus“: die Einspeisung, jeder Verlust und Speicher, der nicht genau null ist, und was nicht zugeordnet ist, in J und in Prozent der Einspeisung, wie `--budget` sie schreibt, und darunter dasselbe als Flussdiagramm: von der Einspeisung (und jedem Speicher, der Energie zurückgab) links zu dem, was die elektrische Seite verlor (Kupfer, Bremswiderstand, Netz), und der Wellenarbeit in der Mitte, und von der Wellenarbeit weiter zu dem, was die Maschine verlor oder speicherte (Führungen, Wellen, Getriebe, Dämpfer, kinetische und potentielle Energie), rechts, jedes Band so breit wie seine Energie; ein Balken, zu schmal für seinen Namen, hat ihn im Tooltip. „Reibung je Führung“: je Führung die Reibkraft beim stationären Gleiten über der Geschwindigkeit (durchgezogen) und ihre Coulomb-, viskosen und Haftanteile (gestrichelt) bei der jetzigen Führungslast, der Punkt, an dem die Führung gerade ist, und eine Tabelle mit Geschwindigkeit, den drei Anteilen, der Kraft und dem Lastfaktor jetzt. „Temperaturen“: die Übertemperatur jeder Wicklung und, mit der Erwärmung von Getriebe und Führung, jedes Getriebes und jeder Führung über das Zeitfenster der Oszilloskope, die Tabelle mit jetzt, Endwert im analysierten Zyklus, zulässiger Übertemperatur und Anteil des Endwerts daran, und die Farbskala der 3D-Ansicht. „Riemenabschnitte“: Riemenkraft (Vorspannung gestrichelt) und Dehnung je Abschnitt, die Tabelle beider jetzt und die Farbskala des Riemens. „Effekt ein und aus“: ein Effekt, eine Größe und „Vergleichen“; beide Läufe übereinander, aus gestrichelt, und je Linie Spitze und Effektivwert der Differenz. Über jedem Plot die Namen seiner Linien in ihren Farben. Siehe [Sehen, wohin Moment und Energie gehen](#sehen-wohin-moment-und-energie-gehen) |
| Analyse: Empfindlichkeit | Die acht Parameter mit `[bounds]`, von denen der Zyklus am stärksten abhängt |
| Analyse: Zyklus optimieren | Der Optimierer; mit angehakten „Fehlerbändern“ muss sein Ergebnis auch in den Bändern bestehen (die Zeilen unter den Einstellungen nennen, wie schnell er nach der Konfiguration, wie sie dasteht, wurde und woran das dort scheitert). Unter der Tabelle die Front der Energie je Zyklus über der Zykluszeit, das Ergebnis markiert. „Diese Einstellungen in die laufende Maschine übernehmen“ setzt sein Ergebnis in die Konfiguration ein |
| Motorsuche | Netzspannung (230v, 400v, s120, s210new-230v/-400v oder die eines anderen Herstellers, z. B. beckhoff-400v), der Anfang der Artikelnummern (leer: jeder Motor des Katalogs) und wahlweise eine Getriebebaureihe wie `NRK` oder `NRK070`; angekreuzt probiert „Jede Achse des Katalogs“ jeden Motor zusätzlich auf jeder Achse des Katalogs, die zur Art der Maschine passt (`--axes`). „Suchen“ fährt jeden solchen Motor auf dem Zyklus und listet sie auf, bestandene zuerst, günstigste zuerst (die eingebaute Masse steht für den Preis), mit Getriebe, Achse, der Masse von Motor und Getriebe, der eingebauten Masse und der knappsten Prüfung oder dem Grund, aus dem ein Motor oder eine Achse nicht gefahren wurde. „Einsetzen“ in einer Zeile benennt diesen Motor, seine Netzspannung, sein Getriebe, seinen Antrieb und seine Achse in `[parts]` der laufenden Konfiguration. Dasselbe wie `sim-cli search` „Artikelnummer beginnt mit“ zeigt leer ein Beispiel; „Getriebebaureihe“ nimmt eine eingetippte Baureihe (auch einen Baugrößen-Anfang wie `NRK070`) oder eine aus der Liste daneben (die Hersteller des Katalogs und ihre Tabellen; leer behält das Getriebe der Konfiguration, die Liste des Übersetzungsdurchlaufs ebenso); „Rangfolge nach“ wählt ein Kriterium aus einer Liste, das Feld daneben nimmt eine gewichtete Mischung. |
| Auslegung | „Warum dauert der Zyklus so lange?“, die beste Reihenfolge der Aufträge, die beste Lage der Aufgabe mit Karte, und eine Maschine für eine Aufgabe: die Aufgabe als Felder oder Aufgabendatei, die zu probierenden Maschinen und drei Vorschläge mit Maßen, Teilen und Prüfungen, die besten Kompromisse aus Gewicht und Zeit und „Als Maschine öffnen“. Die ersten Maschinen, die die Aufgabe schaffen, stehen da, sobald es welche gibt, während die Suche weitergeht; Abbrechen behält das Beste des schon Simulierten. Siehe [Von der Aufgabe zur Maschine](#von-der-aufgabe-zur-maschine-und-warum-ein-zyklus-so-lange-dauert) |
| Bahn | Ein Dateiname, eingetippt. „Geraden, Kreisbögen und Splines“ ist eine Bahndatei, geplant innerhalb der Achsgrenzwerte oder, angekreuzt, „So schnell, wie die Motoren es erlauben“; „Posen mit Zeiten“ ist eine Datei mit einer zeitlich vorgegebenen Bahn. „Planen, fahren und analysieren“ plant die Bahn von dort, wo der Sollwert der Maschine steht (ihre erste Pose ist der laufende Sollwert: Die eigene Simulation stellt ihr Werkzeug um eine Ruhedurchbiegung daneben, so dass ihr Sollwert dort steht), analysiert sie mit einer eigenen Simulation (Dauer, Abweichung durch Übergangsbögen, Bahnfehler, Lagefehler des Werkzeugs, Belastungen, Prüfungen), zeichnet die geplante Bahn als Diagramm im Bedienfeld und als Linie in der 3D-Ansicht und lässt die Maschine in der 3D-Ansicht sie fahren. Dasselbe wie `sim-cli analyze --path` oder `--trajectory`. Unter den Tabellen die Betriebspunkte der Bahn über den Drehmoment-Drehzahl-Kennlinien, wie beim Zyklus (`--points` mit `--path`). Beim Delta die Arbeitsraumkarte: ein waagerechter Schnitt in der Höhe, die der Schieberegler einstellt, vom Verfahrbereich bis eine halbe Breite darüber hinaus nach jeder Seite, jeder Punkt gefärbt nach der Konditionszahl der Jacobi-Matrix (1 dunkel, die zulässige `ratings.max_condition_number` hell, rot darüber); blass, wo die Arme hinreichen, die Maschine aber nicht hinfährt (außerhalb des Arbeitsraums, hinter einem Gelenkanschlag, über `workspace.max_condition_number`), leer außer Reichweite; der Rahmen ist der Verfahrbereich, und der Mauszeiger zeigt die Konditionszahl unter ihm |
| Aufzeichnung, Zuordnung | Ein Dateiname, eingetippt, und für den Export eines Herstellerwerkzeugs seine Zuordnungsdatei (wie `--map` sie nimmt; leer für eine Aufzeichnung in den Spalten des Simulators). „Nachfahren und anpassen“ fährt die Antriebsaufzeichnung nach und zeigt je Motor, wie weit die Simulation von ihr abweicht (Moment und Schleppfehler, Effektivwert und Spitze), je Achse die angepasste Masse, Reibung und konstante Kraft neben den Werten der Konfiguration (bei Delta, SCARA und Arm den Faktor der Nutzlast und je Motor zusätzliche Trägheit, Reibung und konstantes Moment), mit dem, was in der Konfiguration zu ändern ist; angekreuzt fügt „Riemensteifigkeit aus den Bewegungen“ den Faktor auf die Riemensteifigkeit hinzu (`fit --stiffness`, rund zwanzig Nachläufe mehr); und je Motor, was die Aufzeichnung für sich sagt: Trägheit, Reibung, die Verzögerungen der Regelkreise, jeweils mit Standardfehler und 95-%-Intervall, und wie gut jedes Modell die Aufzeichnung trifft. Dasselbe wie `sim-cli replay`, `fit --trace` und `identify --trace`. Die Startpose der Konfiguration muss dort liegen, wo die Aufzeichnung beginnt. Darunter „Aufzeichnung gegen Simulation“: Motormoment, Motordrehzahl und Schleppfehler am Motor über der Zeit, die Aufzeichnung durchgezogen und die Simulation gestrichelt, eine Farbe je Motor. „CSV exportieren“ dort schreibt sie in eine Datei, die der Dateidialog des Systems erfragt (anfangs `replay-overlay-<Datum>_<Uhrzeit>.csv`), dieselbe Datei wie `sim-cli replay --out` Unter der Überlagerung das Residuum: gemessen weniger simuliert, je Motor für Moment und Schleppfehler, auf der Zeitachse und dem Cursor der Überlagerung. |
| Frequenzgang der Mechanik | Von, bis, Frequenzen und Momentamplitude, wie `sim-cli sweep` sie nimmt (anfangs 5 bis 500 Hz, 120, und 1,5 N m oder 40 % des Spitzenmoments des Antriebs, wo das weniger ist). „Jeden Motor messen“ misst den Frequenzgang im offenen Kreis vom Moment jedes Motors zu seiner Drehzahl, wie `sim-cli sweep --motor N` für einen: Betrag in dB und Phase über der Frequenz, eine Linie je Motor, und je Motor den Einbruch, bei dem die Last am Riemen schwingt (Resonanz und Dämpfungsgrad des Einbruchs mit der niedrigsten Frequenz; leer, wo der Bereich keinen Einbruch mit beiden Flanken enthält). Die Voreinstellungen zeigen ihn an jedem Motor der Standardmaschinen. Vorher taten sie das nicht: Die Amplitude war 0,05 N m, bei der die Haftreibung die Motoren hält, nicht der Bereich. Ein Wechsel der Maschine oder das Öffnen einer Konfiguration setzt die Amplitude auf die Voreinstellung dieser Konfiguration, sofern keine andere eingetippt wurde |
| Frequenzgang: Gemessener Frequenzgang, gemessen an, Riemensteifigkeit anpassen | Eine Datei, wie `sim-cli sweep` sie schreibt (die Spalten `frequency_hz` und `gain_rad_s_per_nm`), gemessen an dem angewählten Motor mit der Momentamplitude darüber. „Riemensteifigkeit anpassen“ rechnet den Frequenzgang der Konfiguration bei den Frequenzen der Datei und zeigt Resonanz und Dämpfungsgrad beider und was in der Konfiguration zu ändern ist: den Faktor auf die Riemensteifigkeit. Dasselbe wie `sim-cli fit --sweep DATEI --sweep-motor N --amplitude A` |
| Reglereinstellung: Sprungantwort und Frequenzgang messen | Sprungantwort und Führungsfrequenzgang einer Achse, mit Anstiegszeit, Überschwingen, Einschwingzeit und Bandbreite; darunter die Eigenfrequenzen, die die Maschine über den Hub dieser Achse meldet, mit den Shaper-Frequenzen gestrichelt |
| Regelkreis: Drehzahlregelkreise messen | Misst den Drehzahlregelkreis jedes Motors wie `sim-cli margins` (dieselbe Messung, um Resonanzen verfeinert), im Hintergrund an einer Kopie der Maschine: Ein Fortschrittsbalken zählt die gemessenen von den geplanten Punkten (die Verfeinerung fügt welche hinzu), und „Abbrechen“ hält die Messung an. Je Motor (oben gewählt): Durchtrittsfrequenz, Phasenreserve, Amplitudenreserve und maximale Empfindlichkeit, grün wo der Kreis stabil ist und rot wo nicht; ein Bode-Diagramm aus Amplituden- und Phasengang mit dem offenen Kreis L, dem geschlossenen Kreis T = L / (1 + L) und der Strecke vom Luftspaltmoment des Motors zu seiner Drehzahl (in dB von 1 rad/s je N m: die Mechanik mit Reibung, ohne Stromregelkreis, Filter und Totzeiten), die Phasenreserve an der Durchtrittsfrequenz und die Amplitudenreserve dort markiert, wo die Phase −180° kreuzt, die Resonanzen der Maschine in der Startpose als graue gepunktete Linien und die Frequenzen des Eingangsformers (bernsteinfarben) und des Kerbfilters (rosa) gestrichelt, wo sie eingeschaltet sind; darunter die Ortskurve von L, wo \|L\| höchstens 4 ist, mit dem kritischen Punkt −1 und dem Einheitskreis. Mit Reibung eilt die Strecke bei tiefen Frequenzen vor: Bei einem Zehntel des Nennmoments halten die Borsten der Reibung die Achse wie eine Feder (die Einzelachse +47° bei 10 Hz); ohne Reibung eilt sie um 90° nach, eine Trägheit |
| Diagramme der Oszilloskope | Ein Diagramm je Größe, eine Linie je Achse oder Motor; ein Motor hat in jedem Diagramm der App dieselbe Farbe (Oszilloskope, Betriebspunkte, Frequenzgang, Läufe). Sollwerte sind gestrichelt in der Farbe ihres Istwerts gezeichnet. Gemeinsame Zeitachse und gemeinsamer Cursor; Min, Max, Spanne und Effektivwert je Kurve, die Namen in ihren Farben unter dem Diagramm (keine Legende über den Linien); die Einheiten wechseln von selbst auf mm und µm, außer 1/min oder mm ist in der oberen Leiste gewählt. Ein langes Fenster wird mit dem kleinsten und größten Wert jedes von 3000 Abschnitten gezeichnet, so dass eine Spitze von einem Abtastwert Breite sichtbar bleibt |

In den Ergebnistabellen der Analyse steht „in Ordnung“ für `ok` und „NICHT BESTANDEN“ für `FAIL`.

### Einstellungen, Tasten und wohin Dateien kommen

**Einstellungen** (das Zahnrad in der oberen Leiste oder Strg+,) hat die Schriftgröße von 85 % bis 250 %, eine zweite Farbpalette für Farbenblinde, das
Dezimalkomma für andere Programme und die Ordner. Alles davon steht in `settings.toml`.

**Dateien.** Aufnahmen kommen in den Ordner `Kinematics Simulation` in Ihrem Videoordner, Exporte und Berichte in den gleichnamigen in Ihren
Dokumenten, so wie das System diese Ordner nennt. „Anderer Ordner…“ wählt einen eigenen für beides, „Zurück zu den üblichen Ordnern“ macht das rückgängig.
Die Dateidialoge beginnen dort, und eine Meldung über eine geschriebene Datei hat einen Knopf „Ordner öffnen“. Ein Ordner, in den nicht geschrieben
werden kann, wird gemeldet, und es wird nichts aufgenommen. Startet die App in ihrem eigenen Ordner, wie es die installierte Verknüpfung tut, meint ein
Dateiname ohne Ordner Ihre Dokumente.

**Zahlen.** Auf Deutsch zeigt das Fenster ein Dezimalkomma. Jedes Zahlenfeld nimmt in beiden Sprachen 1,5 und 1.5, Tausender mit Leerzeichen
(1 234,5) sowie 1.234,5 und 1,234.5. Was zwei Zahlen bedeuten könnte, wird mit einer Meldung abgelehnt, und der alte Wert bleibt: 1.234 im
deutschen Fenster, 1,234 im englischen. Konfigurations- und Maschinendateien und „Wert setzen“ mit einer Liste oder einem Text sind TOML und behalten den
Punkt. „Dezimalkomma in CSV-Dateien und kopiertem Text“ ist für ein deutsches Excel: 1,5 und Semikolon zwischen den Spalten. Eine so geschriebene
Aufzeichnung wird auch wieder gelesen.

**Kopieren.** Strg+C, Strg+X und Strg+V gehen in jedem Textfeld. „Tabelle kopieren“ unter einer Tabelle, „Kopieren“ bei den Meldungen sowie „Alle Werte
kopieren“ und „Werte an dieser Stelle kopieren“ (Rechtsklick auf ein Diagramm) kopieren Text mit Tabulatoren, den eine Tabellenkalkulation in ihre
Zellen setzt.

**Tasten.** F1 zeigt sie alle. In einem Textfeld gehören die Tasten dem Feld.

| Taste | Wirkung |
| --- | --- |
| Strg+S, Strg+Umschalt+S | Konfiguration in ihre Datei speichern; in eine andere speichern |
| Strg+O, Strg+N | Eine Datei öffnen; Neue Maschine… |
| Strg+Z, Strg+Y oder Strg+Umschalt+Z | Rückgängig, Wiederholen |
| Leertaste | Starten oder anhalten; solange die Zeitleiste die Vergangenheit zeigt: abspielen oder stoppen |
| Esc | Einen Dialog schließen; sonst die Auswahl aufheben |
| F1, Strg+, | Hilfe, Einstellungen |
| Tab, Umschalt+Tab, Eingabe, Pfeile | Zum nächsten Bedienelement und zurück, es drücken, einen Regler ändern |
| Links, rechts | Ein aufgenommenes Bild zurück oder weiter, mit der Maus über der 3D-Ansicht |
| X, M, F | Schnitt, Messwerkzeug, Kamera folgt dem Werkzeug: ein oder aus |
| H, I, Umschalt+H | Das in der Ansicht angeklickte Teil ausblenden, allein zeigen, alle wieder zeigen |
| Strg+E | Ein Bild oder Video der Ansicht erzeugen |

**Ohne Farben zu unterscheiden.** Die Prüfurteile tragen neben ihrer Farbe ein Zeichen (✔ bestanden, ⚠ nahe an der Grenze oder anzusehen, ✖ über der
Grenze), in den Feldern und in der 3D-Ansicht. „Farben für Farbenblinde“ nimmt zehn Farben, die auch mit Rot-, Grün- oder
Blaublindheit verschieden bleiben, und setzt eine Form auf jede Linie der Diagramme und neben ihren Namen. Jedes Bedienelement hat einen Namen für einen Screenreader (geprüft
im Zugänglichkeitsbaum der Felder; mit einem Screenreader noch nicht ausprobiert).

**Nach einem Absturz.** Was Sie geändert und nicht gespeichert haben, wird als Entwurf gesichert: zwei Sekunden nach der letzten Änderung und alle 15 Sekunden,
solange Sie weiter ändern. Ein richtiges Ende lässt keinen zurück. Nach einem Absturz bietet der nächste Start ihn an: „Wiederherstellen“ öffnet
die Arbeit, wie sie war, noch nicht gespeichert; „Verwerfen“ löscht sie; „Später“ fragt beim nächsten Mal wieder. In Ihre eigene Datei wird nie
geschrieben. Ein Absturz schreibt außerdem einen Bericht mit Version, System, Maschine, den letzten Aktionen und der Stelle. Namen Ihrer Ordner
bleiben so weit wie möglich draußen, aber lesen Sie ihn, bevor Sie ihn jemandem schicken. Entwürfe und Berichte liegen im Ordner der Einstellungen, nicht in dem für Exporte
(„Entwürfe und Absturzberichte“ in den Einstellungen öffnet ihn). Eine Berechnung, die im Hintergrund abstürzt, wird gemeldet und
aufgeschrieben, und die App läuft weiter. Ein Absturz in einem Treiber des Systems hinterlässt keinen Bericht; der Entwurf ist trotzdem da.

**Aus einem Terminal.** `sim-app --help` und `sim-app --version` geben Text aus und enden. Unter Windows öffnet die App kein Konsolenfenster; aus einem
Terminal gestartet, schreibt sie in dieses. Kann sie nicht starten, sagt sie es dort, oder in einem Meldungsfenster, wo es kein Terminal gibt.

### Messlinien, Formeln und ein Fenster für die Diagramme

**Messlinien.** „Messlinien“ in der Leiste der Oszilloskope setzt zwei Linien, A und B, in jedes Diagramm. Ziehen Sie sie, tippen Sie ihre Zeiten ein,
oder nehmen Sie mit einem Rechtsklick „Messlinie A hierher“. Unter jedem Diagramm stehen für jede Kurve der Wert bei A und bei B, der Unterschied, die
Steigung und zwischen den beiden der kleinste und größte Wert, Mittelwert, Effektivwert und Integral („Tabelle kopieren“ neben den Zeiten nimmt die aller Kurven). Sie sind aus jedem Messwert berechnet, nicht aus den
gezeichneten Punkten, mit geraden Linien von Wert zu Wert. Läuft die Simulation, bleiben die Messlinien an ihren Zeiten stehen; sind diese aus dem
Fenster gewandert, steht dort „–“: Frieren Sie die Oszilloskope vorher ein.

Ein ungültiger Messwert unterbricht die Kurve auch im gespeicherten Diagramm. Braucht eine der Messlinien diesen Wert
zur Interpolation oder liegt er im Messintervall, zeigt die App „–“ und lässt die kopierten Zellen leer. Ohne Messlinien
berücksichtigt die Fensterstatistik nur endliche Werte. Ein größerer Zeitabstand zwischen zwei gültigen Werten allein
gilt weiterhin als gerades Verbindungsstück.

**Formeln.** „Formeln“ und „Formel hinzufügen“: ein Name und ein Text wie

```text
motor.a.torque * motor.a.speed
mean(axis.x.following_error; 1) * 1000
integral(max(motor.a.torque * motor.a.speed; 0))
```

„Einfügen“ listet die Funktionen und die Signale der Maschine auf. Es gibt `+ - * / ^`, Klammern, `pi` und `abs sqrt sin cos tan asin acos atan exp ln sign min max`,
über die Zeit `derivative` (Ableitung) und `integral` (ab dem linken Rand des Fensters) und `mean(Wert; Sekunden)`, den Mittelwert über so viele
Sekunden um jeden Zeitpunkt. Zwei Werte trennt ein Semikolon. Signale stehen in SI-Einheiten, was immer die Diagramme zeigen. Die Einheit wird
mitgerechnet: Drehmoment mal Drehzahl ist W, das Integral davon J. Meter plus Newton oder eine Funktion, die es nicht gibt, ist ein Fehler, der mit seiner
Stelle genannt und im Text markiert wird. Ein Zeitpunkt ohne Wert (die Wurzel einer negativen Zahl) fehlt in der Kurve. Formeln bleiben in den
Einstellungen, für alle Maschinen; nennt eine ein Signal, das die gezeigte Maschine nicht hat, sagt sie das und zeichnet nichts. In „CSV exportieren“ sind sie die letzten
Spalten.

**Ein Fenster für die Diagramme.** „Eigenes Fenster“ in der Leiste der Oszilloskope bringt die Diagramme in ein zweites Fenster, etwa auf einem anderen
Bildschirm. Darin geht alles wie zuvor. Wird es geschlossen, oder mit „Zurückholen“, stehen sie wieder unter der Ansicht. Geschlossen kostet es nichts.

**Dichte Drehmoment-Drehzahl-Diagramme lesen.** Die App behält in jedem Zeitabschnitt die Wertepaare mit der
kleinsten und größten Drehzahl und dem kleinsten und größten Drehmoment je Gruppe. Die Anzeige zeichnet bis zu
4.000 Punkte je Motor und Lauf, PDF und SVG bis zu 800 je Datenreihe. Der Effektivwertpunkt beruht auf allen
zeitgleichen Wertepaaren vor dieser Auswahl. Offene Rauten markieren die kleinste vorzeichenbehaftete
vertikale Reserve je gezeichneter Grenzkurve, bei Überschreitung also deren größten Betrag. Zwischen Stützstellen
wird linear interpoliert. Nutzen Sie für die Auslegung die numerischen Prüfungen. Beim Zoomen auf höchstens
6.000 Oszilloskopwerte erscheinen die Originalwerte.

**Bewegung untersuchen.** In der Röntgenansicht markieren kleine Kreuze Istpunkte der Werkzeugbahn auch hinter
Bauteilen. Die Taste 1:1 setzt die Überhöhung zurück. Ist „Bei Bedarf weniger scharf zeichnen“ an,
wird die 3D-Ansicht bei hoher Qualität mit weniger Pixeln gezeichnet, solange sich etwas bewegt und die Grafikkarte nach ihrer eigenen
Uhr für ein Bild mehr als 90 % einer Sechzigstelsekunde braucht: nach je acht solchen Bildern 5 % weniger
je Achse, bis 55 %, und wieder einen Schritt mehr nach 60 Bildern, die ihr dafür Luft ließen. Lampen,
Schatten und Spiegelungen bleiben, wie sie sind, es springt also nichts. Wartet ein Bild auf den Prozessor, hülfen
weniger Pixel nicht, und nichts ändert sich. In Ruhe wird die Ansicht ganz gezeichnet.
Physikschritt, Aufzeichnung und Exportqualität bleiben erhalten. Die Bildzeittabelle zählt die
Überschreitungen des 60-Hz-Budgets und die längste zusammenhängende Folge solcher Bilder.

### Eine Maschine ohne Text bauen

Mit „Neue Maschine…“ beginnen und „Schaltplan…“ oder „In 3D weiterbauen“ öffnen. Beide ändern dieselbe Maschinendatei, und was in dem
einen geändert wird, steht im anderen; Rückgängig und Wiederholen nehmen jeden Schritt zurück, und „Speichern unter…“ schreibt die Datei
mit ihren Kommentaren.

- **Schaltplan.** Kästen ziehen, mit Strg und dem Rad vergrößern. Ein gewählter Kasten zeigt seine Werte: Zahlen, womit er verbunden
  ist, und bei Motoren, Getrieben und Antrieben den Katalog. „Teil hinzufügen“ setzt einen Kasten dazu, „Achse anbauen“ eine ganze Achse
  (Riemen, Kugelgewindetrieb, Zahnstange oder drehend) mit Motor, Antriebsstrang, Führung und Körper auf den genannten Wagen, waagrecht
  oder aufrecht. „Achse speichern…“ legt eine Achse mit all ihren Werten als Datei ab, um sie auf eine andere Maschine zu setzen („Aus einer
  Datei…“).
- **In der 3D-Ansicht.** Am Ende jeder geraden Achse sitzt eine Kugel. Zieht man sie, geht der Hub in ganzen Zentimetern, hält am
  fernsten Ziel des Zyklus an und rastet am Hub einer anderen Achse ein; Riemen, Massen und Verstärkungen folgen nach den
  [Maßgesetzen](maschinendateien.md#maßgesetze) der Maschine. Einen Wagen anklicken, dann „Achse anbauen“, setzt eine darauf.
- **Eine halbe Maschine.** Solange etwas fehlt, läuft die letzte ganze Maschine weiter, und der Kasten, dem etwas fehlt, ist markiert,
  mit dem, was fehlt („Achse z hat keinen Antrieb“).

Eine Achse, die ihren Antrieb mit einer anderen teilt (H-Bot, T-Portal), lässt sich nicht allein abnehmen; Deltas und Scherenhubtische
stehen allein in einer Datei, und ein Arm aus Gelenken wächst und schrumpft an seinem letzten Gelenk.

### Was das Werkzeug in einer Lage kann

„Mehr…“ an der Ansicht hat „Werkzeug kann“: Geschwindigkeit, Beschleunigung, Kraft oder Steifigkeit. Der blaue Körper um das Werkzeug reicht in
jede Richtung so weit, wie die Motoren es in dieser Lage mit höchster Drehzahl und dem höchsten Moment können, das sie und ihre Antriebe
geben (der größte Strom des Antriebs zählt), abzüglich der Verluste im Getriebe; die blasse Ellipse ist die des Lehrbuchs. Ein Satz vergleicht die Richtungen. Ein flacher Körper heißt: eine schwache Richtung; nahe einer Singularität fällt der
Körper zusammen. `sim-cli capability <maschine> --pose 0.2,0.4` schreibt dieselben Zahlen. Der Körper zeigt, was die Motoren für einen
Augenblick könnten, ohne Reibung: Was Getriebe und Riemen tragen dürfen und die Wärme sind Sache der Prüfurteile. Seilroboter zeigen nur Geschwindigkeit und Steifigkeit.

### Geführte Lektionen

„Lernen: zehn kurze Lektionen“ über den Maschinen des einfachen Modus listet zehn kurze mit drei bis fünf Schritten: Achse und Motor, Übersetzung, Trägheitsverhältnis, schwingende Riemen,
Ruck und Shaper, Vorsteuerung, Singularität, warum parallel schnell ist, Lose, und warum ein Motor warm wird. Jeder Schritt fährt die
echte Simulation an einer der Maschinen, färbt die Teile, um die es geht, cyan und zeigt die Werte, von denen er spricht; der letzte
Schritt ist eine kleine Aufgabe mit einem Schieber. Die eigene Maschine liegt solange beiseite und ist danach wieder da. Jede Zahl, die
eine Lektion behauptet, rechnet ein Test nach. Eine Lektion ist eine Datei in `lessons/`, ihre Texte stehen in den Sprachdateien der App
(`lesson-<name>-...`).

### Eigenformen, der gefärbte Pfad, die Güte des Arbeitsraums und die Fehlerbänder

**Eigenformen in der Lage** (oben im Reiter Reglereinstellung). „Eigenformen bestimmen“ fragt die Maschine nach ihren Eigenformen in der Lage, in der ihr Sollwert steht, und listet sie auf: Frequenz und Dämpfung, wie die Maschine sie meldet (die der Eingangsformer nimmt; die meisten Maschinen nehmen an, dass der Antrieb den Motor hält, es sind also die Eigenformen bei gehaltener Riemenscheibe), dieselbe Eigenform im linearisierten Modell, woher die Form kommt, und die Arten von Steifigkeit, die mindestens 5 % ihrer Formänderungsenergie tragen (Riemen, Getriebe, Führung, Gestell, Fundament, Glied). Wo die Maschine selbst eine Form gibt (`Machine::mode_shape`, bei den meisten die der niedrigsten Eigenform), wird diese gezeigt; für jede andere ist die Form der Eigenvektor des Problems kleiner Bewegungen des elastischen Modells in dieser Lage: Die Gleichungen der Maschine werden in Ruhe durch zentrale Differenzen abgeleitet, ihre Momente gehalten, ihre Getriebe im Eingriff (ohne Spiel, Lose und Hysterese: In Ruhe steht ein Getriebe in seinem Spiel, mit nichts verbunden), auf ihrem K1 (ein von einem Gewicht verdrehtes Getriebe steht auf K2 oder K3: Die niedrigste Eigenform des Sechsachsarms käme bei 9,1 Hz statt der gemeldeten 7,1 heraus) und ohne Reibung, wie die gemeldeten Eigenformen sie haben, mit gehaltenen Rotoren (die Zustände, die Winkel oder Drehzahl eines Motors bewegen, bleiben in Ruhe) oder, bei den zwei Massen eines einzelnen Gelenks, mit freien. Welche seiner Eigenformen die gemeldete ist, sagt die Form, nicht die Frequenz: Die inverse Iteration beginnt mit der Form, mit der die Maschine selbst rechnet (`Machine::mode_shapes`), und die gefundene Eigenform zählt, wenn mindestens 90 % ihrer kinetischen Energie in dieser Form stecken (das mit den Massen gewichtete Modal Assurance Criterion über die Koordinaten, die beide haben; bei den mitgelieferten Maschinen mindestens 94 %), wenn sie überhaupt schwingt (die Steigung einer Reibung in Ruhe dämpft nur) und wenn ihre Frequenz höchstens 5 % von der gemeldeten abweicht. Ihre eigene Frequenz und Dämpfung stehen in der Spalte „Linearisiert“. „Keine innerhalb 5 %“ dort heißt, dass das linearisierte Modell bei dieser Frequenz keine solche Eigenform hat; gezeigt wird dann die Form, mit der die Maschine selbst rechnet. Bei den mitgelieferten Maschinen ist das die Drehung des H4-Werkzeugs auf der Feder seiner Übersetzung (76,46 Hz), eine Eigenform dieses Teils allein bei gehaltenem Schlitten, während das Werkzeug im ruhenden Modell im Spiel der Übersetzung steht. Der Wickler und der Brückenkran geben ihre Eigenformen ohne Form an; nur diese werden nach der Frequenz zugeordnet. Die Anteile der Steifigkeiten kommen aus der gemeldeten Frequenz: Die Steifigkeiten einer Art in der Konfiguration werden um 10 % steifer gemacht, und der Anteil ist das Doppelte der Änderung von ln f über ln 1,1 (Rayleigh); sie ergeben zusammen 1, wo jede Steifigkeit, in der die Eigenform lebt, eine dieser Arten ist. „Zeigen“ lässt diese Eigenform in der 3D-Ansicht schwingen, mit einer Schwingung je Sekunde und so groß, wie der Überhöhungsregler sagt, die Frequenz am Werkzeug; nochmals „Zeigen“ geht zur eigenen Eigenform der Maschine zurück. An der einzelnen Riemenachse kommt die Zwei-Massen-Eigenform (Schlitten gegen Riemenscheibe und Rotor) mit der Frequenz und dem Verhältnis der Ausschläge von Motor und Schlitten der Handrechnung dreier Massen an zwei Federn heraus (`the_belt_axis_two_mass_mode_has_the_hand_calculated_shape`). Dasselbe als CSV: `sim-cli modes MASCHINE --shapes` schreibt je Eigenform gemeldete und linearisierte Frequenz und Dämpfung, die Herkunft der Form (`machine`, `linearised` oder `none`; linearisierte Frequenz und Dämpfung sind leer, wo jenes Modell keine solche Eigenform hat), die Anteile der Steifigkeiten und die Form, je Zustand Real- und Imaginärteil.

![Die Liste der Eigenformen am T-Portal, die zweite schwingend](../images/app-modes.png)

**Der Pfad, gefärbt nach dem, was auf ihm geschah** (Reiter Bahn, unter der Darstellung des geplanten Pfads). Nach „Planen, fahren und analysieren“ färbt „Pfad gefärbt nach“ den Pfad, den die Analyse gefahren hat, in der 3D-Ansicht entlang seiner Länge, einmal je Millisekunde an der Stelle des Werkzeugs: nach dem Bahnfehler (dem Abstand zur Bahn, den die Analyse gemessen hat, den Werten von `path_error_series`), dem Lagefehler des Werkzeugs (zu dort, wo der Plan in diesem Augenblick steht, [wie definiert](modellreferenz.md#lagefehler-des-werkzeugs)), der Geschwindigkeit, der Auslastung jedes Motors (sein Moment über dem, was sein Antrieb bei dieser Drehzahl gibt, 100 % auf der Kennlinie) oder der höchsten Riemenzugkraft. Die Skala zeigt den kleinsten und den größten Wert entlang des Pfads, der schlechteste Punkt ist in der Ansicht rot markiert, und sein Knopf liest dort jede Größe aus; der Regler „Entlang des Pfads“ oder ein Klick auf den Pfad in der 3D-Ansicht liest sie an jedem anderen Punkt aus, cyan markiert. „nichts“ zeichnet geplanten und gefahrenen Pfad wie bisher als zwei einfache Linien.

![Der Eckpfad am T-Portal, gefärbt nach seinem Bahnfehler, der schlechteste Punkt ausgelesen](../images/app-coloured-path.png)

**Arbeitsraumkarte nach Beschleunigung** (Reiter Bahn). Die Karte, für jede Maschine, die die Konditionszahl ihrer Kinematik angibt (die Deltas, der parallele SCARA, die Arme im Werkzeugraum, der Hexapod, die Seilroboter; das Linear-Delta seit dem 15. November 2026), wird nach der Konditionszahl oder nach der größten Beschleunigung gefärbt, die die Motoren dem Werkzeug dort in der ungünstigsten Richtung geben können: Mit T = A a + g den Motormomenten des starren Modells hält Motor k |g_k| + |A_k . d| a, geteilt durch das, was sein Getriebe weitergibt, bis zum höchsten Moment, das er und sein Antrieb geben, die Beschleunigung in jeder Richtung ist also das kleinste (T_Spitze,k - |g_k|) / |A_k| (das Gewicht wird gehalten). Dunkel, wo die Maschine am besten ist, hell, wo am schlechtesten, für beide. Der Zeiger zeigt beide Zahlen. `sim-cli workspace MASCHINE [--z V] [--points N]` schreibt die Karte als CSV: die ersten beiden Achsen, Konditionszahl, ob die Maschine dorthin fährt, Beschleunigung in m/s². `--report DATEI.pdf` (oder .html) schreibt den erreichten Anteil des Verfahrbereichs, die schlechteste Konditionszahl und die kleinste Beschleunigung; in Python ist es `workspace`, über MCP `workspace_map`. Der Schnitt liegt bei `--z`, dem Wert der dritten Achse in ihrer Einheit (ein `--z` außerhalb ihres Bereichs wird abgewiesen), auf dem Fehlerkanal genannt (`Arbeitsraumkarte: der Schnitt bei ry = 0.0000 rad` am Tripod). Die beiden Spalten tragen die Kennungen der Achsen, mit der Einheit, wo sie nicht m ist: `x,y` an einer Maschine, die ihr Werkzeug in x, y und z bewegt, `z,rx_rad` am Tripod, dessen Karte seine Höhe über einer Neigung ist (vor dem 13. Dezember 2026 hießen diese Spalten x und y, und `--z` war eine Höhe). Die übrigen Achsen der Karte (nach den ersten drei) stehen in der Mitte ihres Bereichs, wie in der App (`shapes::slice_pose`). In der Mitte des Linear-Deltas sind beide Zahlen die der Handrechnung (`the_workspace_map_has_the_hand_calculated_condition_and_acceleration_at_the_linear_deltas_centre`).

![Die Arbeitsraumkarte des Linear-Deltas nach der Beschleunigung in der ungünstigsten Richtung](../images/app-workspace-acceleration.png)

**Fehlerbänder in den Verläufen** (Reiter Analyse, unter der Tabelle der Bänder). „Grenzen rechnen“ rechnet den Zyklus mit jedem begrenzten Wert an seiner unteren und an seiner oberen Grenze, einen nach dem anderen (wie `verdicts --bands`; eine Grenze, deren unterer Wert ihr oberer ist, rechnet nichts), behält Moment und Schleppfehler jedes Motors und die Zugkraft jedes Riemenabschnitts und zeichnet je Signal die Hülle dieser Läufe, vom kleinsten zum größten Wert in jeder Millisekunde, als graues Band unter dem nominalen Verlauf. Ihre Arbeitspunkte erscheinen als graue Wolke unter denen des Zyklus in den Kennlinien. Die Bänder sind die der Grenzen einzeln, nicht die der Stichproben (`--samples`).

![Moment, Schleppfehler und Riemenzugkraft der Einzelachse mit der Hülle ihrer Grenzläufe](../images/app-bands.png)

Das rechte Bedienfeld rollt als Ganzes, und jeder seiner Teile (Oszilloskope, Konfigurationsdatei, Analyse, Effekt-Ansichten, Motorsuche, Bahn, Aufzeichnung, Frequenzgang der Mechanik, Reglereinstellung) lässt sich unter seiner Überschrift einklappen. Ein Teil klappt von selbst auf, wenn sein Ergebnis eintrifft. Die Tabellen sind für die Standardbreite des Bedienfelds ausgelegt: Lange Namen brechen um, und Zahlen haben vier Stellen.

Die Schaltflächen dieser Teile rechnen im Hintergrund mit eigenen Simulationen, und zwar mit der Konfiguration, wie sie in diesem Augenblick ist; solange steht ein Wartezeichen an Stelle der Schaltfläche, dazu ein Balken der erledigten von den geplanten Läufen (er wächst, wenn die Arbeit mehr plant) und eine Schaltfläche „Abbrechen“. Das Abbrechen beendet die Arbeit innerhalb der Zeit der schon begonnenen Läufe (ein einzelner Simulationslauf wird nicht unterbrochen, auch nicht ein Kandidat der Motorsuche oder des Kinematikvergleichs), sagt das in der Meldungsleiste und lässt die früheren Ergebnisse, wie sie waren. Das Wechseln der Maschine und das Öffnen einer anderen Konfigurations- oder Maschinendatei brechen die laufenden Arbeiten genauso ab; eine Änderung eines Parameters nicht, denn das Ergebnis wird weiter gezeigt, als „für eine frühere Konfiguration berechnet“ gekennzeichnet. Eine Zyklusanalyse oder ein Lauf der Prüfungen mit Bändern, der einen nicht endlichen Wert hinterlässt (der Regelkreis ist instabil oder läuft auseinander, oder eine Wicklung wird ohne Ende heißer), sagt das einmal in der Meldungsleiste. Die laufende Maschine wird nicht gestört. Ein Ergebnis wird nicht neu berechnet, wenn sich danach ein Parameter ändert. Es wird stattdessen als „für eine frühere Konfiguration berechnet“ gekennzeichnet, und nichts davon wird in die geänderte Konfiguration übernommen: „Diese Einstellungen übernehmen“, „Einsetzen“ und das Fahren einer geplanten Bahn antworten dann mit einer Meldung (die Änderung zurücknehmen oder neu berechnen). Einen Motor mit „Einsetzen“ zu benennen macht die Suche, aus der er stammt, nicht ungültig; danach lässt sich eine andere Zeile versuchen. Eine Achse der Achssuche zu benennen schon, denn sonst lief die Suche auf der eigenen Achse der Konfiguration.

Eine Datei, die fehlt oder nicht lesbar ist, eine nicht lesbare Zeile darin, eine Netzspannung, die der Katalog nicht hat, und eine Suche, die keinen Motor findet oder kein Getriebe der Baureihe, das an einen passt, werden unter „Meldungen“ beantwortet. Ebenso eine Bahn, die die Maschine nicht fahren kann, weil sie sich seit dem Planen bewegt hat oder in Bewegung ist.

Ein Antrieb, der wegen Überspannung im Zwischenkreis abschaltet, wird unter „Meldungen“ genannt, einmal je Abschaltung, für die laufende Maschine und für einen analysierten Zyklus oder eine analysierte Bahn. „Antriebe freigeben“ bringt die Antriebe zurück.

Was die laufende Maschine mit einer Änderung tut:

- Eine geänderte Getriebeübersetzung (`gearbox.ratio`) oder ein geänderter Scheibenradius (`geometry.pulley_radius_m`) baut den Zustand der Maschine an der Pose und mit der Geschwindigkeit des Werkzeugs neu auf, mit Riemen und Getriebe so, wie sie dort in Ruhe sind. Die Riemenkräfte bleiben bis auf einige Prozent, wie sie waren. Der Linear-Delta behält stattdessen die Dehnung seiner Riemen, das Moment seiner Kupplungen und die Reibung seiner Führungen, wie sie waren: in Fahrt tragen seine Riemen 34 N mehr als in Ruhe. So halten es bei geänderter Übersetzung auch die Arme, die Schlitten und die übrigen Maschinen aus angetriebenen Gelenken: Die Verdrehung ihrer Getriebe, die Neigung eines Mastes und die Biegung der Glieder bleiben, wie sie sind, und nur die Motoren nehmen den neuen Winkel an (der Mast des Regalbediengeräts, unterwegs senkrecht gestellt, schwang neu um 0,43 mm).
- Eine Änderung am Input Shaper (sein Schalter, die Frequenz, der Dämpfungsgrad oder „Input Shaper folgt der Pose“) wird übernommen, sobald die geplante Bewegung das nächste Mal steht. So springt der Sollwert nicht. Ein Zyklus ohne Verweilzeit und ohne Greiferwechsel steht nie; dort wartet die Änderung auf „Nach Segment anhalten“.
- Ein Zyklus, der im Lauf Segmente verliert, läuft in den Segmenten weiter, die er hat.

Meldungen: Eine Meldung, die nur die letzte wiederholt, wird nicht hinzugefügt. Endet die Simulation oder eine Berechnung im Hintergrund unerwartet, sagt das eine Meldung; die Maschine erneut zu wählen startet die Simulation neu. Steht das Fenster länger als zehn Sekunden simulierter Zeit, verlieren die Oszilloskope die Werte davor.

Grenzen bei dieser Aufgabe:

- Die App startet mit der Standardkonfiguration der Maschine; eine andere, etwa die Konfiguration der EXCT-30 `crates/machine-t-gantry/exct-30.toml`, wird unter „Konfigurationsdatei“ geöffnet. Werte werden mit `--set` beim Start oder im Parameterfeld geändert.
- Eine Zahl eines benannten Bauteils, die im Parameterfeld geändert wird, wird wieder überschrieben.
- Nicht in der App, nur auf der Befehlszeile: eine Empfindlichkeitsrechnung über Tabellen ohne `[bounds]`.
- Die Tabelle der Motorsuche zeigt nur die knappste Prüfung; Spitzenmoment und Übertemperatur der Wicklung eines Kandidaten stehen in `sim-cli search` oder nach „Einsetzen“ in der Zyklusanalyse.
- Dateinamen von Bahnen, Aufzeichnungen und gemessenen Frequenzgängen werden eingetippt; nur die Konfigurationsdatei hat einen Dateidialog. Ein relativer Name gilt ab dem Verzeichnis, in dem die App gestartet wurde.
- Die Linien der geplanten und der gefahrenen Bahn in der 3D-Ansicht hat kein Mensch am Bildschirm geprüft.
- Eine Bahn wird von dort analysiert, wo die Maschine steht, wenn die Schaltfläche gedrückt wird. Eine Maschine, die dann in Bewegung ist, lehnt das Fahren ab.
- Der Basis-Zeitschritt `sim.dt_s` lässt sich im laufenden Betrieb nicht ändern.
- Die Mausbedienung hat kein Mensch geprüft. Bildschirmfotos des Fensters in beiden Sprachen wurden geprüft.
- Nur für den Desktop.

## Ein Ergebnis prüfen und reproduzieren

```text
sim-cli inventory single-axis --out inputs.csv
sim-cli verdicts single-axis --evidence checks.toml --out checks.csv
sim-cli numerics single-axis --converge 0.01 --out convergence.csv
sim-cli uncertainty single-axis --sigma drive.kv_1_s=0.01 --sigma drive.velocity_kp_nm_s_rad=0.00001 --correlation drive.kv_1_s,drive.velocity_kp_nm_s_rad=-0.5
sim-cli analyze single-axis --balance balance.csv
sim-cli report single-axis --numerics --out study.pdf
sim-cli faults single-axis --campaign --category 1
sim-cli stop single-axis --gear-envelope --points 8
sim-cli margins t-gantry --corners belt.damping_n_s_m,belt.stiffness_ea_n,gearbox.stiffness_nm_rad
```

Die App zeichnet die Zykluskurve während der Lastberechnung auf. Bei wiederholten Bewegungen zeigt sie den zweiten Durchlauf mit etwa 1 ms Abtastabstand. Für die thermisch eingeschwungenen Prüfwerte können weitere Durchläufe nötig sein. Bei einer konfigurierten Bahn zeigt sie deren Verlauf samt abschließender Ruhezeit. Bei abgeschaltetem Antrieb bleiben die diagnostischen Spitzen erhalten. Die App speichert keinen abgebrochenen Zyklus.

* `inventory` zeigt nach der Katalogauflösung einzelne Zahlen und Schalter einschließlich Listenindizes. Die Kennzeichnung einer Liste gilt für alle Elemente. Die Spalten `low` und `high` enthalten die hinterlegten Grenzen einzelner Eingaben. Auch ein Wert darin kann falsch sein. Für den Quellbestand im Arbeitsverzeichnis `cargo run -p sim-components --example source_inventory > inputs.jsonl` ausführen. Die Datei enthält Zahlenwerte, Anmerkungen, zu prüfende Codezeilen und das gepflegte Verzeichnis der Annahmen. Die Codetreffer müssen fachlich eingeordnet werden.
* `verdicts --evidence checks.toml` schaltet `--numerics` automatisch ein. Die Datei enthält jedes nominale Ergebnis mit voller Genauigkeit, Einheit, Grenzwertherkunft, Anmerkungen und numerischem Fehler sowie die Eingabequellen, abgeschaltete Effekte und Gründe für fehlende Prüfungen. `failed` hat Vorrang vor `open`. Beides führt zu Code 1. Eine leere Prüfung, eine fehlende anwendbare Prüfung oder ein unentschiedenes Ergebnis bleibt offen. `model_pass` gilt für das Modell und die ausgeführten Prüfungen. Die Bestätigung durch Messungen bleibt gesondert erforderlich. `--bands` ergänzt die Bereiche über Einzelgrenzen oder Stichproben. Der numerische Fehler gilt nur für den Nennlauf. `--worst` erfordert einen eigenen Aufruf. Mit `bundle` lassen sich die Eingabedateien archivieren.
* `numerics --converge 0.01` belässt die Reglertakte und halbiert den Integrationsschritt für Mechanik und Elektrik. Das Verfahren vergleicht drei aufeinanderfolgende Stufen, prüft zusätzlich die Auswertung jeder zweiten Probe und gibt den feinsten Lauf aus. Es endet bei einer Fehlerschätzung von höchstens 1 % je Ergebnis und eindeutiger Grenzwertentscheidung. Bei null muss der absolute Fehler null sein. Höchstens fünf Halbierungen und 1000 Teilschritte sind möglich. Eine offene Zeile führt zu Status 1. Die Richardson-Extrapolation setzt eine konsistente Ordnung nahe vier voraus. Die alternativ verwendete Streuung der Läufe und die Untergrenze für den Geber sind empirische Anhaltspunkte.
* `uncertainty` erwartet vorgegebene Standardabweichungen in den Einheiten der Schlüssel. Die Zahlen oben dienen nur als Beispiel. Fehlende Korrelationen sind null. Aus der Korrelationsmatrix R und den vorzeichenbehafteten Änderungen g je Standardabweichung folgt die Standardunsicherheit √(gᵀRg). Widersprüchliche Matrizen werden abgewiesen. Jede Spalte nutzt die zentrale Differenz bei einer halben Standardabweichung. `slope_change` zeigt den Unterschied zur Differenz bei einer ganzen Standardabweichung, `curvature` die Verschiebung des Mittelpunkts. Bei Sprüngen, Kontaktwechseln und fast verschwindender Steigung kann die Näherung unzuverlässig sein. Zusätzlich eine Parameterreihe rechnen. Fehlende Antworten bleiben offen.
* `--balance` zeigt Energiereste, Impuls- und Drehimpulsänderungen und den aus äußeren Kräften und Schwerkraft abgeleiteten Impuls auf das Auflager. Bezugspunkt ist der Maschinenursprung. Bei Massenaustausch oder nachgiebiger Basis entfällt die Auswertung für das feste Auflager. Der Rest des ersten Massenmoments vergleicht ∫p dt mit der Änderung von ∑mr. Weder der Auflagerimpuls noch ein kleiner Rest validiert die reale Maschine unabhängig.
* `faults --campaign` simuliert Bremsen, ausgewählte Geber- und Sensorfehler sowie Busfehler einzeln mit voller Stärke ab Start. Die intermittierende SPS wechselt zwischen gleich langen Phasen mit langsamer und normaler Verarbeitung. Der Telegrammjitter folgt der Konfiguration. Die Ausgabe enthält auch abgewiesene Fälle. `stop --gear-envelope` prüft alle drei Stoppkategorien an Geschwindigkeits- und Energiemaxima sowie auf dem angegebenen Raster. `--bands` ergänzt Einzelgrenzen, `--corners` gemeinsame Eckpunkte von zwei bis sechs gewählten Parametern. Höchstes beobachtetes Drehmoment und kleinste Reserve können in verschiedenen Läufen auftreten. Fehlende Notfallgrenzen bleiben offen.
* `margins --corners` prüft die Einzelgrenzen, gewählten Eckpunkte, Posen und Lastzustände mit konfigurierter und abgeschalteter Reibung. `tune --bands` prüft die Verstärkungen nach der nominellen Suche und senkt sie bei Bedarf. `tune --corners` ergänzt die gemeinsamen Eckpunkte. Die Aussage gilt für die untersuchten Zustände. Zum reproduzierbaren Archivieren `bundle` nutzen und das Archiv mit `rerun` prüfen. Für eine begrenzte automatische Parallelisierung vor dem Prozessstart `SIM_ANALYSIS_THREADS` auf eine positive ganze Zahl setzen. Die Desktop-App legt ihr eigenes Limit fest.

### Fräsen: Kraft, Leistung und Rattern

`sim-cli milling --study examples/milling/slot-7075.toml --chart chart.csv`

sagt, was ein Schnitt der Spindel abverlangt und ab welcher Tiefe er rattert. Die Studiendatei nennt das Werkzeug, den
Schnitt, die Kraftbeiwerte des Werkstoffs (als Ktc und Kte oder als kc1.1 und mc nach Kienzle) und den Frequenzgang der
Werkzeugspitze entlang des Vorschubs (x) und quer dazu (y): Moden oder eine CSV-Datei aus einem Impulshammerversuch mit
den Spalten `frequency_hz,real_m_n,imaginary_m_n`. Kein Werkstoffwert ist eingebaut, und jeder braucht seine Quelle.

- `mean_force_along`, `mean_force_across`, `peak_force`, `mean_torque`, `peak_torque`, `power`, `removal`: der Schnitt mit
  einem Werkzeug, das nicht schwingt. Mit `torque_nm` und `power_w` in `[spindle]` werden das größte Moment und die
  Leistung beurteilt.
- `depth` gegen ihre Grenze mit gemittelten Beiwerten (Altintas und Budak) und `depth_in_time` gegen die Grenze, die in
  der Zeit gerechnet ist, Zahn für Zahn. Bei einer Nut stimmen beide überein. Bei einem schmalen Schnitt gilt die zweite:
  Der ersten entgeht das Rattern, das sich mit jedem zweiten Zahn wiederholt. Eine zu große Tiefe macht den Exit-Code 1.
- `best_speed` und `depth_limit_there`: die Drehzahl der Karte, die ohne Rattern am meisten abträgt.
- `--chart` schreibt die Grenze für jede Drehzahl aus `[chart]`.

Mit einer Maschine und `--along` oder `--across` kommt zum Frequenzgang der Spitze hinzu, wie diese Maschine an ihrem
Werkzeug mit geschlossenen Regelkreisen nachgibt:

`sim-cli milling t-gantry --study cut.toml --along x`

Das zählt, wo die eigenen Moden der Maschine nahe der Zahneingriffsfrequenz liegen, also bei einem Roboter oder einem
leichten Portal mit langsamer Spindel; die Moden eines kleinen Fräsers um 4 kHz merken nichts davon. `depth_in_time`
braucht nur Moden und entfällt dann. Der Zyklus der Maschine unter der Schnittkraft ist eine andere Frage: Dafür die
mittlere Kraft in ihre Tabelle `[process]` eintragen.

Gemessen verglichen (nichts angepasst): eine Nut in 7075-T651, kleinste Grenztiefe gerechnet 0,38 mm, gemessen 0,30 mm,
Ratterfrequenz auf 2,6 % ([Validierung](validierung.md#fräsen)). Einen Abstand dieser Größe einhalten. Nicht im Modell:
dass sich die Moden der Spindel mit ihrer Drehzahl ändern (die stabilen Bereiche jener Messung liegen bei 2 bis 5 %
kleineren Drehzahlen) und das Reiben der Freifläche, das langsame Schnitte beruhigt.

### Bauteilrechnungen mit Zykluswerten

`sim-cli component single-axis --study examples/component-study.toml --out parts.csv`
berechnet den eingestellten Zyklus und anschließend die 17 Bauteilfälle im [Rechenbeispiel](../../examples/component-study.toml).
Jede benötigte Tabelle lässt sich einzeln übernehmen. Sie braucht eine eindeutige `id`, das `model`, eine Angabe
`source` zu Versuch, Zeichnung oder Datenblatt und alle Eingangsgrößen in den angegebenen Einheiten. Die Zahlen
im Beispiel sind für Handrechnungen gewählt. Doppelte Kennungen, fehlende oder unbekannte Felder, falsche
Signaleinheiten und nicht endliche Ergebnisse brechen die Rechnung ab.

Anstelle einer Zahl kann in Anführungszeichen eine Zyklusgröße stehen. Verfügbar sind `cycle.duration` (s),
`belt.min`, `belt.max`, `bearing.peak` (N, sofern ermittelt) und `motor.0.peak`, `motor.0.rms`, `motor.0.speed`
(N m und rad/s, beim Linearmotor N und m/s). Die Motornummer beginnt bei null. Dazu kommen mit demselben Präfix
`current` (Effektivwert in A), `winding_rise`, `housing_rise` (K), `energy_in` und `regenerated` (J).
Bei Nullwerten die Verfügbarkeit und die aktiven Effekte prüfen. Jede CSV-Zeile nennt aufgelöste Eingaben, Quelle,
SI-Einheit, Formel und den Status `unvalidated` für eine ausstehende Validierung.
`sim-cli bundle result component single-axis --study examples/component-study.toml --out parts.csv` archiviert den
Lauf. `sim-cli rerun result` wiederholt ihn und vergleicht die Zahlenwerte.

| Modell | Gültigkeitsbereich |
| --- | --- |
| cantilever | Gleichförmiger Kragträger mit kleinen Verformungen. Statische Endkraft und Endmoment, bis zu 32 Biegemoden und Torsionsmoden einer Rundwelle. Eigenform am gewählten Ort relativ zum freien Ende. Ohne Endträgheit und Schubverformung. |
| span | Momentane Spannung und Eigenfrequenzen eines gelenkig gelagerten Trums mit Biegesteifigkeit. Masse je aktueller Länge. Keine Frequenzangabe bei schlaffem Trum. |
| rotor | Moment durch Präzession eines starren Rotors und entsprechendes Lagerkräftepaar. |
| friction, grip | Haftgrenze, Gleitreibung mit Stribeck-Kennlinie oder Schlupf nach Lastsprung. Positive Relativbeschleunigung treibt in positive Richtung. Verfolgung bis zur Greiferkante. |
| mesh | Harmonisch veränderliche Steifigkeit bei vorgegebener Eingriffsphase, Flankenspiel, Leistung durch Steifigkeitsänderung und Hysteresefläche eines parallelen Feder-Reibglieds bei symmetrischer Verdrehung. |
| bearing, electric | Verlustanteile im angegebenen Betriebspunkt. Viskose Lagerreibung mit Referenzmoment. Elektrische Verluste mit Ersatzwiderständen für die gewählte Stromdefinition, konstantem Fluss und Energie je Schaltvorgang. |
| ball_bearing | Roll-, Gleit- und Dichtungsreibung nach dem veröffentlichten SKF-Modell aus Baureihe, Größe, Lasten, Drehzahl und Fett. Rillenkugellager (`series` etwa "60", "62", "63", "618") und einreihige Schrägkugellager ("72B", "73B", "72AC", "73AC", "angular"). `seals` ist "none", "RSL", "RSH" oder "RS1" (beidseitig). Nur für Fett oder Öl-Luft, ohne Planschverluste im Ölbad. `radial_n` und `axial_n` wirken auf dieses eine Lager. |
| guide | Verschiebewiderstand einer Profilschienenführung, μW der Hersteller plus Dichtungen der Wagen. Der Katalog nennt die Dichtungsreibung (`seal_drag_n` in den Führungstabellen). Unter einem Zehntel der statischen Tragzahl überwiegt das Fett gegenüber μW. |
| tooth_mesh | Lastabhängiger Verlust eines Evolventenpaars (`mate = "wheel"`) oder eines Ritzels auf seiner Zahnstange (`mate = "rack"`): Verlustfaktor nach Ohlendorf mal Reibungszahl nach Schlenk. Ohne Lager, Dichtungen und Planschen. |
| thermal_pair | Zwei nach außen isolierte Körper mit konstanten Wärmekapazitäten und konstantem Leitwert. Linearer E-Modul und lineare Ausdehnung nur im angegebenen Temperaturintervall. |
| gas, oil | Geschlossene polytrope Gasfüllung und lokale Dynamik einer Hydraulikkammer mit Gasanteil und Leckage. Absolutdrücke. Keine Ergebnisse unter dem angegebenen Dampfdruck. |
| stop | Konstante Beschleunigung bis zum Aufprall, dann freie Kompression von Feder und Dämpfer. Trennung bei Kraft null. Keine Rückprallangabe bei ausgeschöpftem Hub. |
| fit, wear | Ungünstigste radiale Passung mit symmetrischen Maßgrenzen und Verkippung. Gleichmäßiger Archard-Verschleiß und ein Schädigungsanteil bei konstanter Amplitude auf der eingegebenen Potenzkurve. |

Die Zusatzrechnungen wirken nicht auf den Maschinenlauf zurück. Eine berechnete Reibung kommt über das eigene Feld der
Konfiguration in die Maschine, etwa `slide.friction_coulomb_n` oder `rack.efficiency`, mit der Studie als Quelle. Getrennt ermittelte Spitzenwerte müssen nicht
gleichzeitig auftreten. Für Spannungsbereich, Verschleißparameter, Gültigkeit der Materialgesetze und Zuordnung der
Bauteile werden unabhängige Nachweise benötigt.

### Varianten und Ursachen vergleichen

~~~text
sim-cli search single-axis --series 1FK2104 --alternatives shortlist.csv --out candidates.csv
sim-cli from-cad assembly.step --mates-m 0.0001 --out fits.csv
sim-cli project history examples/project --out history.csv
sim-cli why single-axis --set mass.payload_kg=30 --responses trials.csv --out cycle.csv
~~~

* `--alternatives` wählt aus den bestandenen Konfigurationen mit vollständigen Zielgrößen die Pareto-Front nach Einbaumasse, Zyklusenergie und Zykluszeit. Mit `--prices DATEI` zählt auch der Preis und unvollständig bepreiste Varianten entfallen. Die letzte Kennzahl ist der größte normierte Abstand zum jeweils besten Einzelwert. Vor der Auswahl die Schätzwerte und die vollständige Tabelle prüfen.
* `--mates-m` gibt die Suchtoleranz in Metern an. Die vorgeschlagenen Wellen und Bohrungen lassen sich im CAD-Reiter anwählen. Überdeckung und Radialspiel sind geometrische Hinweise. Auch eine feste Verbindung kann so aussehen. Bei geänderter Geometrie fragt die App vor dem Verwerfen der Zuordnungen nach. STEP-Einheiten und die Quadernäherung bei offenen Körpern prüfen.
* `history ORDNER [BASIS]` vergleicht die aktuell wirksamen Parameter mit der angegebenen oder der ersten Variante. Ein leeres Feld bedeutet, dass der Eintrag fehlt. Das Änderungsprotokoll folgt separat in Dateireihenfolge. Frühere Dateistände werden daraus nicht rekonstruiert. Die App zeigt Unterschiede unter der Variantentabelle. Fehlende Kennwerte und separate Stoppnachweise können das Urteil offen lassen. Bei offenen Anforderungen gilt ein Angebot nicht als bestanden.
* `--responses` vergleicht dieselbe verletzte Prüfung am selben Motor in abgeschlossenen Einzelversuchen. Beide Grenzwerte, die einzelne Prüfung und das Zyklusergebnis beachten. Im Beispiel mit 30 kg wird ein Riemenabschnitt schlaff (`belt-least-tension`), und keine der einzelnen Änderungen, darunter weniger Geschwindigkeit, Beschleunigung oder Ruck, verhindert das. Der Zyklus fällt weiterhin durch. Das zeigt die Wirkung im Modell. Die Ursache eines realen Fehlers ist damit nicht bewiesen.

### Signalvertrag und Prüfansichten

~~~text
sim-cli run single-axis --channels signals.toml --every 16 --time 0.1 --out samples.csv
sim-cli run single-axis --expect-channels signals.toml --every 16 --time 0.1 --out repeat.csv
~~~

Die TOML-Datei hält Signalreihenfolge, Einheiten, Übersetzungsschlüssel, Hash der aufgelösten Konfiguration, Grundschritt, Schrittzahl und Abtastperiode fest. Bei einer Abweichung bricht der zweite Befehl vor dem Öffnen der Ausgabe ab. Index null steht für die Zeit. Die Ausgangsindizes entsprechen den FMI-Wertreferenzen. Bei FMI 2 ist die unabhängige Zeit implizit. Ein Kommunikationsschritt kann mehrere Grundschritte umfassen. Der Vergleich prüft die Schnittstelle. Programmstand, Eingabedateien und Befehle lassen sich mit Herkunftsnachweis und Archiv belegen.

Die folgenden Prüfungen stehen in den erweiterten Ansichtsoptionen.

* **Eingriff** zeigt Drehmarke, Riemenumlenkung und geometrischen Wälzpunkt. Teilstriche setzen eine bekannte Zähnezahl voraus. Die Anzeige ist schematisch. Flankenform und örtliche Kontaktpressung lassen sich daraus nicht ablesen.
* **Kraftfluss** zeigt axiale Spannungen an den Stabenden mit Pfeilpaaren. Zug weist nach außen, Druck nach innen. Kräfte in N und Momente erscheinen über die separate Kraftanzeige. Die Skalen für Wärme und Spannung werden mit steigenden Werten heller. Grau steht für fehlende Modelldaten. Das Energiediagramm zeigt mittlere Leistungen in W über den untersuchten Zyklus einschließlich Rückspeisung. Prozentangaben erfordern positiven Nettobezug.
* **Herausziehen** verschiebt eine Gruppe entlang einer Achse. Eine Bezugslinie markiert die Einbaulage. Bei einer Messung steht die Gruppe wieder dort. Der Schnitt folgt auf Wunsch dem Werkzeug mit vorzeichenbehaftetem Abstand. Das Zusatzbild zeigt denselben Zeitpunkt aus vier wählbaren Richtungen. In der Eigenformansicht lässt sich die Phase festhalten. Der Azimut zählt von +x nach +y und entfällt bei senkrechten Strecken. Netzauflösung und dargestellte Verformung beeinflussen die Messung.

## Wellenlasten, Kraftpfade und numerische Nachweise

Als Ausgangspunkt dient die [Einzelachse](../../crates/machine-single-axis/default.toml).
An eine Kopie das [Lastbeispiel](../../examples/coupling.toml) anhängen und als
`axis-load.toml` speichern. Das Beispiel verwendet synthetische Parameter. Für eine reale
Last zuerst Geometrie, Material, Lagerung, Anregung, Einsatzprofil und Temperaturbereich
prüfen. Eine bereits in der Maschine enthaltene Last würde doppelt zählen.

```sh
sim-cli inventory single-axis --config axis-load.toml --missing
sim-cli run single-axis --config axis-load.toml --cycle --time 0.1 --channels channels.toml --out trace.csv
sim-cli verdicts single-axis --config axis-load.toml --evidence checks.toml
```

- Mit `--errors errors.csv` jeden ausgegebenen Signalwert zu seinem Zeitpunkt beim eingestellten Schritt und bei drei festen Auflösungen vergleichen. Das erfasst den Einfluss der Integration. Spitzen zwischen den Abtastpunkten und Modellfehler bleiben offen.
- `inventory --missing` vergleicht Zahlen mit der registrierten Vorlage einschließlich
  optionaler Beispiele. Es liest auch unvollständige Dateien. Ein Vergleich ohne Befund
  sagt für sich genommen nichts darüber aus, ob das Modell alle relevanten Effekte enthält.
  Der Modellaufbau prüft die Pflichtparameter der Effekte.
- Für jedes dokumentierte Kalibrierintervall eine Tabelle `[[validity]]` mit `path`,
  einschließlich geltenden Grenzen `min` und `max` und einer Quellenangabe `source`
  ergänzen. Es gelten die Einheiten der Konfiguration. Diese Grenzen beschreiben die Gültigkeit.
  Die Intervalle in `[bounds]` beschreiben die Eingabestreuung. Ein aufgelöster Wert außerhalb
  des Gültigkeitsbereichs stoppt den Lauf.
- Jede Tabelle `[[coupling]]` verbindet eine zusätzliche Last mit einem ab null gezählten Motor.
  Erforderlich sind `source`, `motor`, `radius_m` (m/rad, bei einem Linearmotor 1), `mass_kg`,
  `stiffness_n_m` und `damping_ns_m`. Jeder Eintrag unter `[coupling.effects]` hat einen Schalter
  `enabled`. Ungenutzte Elemente können entfallen. Das Reaktionsmoment wirkt in jeder
  Integrationsstufe, auch im Auslauf. Nach Änderungen der Wellenlast oder der Zuordnung eines
  Feldpfads die Maschine neu öffnen. Die Gleichungen stehen in der
  [Modellreferenz](modellreferenz.md#wellenanbauten).
- Ein Anbau beginnt im statischen Gleichgewicht: Ein `alignment.offset_m` oder ein geladener Zylinder
  gibt bei t = 0 keinen Momentensprung.
- `modes` führt die Eigenfrequenzen der Anbauten bei gehaltenen Rotoren auf, `linearise`, `margins`
  und `coupled-margins` haben ihre Zustände, Planung, Vorsteuerung und `capability` ihre Trägheit.
  Die Prüfungen der Bremsen und `safety` zählen die ständige Last eines Zylinders und von `grip.external_n` dazu.
  Reibung, Widerstand und Generator bleiben den Regelkreisen der Antriebe überlassen: Weder die Planung noch die
  Vorsteuerung kennt sie. Die Karten der Beschleunigung und des Arbeitsraums lassen Anbauten weg.
- Die Zeiten von `grip` (`close_s`, `release_s`) zählen ab dem Beginn jedes Zyklusdurchlaufs, auch beim
  Warmlaufen, oder ab dem Beginn einer Bahn. `release_s` muss mindestens `close_s` + 2 `ramp_s` sein. Ein
  Griff, der am Ende seines Durchlaufs noch geschlossen ist, öffnet in `ramp_s`. Mit `carry_over = true` bleibt er bis zu seinem
  `release_s` geschlossen, in den nächsten Durchlauf hinein. Endet ein Durchlauf vor `close_s`, ist das ein Fehler.
- `damage` braucht `specific_sliding`: wie weit die Flanken je abgerolltem Meter gleiten (ohne Einheit,
  0 bis 10; 0 im Wälzpunkt, größer zu Kopf und Fuß hin). `max_wear_m` und `max_damage` sind freiwillige Grenzen
  für Verschleißtiefe und Schadenssumme über `ratings.required_life_h`: `verdicts` beurteilt danach
  `attachment-wear` und `attachment-damage` und führt sie ohne Grenze als nicht beurteilt auf.
- Für die vorzeichenbehaftete Kraft jedes `[[field_path]]` in der App die Axialkräfte einschalten.
  Die Reihenfolge der `parts`, ihre ab null gezählten `indices` und das Seriensignal `force_signal`
  in N angeben. Eine durchgehend gleiche Kraft setzt voraus, dass dazwischen keine Verzweigung,
  Trägheit oder äußere Last wirkt. Die Temperaturansicht unterstützt einen homogenen Stab mit
  isoliertem Mantel, gleichmäßiger Wärmezufuhr pro Meter und zwei absoluten Endtemperaturen in K.
  Die Farbe zeigt die Erhöhung gegenüber `reference_k`. Die Lösung ist eindimensional und stationär
  bei den aktuellen Endtemperaturen. Die gezeichnete Mittellinie bestimmt die Position der
  Abtastpunkte. In die Gleichung geht die konfigurierte Länge ein.
- `coupling.0.valid`, die Nettoarbeit an der Welle und die Energiebilanz des Zyklus prüfen.
  Die Wellenarbeit enthält gespeicherte und weitergegebene Energie. Das erneute Addieren der
  inneren Verluste würde sie doppelt zählen. `coupling.0.stored` und die Verlustsignale schließen die
  eigene Bilanz des Anbaus.
- Steife Teile werden von selbst in feineren Schritten gerechnet, bis zu 256 Teile eines Schritts. Ein
  steiferes wird mit `error-coupled-step` abgelehnt. Ein Lauf, der den Bereich einer Temperatur, eines Drucks, eines Volumens
  oder der Schadenssumme verlässt, Energie aus dem Nichts gewinnt oder auf einen Wert kommt, der keine Zahl ist, hat kein
  Ergebnis: Jeder Befehl endet mit Rückgabewert 2 und nennt den Anbau, den Wert und seinen Bereich. `run`
  behält die Zeilen bis dahin. Die letzten beiden Prüfungen gelten auch für Maschinen ohne Anbau.
  Bei Richtungswechseln, Stößen und steifen Kontakten mit kleinerer Schrittweite wiederholen: Ein stabiler Lauf
  ist noch kein genauer.
- Bei jeder Kennzahl und Prüfung des Nennzyklus `numerical_method` und `sampling_error` neben
  Wert und Einheit lesen. `unchanged` bedeutet gleiche Stichproben. `richardson` verwendet die
  beobachtete Ordnung, `spread` die beobachtete Streuung. Bei `unresolved` erlauben die Läufe
  keine Entscheidung. `not_evaluated` kennzeichnet einen fehlenden Nachweis.
  `run_has_uncertain_inputs` gilt für den gesamten Lauf. Für `empirical_validation` braucht es
  unabhängige Messdaten. Ein numerisch stabiler Wert kann eine andere Maschine beschreiben.

Für wiederholbare CLI-Läufe `bundle` und `rerun` verwenden. Alle Eingaben im Projektverzeichnis
halten. Das Manifest enthält Eingabeprüfsummen und einen Zeitpunkt für datierte Ausgaben. Für
Projekte stehen `check`, `history` und `offer` zur Verfügung. Das Originalarchiv für den Vergleich
gegen Änderungen unabhängig aufbewahren. Für parallele native Analysen `SIM_ANALYSIS_THREADS` je
Prozess und `SIM_ANALYSIS_TOTAL_THREADS` einheitlich für Prozesse im gleichen temporären
Verzeichnis setzen.

Bei STEP-Baugruppen gruppiert `sim-cli from-cad assembly.step --connections-m 0.0001`
Körpervorkommen über mögliche Zylinderpaare und überlappende Gegenflächen. Der kleinste
Körperindex bezeichnet die Gruppe. Die beteiligten Flächen im CAD-Reiter prüfen. Axiale
Anschläge, radiale Überschneidungen und ebene Kontakte bleiben Hypothesen. Vor dem Modellaufbau
Gelenke, Grenzen und Kraftpfade bestätigen. Bei vorzeitigem Suchende meldet das Werkzeug die
unvollständige Auswertung.
