# Erste Auslegung in 10 Minuten

Eine Maschine, eine Änderung, ein Urteil. Die Zahlen unten sind echte Ausgaben von `sim-cli` 1.1.0 vom 13. Dezember 2026
(Einzelachse, ihre Standardkonfiguration). Ändern sich die Konfigurationen, ändern sich die Zahlen; die Schritte nicht.

## 1. Werkzeug wählen

- **Browser, ohne Installation:** die [Seite](https://sparkz400.github.io/KinematicsSimulation/) öffnen. Alles rechnet
  in Ihrem Browser.
- **Kommandozeile:** `sim-cli` aus einem Release ([Installation](installation.md)). Nur sie hat die Motorsuche und den
  Bericht.
- **Desktop-App:** dieselben Schritte mit Fenster; siehe [Benutzerhandbuch](benutzerhandbuch.md).

## 2. Maschine wählen

Im Browser unter „Maschine“ die „Einzelachse“ wählen. Auf der Kommandozeile die Maschinen auflisten:

```text
> sim-cli list
t-gantry	T-gantry
single-axis	Single axis
delta-d3	Delta picker (3 arms)
...
```

Die Einzelachse ist eine Riemenachse: ein Schlitten von 4 kg trägt 2 kg über 0,8 m und zurück, 1 m/s, 10 m/s².

## 3. Nutzlast und Zyklus ändern

Im Browser unter „Parameter“ die Nutzlast ändern (das Feld, dessen Schlüssel beim Zeigen darauf `mass.payload_kg` lautet) und die Grenzgeschwindigkeit
(`axis.x.max_velocity_m_s`). Auf der Kommandozeile ist jede Änderung ein `--set`:

```text
> sim-cli analyze single-axis --set mass.payload_kg=3 --set axis.x.max_velocity_m_s=1.5
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,...
m,1.770000,0.601860,0.260123,375.3250,0.1587,...
```

Eine schnellere Achse: Der Zyklus fällt von 2,2 s auf 1,77 s, das Spitzenmoment steigt auf 0,60 N m.

## 4. Prüfen

Im Browser „Auslegung prüfen“ drücken. Die Zeile daneben zählt die simulierte Maschinenzeit; das T-Portal braucht
etwa 12 s. Auf der Kommandozeile:

```text
> sim-cli verdicts single-axis --set mass.payload_kg=3 --set axis.x.max_velocity_m_s=1.5
check,motor,value,limit,result,unit,source,note
motor-peak,m,0.1588,1.000,ok,1,not-stated,
motor-thermal,m,3.055,100.0,ok,K,not-stated,
motor-s1,m,0.2599,1.270,ok,N m,estimate,
motor-speed,m,375.3,420.0,ok,rad/s,estimate,
...
```

Jetzt 2 m/s:

```text
> sim-cli verdicts single-axis --set mass.payload_kg=3 --set axis.x.max_velocity_m_s=2
...
motor-speed,m,500.2,420.0,FAIL,rad/s,estimate,
```

Der Exit-Code ist 1. Der Motor müsste 500 rad/s drehen; zulässig sind 420.

## 5. Urteile lesen

- **ok / FAIL** (im Browser „ok“ / „NICHT OK“): jede Zeile ist eine Prüfung. `value` ist, was der Zyklus braucht,
  `limit`, was das Teil erlaubt. Die Prüfung besteht, solange der Wert auf der richtigen Seite der Grenze bleibt.
- **Reserve** (Browser): was von der Grenze übrig ist. 0,1 heißt 10 % übrig. Unter 10 % markiert die Seite rot.
- **Schätzwerte:** Manche Grenzen beruhen auf Werten, die die Hersteller nicht veröffentlichen. Die Motorsuche nennt
  sie in ihrer Spalte `estimated` (zum Beispiel `motor-winding-derived;motor-pole-pairs;drive-base-load`). Eine Prüfung auf
  einem Schätzwert verdient mehr Vorsicht als eine auf Katalogdaten.
- **Fehlerbänder:** `--bands` prüft noch einmal mit jedem unsicheren Wert an seiner unteren und oberen Grenze:

```text
> sim-cli verdicts single-axis --set mass.payload_kg=3 --bands
check,motor,value,limit,result,low,high,worst_case,limit_low,limit_high,unit,source,note
motor-peak,m,0.1423,1.000,ok,0.1361,0.1539,ok,1.000,1.000,1,not-stated,
motor-thermal,m,1.910,100.0,ok,1.437,3.193,ok,100.0,100.0,K,not-stated,
...
```

`low` und `high` sind das Band des Werts; `worst_case` sagt, ob die Prüfung auch am schlechten Ende besteht. Der Browser
rechnet keine Bänder.

Ein „–“ in der Lasttabelle des Browsers heißt: Der Effekt dieser Größe ist aus (etwa die Erwärmung des Gehäuses ohne
`effects.motor_thermal_nodes`), nicht 0.

## 6. Motor über die Suche wechseln

Die Suche rechnet jeden Katalogmotor (hier die Siemens 1FK2) mit seinem Antrieb auf dem Zyklus und reiht die bestehenden,
den leichtesten zuerst. Nur auf der Kommandozeile:

```text
> sim-cli search single-axis --set mass.payload_kg=3 --series 1FK2
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,...
,1FK2203-2AK,,6SL3210-5HE10-4UF0,siemens,400v,1.16,1.16,ok,gearbox-radial-load,0.4190,0.5156,...
,1FK2103-2AH,,6SL3210-5HE10-4UF0,siemens,400v,1.18,1.18,ok,gearbox-radial-load,0.4188,0.5162,...
...
```

Die erste Zeile in die Konfiguration übernehmen:

```text
> sim-cli verdicts single-axis --set mass.payload_kg=3 --set 'parts.motor="1FK2203-2AK"' --set 'parts.drive="6SL3210-5HE10-4UF0"'
check,motor,value,limit,result,unit,source,note
motor-peak,m,0.2797,1.000,ok,1,not-stated,
motor-thermal,m,16.22,100.0,ok,K,not-stated,
...
```

Ein Name ist ein TOML-Text und behält darum seine doppelten Anführungszeichen in den einfachen (so in bash und PowerShell 7;
Windows PowerShell 5.1 lässt sie fallen, dort `'parts.motor=\"1FK2203-2AK\"'` schreiben). Im Browser die
Bestellnummer des Motors in das Feld „Motor (Katalog)“ unter
„Parameter“ schreiben.

## 7. Bericht speichern

```text
> sim-cli report single-axis --set mass.payload_kg=3 --out report.html
Report written, every check passes: report.html
```

`--out report.pdf` schreibt ein PDF, `--bands` fügt die Fehlerbänder an. Im Browser speichert „Als CSV speichern“ die
Urteile, „Konfiguration speichern“ die geänderte Konfiguration, „Link zum Teilen kopieren“ einen Link mit Ihren
Änderungen.

## Weiter

- Was eine Prüfung bedeutet und was das Modell weglässt: [Benutzerhandbuch](benutzerhandbuch.md),
  [Validierung](validierung.md).
- Eine eigene Maschine: [Maschinendateien](maschinendateien.md).
