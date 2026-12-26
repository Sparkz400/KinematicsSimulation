# Eine Version installieren

Zu jeder [Version](https://github.com/Sparkz400/KinematicsSimulation/releases) gehören ein Windows-Zip und ein MSI, ein Linux-Tarball und ein .deb (ab der Version nach 1.2.1 für x86-64 und für ARM64), ein macOS-Tarball, FMUs und `SHA256SUMS`. Prüfen Sie eine heruntergeladene Datei mit `sha256sum -c SHA256SUMS --ignore-missing`, und dass der Release-Workflow sie aus dem Tag dieser Version gebaut hat:

```sh
gh attestation verify FILE --repo Sparkz400/KinematicsSimulation --source-ref refs/tags/v<version>
```

(Nicht bei 1.2.0, deren Dateien aus einem Nebenzweig gebaut wurden: Dort `--source-ref` weglassen.) Geprüft wird eine [Sigstore](https://www.sigstore.dev)-Signatur jeder Datei. `attestation.sigstore.json` neben den Dateien ist dasselbe ohne die API von GitHub (`--bundle attestation.sigstore.json`).

Die Programme suchen nie nach einer neuen Version und senden nichts über ihre Nutzung: Behalten Sie die [Versionen](https://github.com/Sparkz400/KinematicsSimulation/releases) im Auge (auf GitHub: Watch, Custom, Releases). Ein neueres MSI oder .deb ersetzt die installierte Version; Einstellungen und Projekte bleiben erhalten.

## Windows

Das MSI installiert für alle Benutzer und braucht Administratorrechte; das Zip läuft aus jedem Ordner. Die Visual-C++-Laufzeit braucht keines von beiden (1.2.0 braucht sie). Die Programme tragen noch kein Authenticode-Zertifikat ([wie das beginnen soll](https://github.com/Sparkz400/KinematicsSimulation/blob/main/docs/development/signing.md), englisch), deshalb kann SmartScreen warnen („Weitere Informationen“, „Trotzdem ausführen“).

## Linux

Das .deb und der Tarball brauchen glibc 2.39 oder neuer: Debian 13, Ubuntu 24.04 und alles, was danach kam. (Das .deb von 1.2.0 lässt sich nur unter Ubuntu 26.04 installieren.) Installieren Sie das .deb mit apt, das die benötigten Bibliotheken mitbringt, und entfernen Sie es ebenso:

```sh
sudo apt install ./kinematics-simulation_<version>_amd64.deb
sudo apt remove kinematics-simulation
```

Auf einem ARM64-Rechner (`uname -m` sagt `aarch64`) nehmen Sie `kinematics-simulation_<version>_arm64.deb` oder `kinematics-simulation-<version>-linux-arm64.tar.gz`; die Versionen bis 1.2.1 haben beides nicht. Die FMUs einer Version enthalten keine Bibliothek für Linux auf ARM64: FMI 2.0 hat einen Ordner für Linux mit 64 Bit, und darin liegt die für x86-64.

## macOS

Ein gemeinsamer Build für Apple Silicon und Intel. Er ist noch weder signiert noch notarisiert, deshalb weigert sich Gatekeeper, ihn zu öffnen, wenn er über einen Browser kam. Nehmen Sie nach dem Entpacken das Quarantäne-Kennzeichen vom Ordner und starten Sie die Programme aus einem Terminal:

```sh
tar -xzf kinematics-simulation-<version>-macos-universal.tar.gz
xattr -dr com.apple.quarantine kinematics-simulation-<version>-macos-universal
kinematics-simulation-<version>-macos-universal/bin/sim-app
```

(Oder, nach der ersten Weigerung, Systemeinstellungen → Datenschutz & Sicherheit → „Dennoch öffnen“ für dieses Programm.) Der macOS-Build entsteht und läuft auf dem macOS-Runner von GitHub; auf einem eigenen Mac haben die Autoren ihn nicht ausprobiert.
