# Installing a release

Deutsche Fassung: [Eine Version installieren](de/installation.md).

Each [release](https://github.com/Sparkz400/KinematicsSimulation/releases) has a Windows zip and MSI, a Linux tarball and .deb (from the version after 1.2.1 on for x86-64 and for ARM64), a macOS tarball, FMUs and `SHA256SUMS`. Check a download with `sha256sum -c SHA256SUMS --ignore-missing`, and that the release workflow built it from the release's own tag:

```sh
gh attestation verify FILE --repo Sparkz400/KinematicsSimulation --source-ref refs/tags/v<version>
```

(Not so for 1.2.0, whose files were built from a side branch: leave `--source-ref` out there.) That is a [Sigstore](https://www.sigstore.dev) signature of every file. `attestation.sigstore.json` beside the files is the same without GitHub's API (`--bundle attestation.sigstore.json`).

The programs never look for a new version or send anything about their use: watch the [releases](https://github.com/Sparkz400/KinematicsSimulation/releases) (on GitHub: Watch, Custom, Releases). A newer MSI or .deb replaces the installed version; settings and projects stay.

## Windows

The MSI installs for all users and needs an administrator; the zip runs from any folder. Neither needs the Visual C++ runtime (1.2.0 does). The programs carry no Authenticode certificate yet ([how that will start](https://github.com/Sparkz400/KinematicsSimulation/blob/main/docs/development/signing.md)), so SmartScreen may warn ("More info", "Run anyway").

## Linux

The .deb and the tarball need glibc 2.39 or newer: Debian 13, Ubuntu 24.04 and what came after them. (The .deb of 1.2.0 installs on Ubuntu 26.04 only.) Install the .deb with apt, which brings the libraries it needs, and remove it the same way:

```sh
sudo apt install ./kinematics-simulation_<version>_amd64.deb
sudo apt remove kinematics-simulation
```

On an ARM64 machine (`uname -m` says `aarch64`) take `kinematics-simulation_<version>_arm64.deb` or `kinematics-simulation-<version>-linux-arm64.tar.gz`; releases up to 1.2.1 have neither. The FMUs of a release have no library for Linux on ARM64: FMI 2.0 has one folder for Linux of 64 bits, and it holds the x86-64 one.

## macOS

One universal build for Apple silicon and Intel. It is neither signed nor notarised yet, so Gatekeeper refuses to open it when it came through a browser; after unpacking, take the quarantine flag off the folder and start the programs from a terminal:

```sh
tar -xzf kinematics-simulation-<version>-macos-universal.tar.gz
xattr -dr com.apple.quarantine kinematics-simulation-<version>-macos-universal
kinematics-simulation-<version>-macos-universal/bin/sim-app
```

(Or, after the first refusal, System Settings → Privacy & Security → "Open Anyway" for that program.) The macOS build is made and tried on GitHub's macOS runner; the authors have not run it on a Mac of their own.

