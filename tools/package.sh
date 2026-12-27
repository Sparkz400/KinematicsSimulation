#!/usr/bin/env sh
# Builds the binaries (Cargo.toml's profile `ship`) and packs them into
# dist/kinematics-simulation-<version>-linux-x64.tar.gz (linux-arm64 on an ARM machine) with README, licences, docs, the three example configs and
# THIRD-PARTY-LICENSES.md (see tools/package.ps1).
# On macOS: kinematics-simulation-<version>-macos-universal.tar.gz, each binary built for arm64 and x86_64 and joined
# with lipo (needs `rustup target add aarch64-apple-darwin x86_64-apple-darwin`),
# signed and notarised where tools/sign_macos.sh finds a certificate.
# Run from anywhere: sh tools/package.sh [build [TRIPLE]|join|sign|pack]. Honours CARGO_TARGET_DIR. One step alone, for the release
# workflow, which signs on a machine that compiled nothing (docs/development/signing.md): build leaves the programs in the
# target folder's ship/, sign signs them there (macOS), pack packs them. Without a word: all of them. On macOS `build
# TRIPLE` builds for one architecture alone, into TRIPLE/ship, and `join` makes one of the two.
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"

version=$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -n 1)
target=${CARGO_TARGET_DIR:-$root/target}
packages="-p sim-app -p sim-cli -p sim-opcua -p sim-fmi"
step=${1:-all}
case "$step" in all | build | join | sign | pack) ;; *) echo "build, join, sign or pack" >&2; exit 2 ;; esac
if [ "$(uname -s)" = Darwin ]; then
  platform=macos-universal
  fmi=libsim_fmi.dylib
else
  case "$(uname -m)" in aarch64 | arm64) platform=linux-arm64 ;; *) platform=linux-x64 ;; esac
  fmi=libsim_fmi.so
fi

if [ "$step" = all ] || [ "$step" = build ]; then
  if [ "$platform" = macos-universal ]; then
    for triple in ${2:-aarch64-apple-darwin x86_64-apple-darwin}; do
      # shellcheck disable=SC2086
      cargo build --profile ship --locked --target "$triple" $packages
    done
  else
    # shellcheck disable=SC2086
    cargo build --profile ship --locked $packages
  fi
fi
if [ "$platform" = macos-universal ] && { [ "$step" = all ] || [ "$step" = join ] || [ "$step$#" = build1 ]; }; then
  mkdir -p "$target/ship"
  for file in sim-app sim-cli sim-opcua $fmi; do
    lipo -create -output "$target/ship/$file" "$target/aarch64-apple-darwin/ship/$file" "$target/x86_64-apple-darwin/ship/$file"
    # The linker signs (ad hoc) for arm64 only: joined with an unsigned x86_64 half the file counts as not signed.
    codesign --force --sign - "$target/ship/$file"
  done
fi
if [ "$platform" = macos-universal ] && { [ "$step" = all ] || [ "$step" = sign ]; }; then
  (cd "$target/ship" && sh "$root/tools/sign_macos.sh" sim-app sim-cli sim-opcua "$fmi")
fi
case "$step" in build | join | sign) exit 0 ;; esac

name="kinematics-simulation-$version-$platform"
stage="$root/dist/$name"
rm -rf "$stage"
mkdir -p "$stage/bin" "$stage/configs/t-gantry" "$stage/configs/single-axis"

for file in sim-app sim-cli sim-opcua $fmi; do
  cp "$target/ship/$file" "$stage/bin/"
done
# An artifact between two jobs loses the mode.
chmod 755 "$stage"/bin/*
cp README.md CHANGELOG.md LICENSE-MIT LICENSE-APACHE THIRD-PARTY-LICENSES.md "$stage/"
cp -R docs "$stage/docs"
# File names kept: the app picks CAD meshes by config file name. The meshes (vendor CAD) are not packed.
cp crates/machine-t-gantry/default.toml crates/machine-t-gantry/exct-30.toml "$stage/configs/t-gantry/"
cp crates/machine-single-axis/default.toml "$stage/configs/single-axis/"

tar -C "$root/dist" -czf "$root/dist/$name.tar.gz" "$name"
echo "$root/dist/$name.tar.gz"

# The Debian package from the same folder: /opt/kinematics-simulation, the programs linked into /usr/bin, a menu entry.
if [ "$platform" != macos-universal ] && command -v dpkg-deb >/dev/null; then
  arch=$(dpkg --print-architecture)
  # In a temporary folder: on a Windows drive under WSL every file is mode 777, which dpkg-deb refuses.
  deb=$(mktemp -d)
  chmod 755 "$deb"
  mkdir -p "$deb/DEBIAN" "$deb/opt" "$deb/usr/bin" "$deb/usr/share/applications"
  cp -R "$stage" "$deb/opt/kinematics-simulation"
  find "$deb/opt" -type f ! -path '*/bin/*' -exec chmod 644 {} +
  for program in sim-app sim-cli sim-opcua; do
    ln -s "/opt/kinematics-simulation/bin/$program" "$deb/usr/bin/$program"
  done
  cat > "$deb/usr/share/applications/kinematics-simulation.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=Kinematics Simulation
Comment=Physics simulator of belt-driven gantries
Exec=/opt/kinematics-simulation/bin/sim-app
Categories=Science;Engineering;
EOF
  # The binaries link the glibc of this build host: on an older distro an unversioned libc6 installs, then fails to start.
  # The X11 libraries, xkbcommon and Vulkan are opened when the app starts: ldd does not name them.
  glibc=$(dpkg-query -W -f='${Version}' libc6); glibc=${glibc%%-*}
  # Debian sorts "~" before the release: 1.0.0-rc.1 becomes 1.0.0~rc.1.
  cat > "$deb/DEBIAN/control" <<EOF
Package: kinematics-simulation
Version: $(echo "$version" | tr '-' '~')
Architecture: $arch
Maintainer: Kinematics Simulation
Depends: libc6 (>= $glibc), libasound2t64 | libasound2, libudev1, libx11-6, libx11-xcb1, libxcursor1, libxi6, libxkbcommon-x11-0, libvulkan1
Description: Physics simulator of belt-driven gantries
 Desktop app, command-line tool, OPC UA server and FMI 2.0 library.
EOF
  dpkg-deb --root-owner-group --build "$deb" "$root/dist/kinematics-simulation_$(echo "$version" | tr '-' '~')_$arch.deb"
  rm -rf "$deb"
else
  echo "no .deb: built on Linux with dpkg-deb only" >&2
fi
rm -rf "$stage"
