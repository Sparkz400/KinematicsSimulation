#!/usr/bin/env bash
# Tries a package on a clean system, for .github/workflows/packages.yml:
#   bash tools/test_package.sh deb NEW.deb [PUBLISHED.deb]   as root in a throwaway Debian or Ubuntu container: installed
#                                                            (over the published one, where that installs), run as a
#                                                            normal user, removed
#   bash tools/test_package.sh tarball FILE.tar.gz           unpacked into a temporary folder and run (Linux, macOS)
set -euo pipefail
fail() { echo "FAILED: $1" >&2; exit 1; }
ok() { echo "ok: $1"; }
# "sim-cli VERSION", alone or with the commit after it.
is_version() { [[ "$1 " == "sim-cli $version "* ]]; }

# The programs in $1 with the example configs in $2, each command run by the words from $3 on.
try() {
  local bin=$1 configs=$2 work
  shift 2
  work=$(mktemp -d)
  chmod 777 "$work"
  local said
  said=$("$@" "$bin/sim-cli" --version)
  is_version "$said" || fail "sim-cli --version is not $version: $said"
  ok "$said"
  "$@" "$bin/sim-cli" run single-axis --config "$configs/single-axis/default.toml" --move 0.5 --time 0.5 --out "$work/run.csv"
  [ "$(wc -l < "$work/run.csv")" -gt 100 ] || fail "the run wrote no trace"
  ok "a run from the installed place"
  # Ubuntu's software Vulkan on arm64 cannot carry the app (27 December 2026): Mesa 25.2 crashes in the code it makes itself,
  # Mesa 26.2 refuses a feature it offers. Debian 13's draws it there.
  if [ "$(uname -s) $(uname -m)" = "Linux aarch64" ] && grep -q '^ID=ubuntu' /etc/os-release; then
    ok "sim-app's window not tried: no working software Vulkan here"
    rm -rf "$work"
    return
  fi
  # The app without a person: it takes a picture of its window and ends (SIM_APP_SCREENSHOT in crates/sim-app/src/main.rs).
  "$@" env SIM_APP_SCREENSHOT="$work/app.png" SIM_APP_VIEW_ONLY=1 SIM_APP_QUALITY=low \
    "${window[@]}" "$bin/sim-app" > "$work/app.txt" 2>&1 || { tail -n 40 "$work/app.txt"; fail "sim-app did not end well"; }
  [ -s "$work/app.png" ] || { tail -n 40 "$work/app.txt"; fail "sim-app took no picture"; }
  ok "sim-app drew its window"
  rm -rf "$work"
}

window=(env)
# A screen in memory and Mesa's software Vulkan, where there is neither a screen nor a graphics card.
software_screen() {
  $1 apt-get install -y --no-install-recommends xvfb xauth mesa-vulkan-drivers > /dev/null
  window=(timeout 600 xvfb-run -a -s "-screen 0 1600x900x24" env WGPU_BACKEND=vulkan)
}

case "$1" in
  deb)
    [ "$(id -u)" = 0 ] && [ -e /.dockerenv ] || fail "installs and removes packages: only as root in a container"
    export DEBIAN_FRONTEND=noninteractive
    version=$(dpkg-deb -f "$2" Version | tr '~' '-')
    package=kinematics-simulation
    state() { dpkg-query -W -f='${db:Status-Abbrev} ${Version}' $package 2>/dev/null || true; }
    apt-get update > /dev/null
    if [ -n "${3:-}" ]; then
      if apt-get install -y "$(realpath "$3")" > /dev/null 2>&1; then ok "the published one is there: $(state)"
      else echo "the published package does not install on this system: no upgrade tried"; fi
    fi
    # dpkg leaves the package unconfigured where a dependency is missing; apt then gets what is missing, or takes the
    # package away again where it cannot.
    dpkg -i "$2" || true
    apt-get install -y -f
    [ "$(state)" = "ii  $(dpkg-deb -f "$2" Version)" ] || fail "not installed: $(state)"
    ok "installed: $(state)"
    for file in /opt/kinematics-simulation/bin/*; do
      ! ldd "$file" | grep 'not found' || fail "$file: a library is missing in Depends"
    done
    # Those the app opens itself, before a screen for the test brings them along.
    for library in libX11-xcb.so.1 libXcursor.so.1 libXi.so.6 libxkbcommon-x11.so.0 libvulkan.so.1; do
      ldconfig -p | grep -F "$library" > /dev/null || fail "$library is missing in Depends"
    done
    ok "every library is there"
    entry=/usr/share/applications/kinematics-simulation.desktop
    [ -x "$(sed -n 's/^Exec=//p' $entry)" ] || fail "the menu entry leads nowhere"
    software_screen ""
    useradd --create-home tester
    try /usr/bin /opt/kinematics-simulation/configs setpriv --reuid tester --regid tester --init-groups env HOME=/home/tester
    apt-get purge -y $package > /dev/null
    for left in /opt/kinematics-simulation /usr/bin/sim-app /usr/bin/sim-cli /usr/bin/sim-opcua $entry; do
      [ ! -e "$left" ] && [ ! -L "$left" ] || fail "$left is left"
    done
    ! dpkg-query -W $package > /dev/null 2>&1 || fail "the package is still known: $(state)"
    ok "removed, nothing left"
    ;;
  tarball)
    name=$(basename "$2" .tar.gz)
    version=${name#kinematics-simulation-}
    version=${version%-linux-x64}
    version=${version%-linux-arm64}
    version=${version%-macos-universal}
    folder=$(mktemp -d)
    trap 'rm -rf "$folder"' EXIT
    tar -xzf "$2" -C "$folder"
    bin=$folder/$name/bin
    if [ "$(uname -s)" = Darwin ]; then
      # On arm64 an unsigned program does not start: at least package.sh's ad-hoc signature must be there.
      codesign --verify --strict --verbose "$bin"/*
      if codesign --display --verbose=2 "$bin/sim-app" 2>&1 | grep -q '^Authority=Developer ID'; then
        ok "signed: $(codesign --display --verbose=2 "$bin/sim-app" 2>&1 | grep -m 1 '^Authority=')"
        if codesign --verify -R=notarized --check-notarization "$bin/sim-app"; then ok "notarised"
        else echo "::notice::the macOS files are signed but not notarised"; fi
      else
        echo "::notice::the macOS files are not signed by a Developer ID"
      fi
      for arch in arm64 x86_64; do
        is_version "$(arch -$arch "$bin/sim-cli" --version)" || fail "sim-cli does not run as $arch"
        ok "sim-cli runs as $arch"
      done
      try "$bin" "$folder/$name/configs" env
    else
      sudo apt-get update > /dev/null
      sudo apt-get install -y --no-install-recommends \
        libasound2t64 libudev1 libx11-6 libx11-xcb1 libxcursor1 libxi6 libxkbcommon-x11-0 libvulkan1 > /dev/null
      software_screen sudo
      try "$bin" "$folder/$name/configs" env
    fi
    ;;
  *) fail "deb or tarball" ;;
esac
