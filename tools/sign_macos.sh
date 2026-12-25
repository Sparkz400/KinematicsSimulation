#!/usr/bin/env sh
# Signs the given macOS programs and libraries (hardened runtime, timestamp) and has Apple notarise them:
# sh tools/sign_macos.sh FILE... From the environment (docs/development/signing.md):
#   MACOS_CERTIFICATE           a "Developer ID Application" certificate with its key, .p12 in base64; without it the
#                               files stay as they are (tools/package.sh's ad-hoc signature, which arm64 needs to run at all)
#   MACOS_CERTIFICATE_PASSWORD  its password
#   MACOS_NOTARY_KEY, MACOS_NOTARY_KEY_ID, MACOS_NOTARY_ISSUER
#                               an App Store Connect API key (the text of the .p8), its id and its issuer; without them
#                               the files are signed but not notarised
set -eu
say() { if [ "${GITHUB_ACTIONS:-}" = true ]; then echo "::notice::$1"; else echo "$1"; fi; }
if [ -z "${MACOS_CERTIFICATE:-}" ]; then
  say "no MACOS_CERTIFICATE: the macOS files are neither signed nor notarised"
  exit 0
fi

work=$(mktemp -d)
keychain=$work/sign.keychain-db
trap 'security delete-keychain "$keychain" 2>/dev/null || true; rm -rf "$work"' EXIT
# A keychain of its own, gone at the end; codesign finds a certificate only in the keychains of the search list.
password=$(uuidgen)
printf '%s' "$MACOS_CERTIFICATE" | base64 -d > "$work/certificate.p12"
security create-keychain -p "$password" "$keychain"
security set-keychain-settings "$keychain"
security unlock-keychain -p "$password" "$keychain"
security import "$work/certificate.p12" -k "$keychain" -P "$MACOS_CERTIFICATE_PASSWORD" -T /usr/bin/codesign
security set-key-partition-list -S apple-tool:,apple: -s -k "$password" "$keychain" >/dev/null
security list-keychains -d user -s "$keychain" login.keychain-db
identity=$(security find-identity -p codesigning "$keychain" | awk 'length($2) == 40 { print $2; exit }')
[ -n "$identity" ] || { echo "no code signing identity in MACOS_CERTIFICATE" >&2; exit 1; }

codesign --force --options runtime --timestamp --sign "$identity" "$@"
codesign --verify --strict --verbose "$@"

if [ -z "${MACOS_NOTARY_KEY:-}" ]; then
  say "no MACOS_NOTARY_KEY: the macOS files are signed but not notarised"
  exit 0
fi
# Apple takes a zip; its ticket cannot be stapled to a bare program, so Gatekeeper asks Apple for it at the first start.
mkdir "$work/notarise"
cp "$@" "$work/notarise/"
ditto -c -k "$work/notarise" "$work/notarise.zip"
printf '%s' "$MACOS_NOTARY_KEY" > "$work/key.p8"
xcrun notarytool submit "$work/notarise.zip" --key "$work/key.p8" --key-id "$MACOS_NOTARY_KEY_ID" \
  --issuer "$MACOS_NOTARY_ISSUER" --wait --timeout 60m | tee "$work/notary.log"
# notarytool ends without an error for a refused file too.
grep -q 'status: Accepted' "$work/notary.log" || { echo "Apple did not accept the files" >&2; exit 1; }
