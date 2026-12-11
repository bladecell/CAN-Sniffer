#!/usr/bin/env bash
# Builds the release assets for tag vX.Y.Z into a fresh directory and prints the `gh release create` command.
# It never tags, pushes or publishes: create the tag yourself first (git tag vX.Y.Z), run this, then run the printed command.
#   tools/release.sh X.Y.Z [--out DIR]     default DIR: release-out/vX.Y.Z (must not exist or be empty)
# Assets (the contract the web updater relies on, docs/ota.md Releases):
#   can-sniffer-fw-X.Y.Z.bin   app image for POST /api/v1/ota/firmware
#   can-sniffer-web-X.Y.Z.bin  web bundle for POST /api/v1/ota/www
#   SHA256SUMS
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
FW="$ROOT/sw/firmware"
UTIL="$FW/main/include/utilities.h"
REPO="bladecell/CAN-Sniffer"
PROJECT="CAN-Sniffer"

die() { echo "release: $*" >&2; exit 1; }

[ $# -ge 1 ] || die "usage: tools/release.sh X.Y.Z [--out DIR]"
ver="$1"; shift
[[ "$ver" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || die "version must be X.Y.Z (digits only), got '$ver'"
tag="v$ver"
out="$ROOT/release-out/$tag"
while [ $# -gt 0 ]; do
  case "$1" in
    --out) [ $# -ge 2 ] || die "--out needs a directory"; out="$2"; shift 2 ;;
    *) die "unknown argument '$1'" ;;
  esac
done

# --- the tree must be exactly the tag ---
cd "$ROOT"
[ -z "$(git status --porcelain --untracked-files=no)" ] || die "tracked files are modified: commit or stash first"
git rev-parse -q --verify "refs/tags/$tag^{commit}" >/dev/null || die "tag $tag does not exist locally (create it: git tag $tag)"
[ "$(git rev-parse "$tag^{commit}")" = "$(git rev-parse HEAD)" ] || die "HEAD is not at $tag (git checkout $tag)"

# --- versions in the source must agree with the tag ---
def() { sed -n "s/^#define $1 \([0-9][0-9]*\)\$/\1/p" "$UTIL"; }
srcVer="$(def APP_VERSION_MAJOR).$(def APP_VERSION_MINOR).$(def APP_VERSION_PATCH)"
fwApi="$(def API_VERSION)"
[ "$srcVer" = "$ver" ] || die "utilities.h says APP_VERSION $srcVer, the tag says $ver: bump it, commit, retag"
[ -n "$fwApi" ] || die "cannot read API_VERSION from utilities.h"
if grep -qs '^CONFIG_SNIFFER_AUTH_DEV_BYPASS=y' "$FW"/sdkconfig "$FW"/sdkconfig.defaults*; then
  die "CONFIG_SNIFFER_AUTH_DEV_BYPASS=y is set: the login bypass is development only"
fi

# --- fresh output directory ---
[ ! -e "$out" ] || [ -z "$(ls -A "$out")" ] || die "$out exists and is not empty"
mkdir -p "$out"
out="$(cd "$out" && pwd)"
buildDir="$(mktemp -d "${TMPDIR:-/tmp}/can-sniffer-release.XXXXXX")"
trap 'rm -rf "$buildDir"' EXIT

# --- ESP-IDF environment (same rule as tools/ci.sh) ---
if ! command -v idf.py >/dev/null 2>&1; then
  IDF_EXPORT="${IDF_PATH:-$HOME/.espressif/v6.1/esp-idf}/export.sh"
  [ -f "$IDF_EXPORT" ] || die "ESP-IDF not found at $IDF_EXPORT (set IDF_PATH)"
  # shellcheck disable=SC1090
  . "$IDF_EXPORT" >/dev/null
fi

# --- build: a fresh build dir, so the app descriptor version is `git describe` of this tag ---
idf.py -C "$FW" -B "$buildDir" build
app="$buildDir/$PROJECT.bin"
gz="$ROOT/sw/frontend/dist/index.html.gz"
[ -f "$app" ] || die "build produced no $app"
[ -f "$gz" ] || die "build produced no $gz"

# esp_app_desc_t.version: 32 bytes at image offset 24 (image + segment header) + 16
descVer="$(dd if="$app" bs=1 skip=48 count=32 2>/dev/null | tr -d '\0')"
[ "$descVer" = "$tag" ] || die "app image version is '$descVer', expected '$tag' (a dirty or untagged build?)"

cp "$app" "$out/can-sniffer-fw-$ver.bin"
python3 -I "$ROOT/tools/make_web_bundle.py" bundle "$gz" "$out/can-sniffer-web-$ver.bin" \
  --project "$PROJECT" --version "$ver" --fw-api "$fwApi"
( cd "$out" && sha256sum "can-sniffer-fw-$ver.bin" "can-sniffer-web-$ver.bin" > SHA256SUMS && sha256sum -c SHA256SUMS )

cat <<MSG

Assets in $out
Nothing was tagged, pushed or published. To publish (pushes tag $tag if it is not on GitHub yet):

  git push origin $tag
  gh release create $tag --repo $REPO --title "$tag" --generate-notes \\
    "$out/can-sniffer-fw-$ver.bin" "$out/can-sniffer-web-$ver.bin" "$out/SHA256SUMS"
MSG
