#!/usr/bin/env bash
# Builds release assets into a fresh directory and prints the `gh release create` command. Firmware and web are released separately,
# each with its own tag and version (docs/ota.md Releases). It never tags, pushes or publishes: create the tag yourself first, run
# this, then run the printed commands.
#   tools/release.sh fw  X.Y.Z [--out DIR]   tag fw-vX.Y.Z,  version APP_VERSION_* in utilities.h. Assets: can-sniffer-fw-X.Y.Z.bin, SHA256SUMS
#   tools/release.sh web X.Y.Z [--out DIR]   tag web-vX.Y.Z, version "version" in sw/frontend/package.json. Assets: can-sniffer-web-X.Y.Z.bin, SHA256SUMS
#   default DIR: release-out/<tag> (must not exist or be empty)
# Mirror step: tools/release.sh mirror fw-vX.Y.Z|web-vX.Y.Z [--from DIR] [--work DIR] [--remote URL]
#   Commits the assets of release-out/<tag> to orphan branch release-mirror in a scratch clone and prints the push command.
#   It never pushes. A directory that already exists on the branch is never overwritten.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
FW="$ROOT/sw/firmware"
UTIL="$FW/main/include/utilities.h"
PKG="$ROOT/sw/frontend/package.json"
REPO="bladecell/CAN-Sniffer"
PROJECT="CAN-Sniffer"

MIRROR_BRANCH="release-mirror"

die() { echo "release: $*" >&2; exit 1; }

# --- mirror subcommand: prepare the release-mirror commit, print the push ---
if [ "${1:-}" = "mirror" ]; then
  shift
  [ $# -ge 1 ] || die "usage: tools/release.sh mirror fw-vX.Y.Z|web-vX.Y.Z [--from DIR] [--work DIR] [--remote URL]"
  mtag="$1"; shift
  [[ "$mtag" =~ ^(fw|web)-v[0-9]+\.[0-9]+\.[0-9]+$ ]] || die "mirror needs a tag fw-vX.Y.Z or web-vX.Y.Z, got '$mtag'"
  mkind="${mtag%%-v*}"; mver="${mtag#*-v}"
  from="$ROOT/release-out/$mtag"; work=""; remote=""
  while [ $# -gt 0 ]; do
    case "$1" in
      --from) [ $# -ge 2 ] || die "--from needs a directory"; from="$2"; shift 2 ;;
      --work) [ $# -ge 2 ] || die "--work needs a directory"; work="$2"; shift 2 ;;
      --remote) [ $# -ge 2 ] || die "--remote needs a URL"; remote="$2"; shift 2 ;;
      *) die "unknown argument '$1'" ;;
    esac
  done
  assets=("can-sniffer-$mkind-$mver.bin" SHA256SUMS)
  for a in "${assets[@]}"; do [ -f "$from/$a" ] || die "$from/$a is missing (run tools/release.sh $mkind $mver first)"; done
  ( cd "$from" && sha256sum -c --quiet SHA256SUMS ) || die "SHA256SUMS does not match the files in $from"
  [ -n "$remote" ] || remote="$(git -C "$ROOT" remote get-url origin)" || die "no origin remote (use --remote URL)"
  if [ -z "$work" ]; then work="$(mktemp -d "${TMPDIR:-/tmp}/can-sniffer-mirror.XXXXXX")"; fi
  [ ! -e "$work" ] || [ -z "$(ls -A "$work")" ] || die "$work exists and is not empty"
  rc=0; git ls-remote --exit-code --heads "$remote" "$MIRROR_BRANCH" >/dev/null 2>&1 || rc=$?
  if [ "$rc" = 0 ]; then
    git clone -q --single-branch --branch "$MIRROR_BRANCH" "$remote" "$work"
  elif [ "$rc" = 2 ]; then
    mkdir -p "$work"
    git init -q -b "$MIRROR_BRANCH" "$work"
    git -C "$work" remote add origin "$remote"
  else
    die "cannot reach $remote"
  fi
  [ ! -e "$work/$mtag" ] || die "$mtag already exists on $MIRROR_BRANCH: version directories are immutable"
  mkdir "$work/$mtag"
  for a in "${assets[@]}"; do cp "$from/$a" "$work/$mtag/$a"; done
  git -C "$work" add "$mtag"
  git -C "$work" commit -q -m "$mtag" || die "commit failed (set git user.name and user.email)"
  cat <<MSG

Mirror commit for $mtag prepared in $work (branch $MIRROR_BRANCH). Nothing was pushed. To publish:

  git -C $work push origin $MIRROR_BRANCH

Assets then load from https://raw.githubusercontent.com/$REPO/$MIRROR_BRANCH/$mtag/<asset> (cached up to 5 minutes).
MSG
  exit 0
fi

[ $# -ge 2 ] || die "usage: tools/release.sh fw|web X.Y.Z [--out DIR] | tools/release.sh mirror fw-vX.Y.Z|web-vX.Y.Z"
kind="$1"; ver="$2"; shift 2
[ "$kind" = fw ] || [ "$kind" = web ] || die "first argument must be fw, web or mirror, got '$kind'"
[[ "$ver" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || die "version must be X.Y.Z (digits only), got '$ver'"
tag="$kind-v$ver"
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

# --- the version in the source must agree with the tag ---
def() { sed -n "s/^#define $1 \([0-9][0-9]*\)\$/\1/p" "$UTIL"; }
fwApi="$(def API_VERSION)"
[ -n "$fwApi" ] || die "cannot read API_VERSION from utilities.h"
if [ "$kind" = fw ]; then
  srcVer="$(def APP_VERSION_MAJOR).$(def APP_VERSION_MINOR).$(def APP_VERSION_PATCH)"
  [ "$srcVer" = "$ver" ] || die "utilities.h says APP_VERSION $srcVer, the tag says $ver: bump it, commit, retag"
  if grep -qs '^CONFIG_SNIFFER_AUTH_DEV_BYPASS=y' "$FW"/sdkconfig "$FW"/sdkconfig.defaults*; then
    die "CONFIG_SNIFFER_AUTH_DEV_BYPASS=y is set: the login bypass is development only"
  fi
else
  srcVer="$(python3 -I -c 'import json,sys; print(json.load(open(sys.argv[1])).get("version",""))' "$PKG")" || die "cannot read $PKG"
  [ "$srcVer" = "$ver" ] || die "sw/frontend/package.json says version $srcVer, the tag says $ver: bump it, commit, retag"
fi

# --- fresh output directory ---
[ ! -e "$out" ] || [ -z "$(ls -A "$out")" ] || die "$out exists and is not empty"
mkdir -p "$out"
out="$(cd "$out" && pwd)"
asset="can-sniffer-$kind-$ver.bin"

if [ "$kind" = fw ]; then
  buildDir="$(mktemp -d "${TMPDIR:-/tmp}/can-sniffer-release.XXXXXX")"
  trap 'rm -rf "$buildDir"' EXIT

  # --- ESP-IDF environment (same rule as tools/ci.sh) ---
  if ! command -v idf.py >/dev/null 2>&1; then
    IDF_EXPORT="${IDF_PATH:-$HOME/.espressif/v6.1/esp-idf}/export.sh"
    [ -f "$IDF_EXPORT" ] || die "ESP-IDF not found at $IDF_EXPORT (set IDF_PATH)"
    # shellcheck disable=SC1090
    . "$IDF_EXPORT" >/dev/null
  fi

  # --- build: a fresh build dir; sw/firmware/CMakeLists.txt sets the app descriptor version to `git describe --match 'fw-v*'` minus the "fw-" ---
  idf.py -C "$FW" -B "$buildDir" build
  app="$buildDir/$PROJECT.bin"
  [ -f "$app" ] || die "build produced no $app"

  # esp_app_desc_t.version: 32 bytes at image offset 24 (image + segment header) + 16
  descVer="$(dd if="$app" bs=1 skip=48 count=32 2>/dev/null | tr -d '\0')"
  [ "$descVer" = "v$ver" ] || die "app image version is '$descVer', expected 'v$ver' (a dirty or untagged build?)"
  cp "$app" "$out/$asset"
else
  command -v bun >/dev/null 2>&1 || die "bun not found (the frontend builds with bun)"
  gz="$ROOT/sw/frontend/dist/index.html.gz"
  rm -f "$gz"
  ( cd "$ROOT/sw/frontend" && bun install --frozen-lockfile && bun run build )
  [ -f "$gz" ] || die "build produced no $gz"
  python3 -I "$ROOT/tools/make_web_bundle.py" bundle "$gz" "$out/$asset" \
    --project "$PROJECT" --version "$ver" --fw-api "$fwApi"
fi
( cd "$out" && sha256sum "$asset" > SHA256SUMS && sha256sum -c SHA256SUMS )

cat <<MSG

Assets in $out
Nothing was tagged, pushed or published. To publish (pushes tag $tag if it is not on GitHub yet):

  git push origin $tag
  gh release create $tag --repo $REPO --title "$tag" --generate-notes \\
    "$out/$asset" "$out/SHA256SUMS"

Then mirror the same assets for in-browser install (prints its own push command):

  tools/release.sh mirror $tag --from "$out"
MSG
