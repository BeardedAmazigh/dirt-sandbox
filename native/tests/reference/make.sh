#!/usr/bin/env bash
# Regenerates the native tests' reference data from the browser game's own code (needs npm ci at the root).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$here/../../.."
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_slump_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
