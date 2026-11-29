#!/usr/bin/env bash
# Regenerates requirements-{amd64,arm64}.lock from requirements.txt with uv
# (pip install uv). Versions already in a lock are kept unless requirements.txt
# needs a change; pass --upgrade to move everything to the newest allowed versions,
# or --upgrade-package NAME for one package.
#   --check: fail if the locks are not up to date (CI).
set -euo pipefail
cd "$(dirname "$0")/.."

check=0
args=()
for a in "$@"; do
  if [ "$a" = "--check" ]; then check=1; else args+=("$a"); fi
done

declare -A platform=([amd64]=x86_64-manylinux_2_35 [arm64]=aarch64-manylinux_2_35)  # Ubuntu 22.04
for arch in amd64 arm64; do
  lock="requirements-${arch}.lock"
  out="$lock"
  if [ "$check" = 1 ]; then
    out="$(mktemp)"
    cp "$lock" "$out"
  fi
  uv pip compile requirements.txt --override requirements-overrides.txt --quiet --no-header \
    --python-version 3.10 --python-platform "${platform[$arch]}" \
    --custom-compile-command "scripts/update-requirements-lock.sh" \
    -o "$out" "${args[@]}"
  if [ "$check" = 1 ] && ! diff -u "$lock" "$out"; then
    echo "::error::$lock is out of date: run scripts/update-requirements-lock.sh and commit it" >&2
    exit 1
  fi
done
