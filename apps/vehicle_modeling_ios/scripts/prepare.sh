#!/bin/bash
# Supply the matching library and ORVDData from one ORVD-Embedded build.
set -euo pipefail
if [[ $# -gt 1 ]]; then
  echo "Usage: $0 [engine-kit-directory]" >&2
  exit 2
fi
if [[ $# -eq 1 ]]; then kit=$(cd "$1" && pwd); fi
cd "$(dirname "$0")/.."
if [[ $# -eq 1 ]]; then
  data="$kit/ORVDData"
  if [[ ! -d "$data" ]]; then data="$kit/iphoneos/ORVDEngineLab.app/ORVDData"; fi
  test -f "$kit/ORVDEngine.xcframework/Info.plist"
  test -f "$data/apps/vehicle_modeling_web/project_starting_point_catalogue.json"
  test -f "$data/mechanism_library/orthogonal_sliders/orthogonal_sliders.vehicle_project.json"
  # Avoid combining files from successive data library versions.
  for input in "$kit/ORVDEngine.xcframework" "$data"; do
    dest="$PWD/$(basename "$input")"
    if [[ -e "$dest" ]]; then
      if ! diff -qr -x .DS_Store "$input" "$dest" >/dev/null; then
        echo "A different local copy exists at $dest. Move it aside before changing the engine kit." >&2
        exit 1
      fi
    fi
  done
  if [[ ! -d ORVDEngine.xcframework ]]; then ditto "$kit/ORVDEngine.xcframework" ORVDEngine.xcframework; fi
  if [[ ! -d ORVDData ]]; then ditto "$data" ORVDData; fi
fi
if [[ ! -f ORVDEngine.xcframework/Info.plist || ! -f ORVDData/apps/vehicle_modeling_web/project_starting_point_catalogue.json ]]; then
  echo "Pass the directory containing ORVDEngine.xcframework and the corresponding ORVDData on the first run." >&2
  exit 1
fi
xcrun swift scripts/icon.swift
cd ../vehicle_modeling_web
if [[ ! -x node_modules/.bin/vite ]]; then
  npm install --prefer-offline --ignore-scripts --no-package-lock --no-audit --no-fund
fi
npm run typecheck
node scripts/build_ios_frontend.mjs
