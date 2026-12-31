#!/bin/bash
# Compile the same embedded source distribution that was exercised on the devices.
set -euo pipefail
if [[ $# -ne 3 ]]; then
  echo "Usage: $0 ORVD-Embedded.zip dependency-archives new-output-directory" >&2
  exit 2
fi
archive=$1
deps=$(cd "$2" && pwd)
test -f "$archive"
mkdir "$3"
out=$(cd "$3" && pwd)
python3 - "$archive" "$out" <<'PY'
import sys
from pathlib import Path
from zipfile import ZipFile

out = Path(sys.argv[2])
with ZipFile(sys.argv[1]) as archive:
    for member in archive.infolist():
        if member.filename.startswith("ORVD-Embedded/source/"):
            archive.extract(member, out)

# The floating-point std::from_chars overload in the Apple SDK needs iOS 26.
embedded = out / "ORVD-Embedded/source/apps/vehicle_modeling_web/embedded"
for name, before, after in [
    ("build_ios.sh", "\ndeployment=18.0\n", "\ndeployment=26.0\n"),
    ("Info.plist", "<key>MinimumOSVersion</key><string>18.0</string>",
     "<key>MinimumOSVersion</key><string>26.0</string>"),
]:
    path = embedded / name
    text = path.read_text()
    if text.count(before) != 1:
        raise SystemExit(f"Unexpected embedded distribution in {name}")
    path.write_text(text.replace(before, after))
PY
export CMAKE_POLICY_VERSION_MINIMUM=3.5
bash "$out/ORVD-Embedded/source/apps/vehicle_modeling_web/embedded/build_ios.sh" "$deps" "$out/kit"
echo "Engine kit built at $out/kit"
