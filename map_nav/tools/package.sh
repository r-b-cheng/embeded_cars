#!/usr/bin/env bash
# A clean release build, separate from the long navigation-matrix CI.
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p artifacts/logs artifacts/firmware artifacts/licenses artifacts/reports artifacts/maps
collect() {
  cp -f map_nav/build/map_nav.bin map_nav/build/map_nav.elf map_nav/build/map_nav.map artifacts/firmware/ 2>/dev/null || true
  cp -f map_nav/build/map-nav-debug.apk artifacts/ 2>/dev/null || true
  cp -f map_nav/README.md map_nav/PROTOCOL.md map_nav/VALIDATION.md map_nav/THIRD_PARTY_NOTICES.md artifacts/ 2>/dev/null || true
  cp -f map_nav/reports/cases.csv map_nav/reports/results.csv map_nav/reports/validation_sources.json artifacts/reports/ 2>/dev/null || true
  git archive --format=tar.gz HEAD -o artifacts/source.tar.gz
}
trap collect EXIT
python - <<'PY'
from pathlib import Path
import hashlib,json
root=Path('map_nav');audit=json.loads((root/'reports/validation_sources.json').read_text())
for scope in ('matrix_source_sha256','source_sha256'):
 for name,expected in audit[scope].items():
  actual=hashlib.sha256((root/name).read_bytes()).hexdigest()
  if actual!=expected: raise SystemExit(f'{scope}: {name} differs from validated source')
print('All matrix and final source checksums match the recorded validation scope.')
PY
sudo apt-get update -qq
sudo apt-get install -y --no-install-recommends gcc-arm-none-eabi libnewlib-arm-none-eabi
SDK=/tmp/map-nav-tivaware
git clone https://github.com/float32/tivaware.git "$SDK"
git -C "$SDK" checkout --detach de9db41509e1cc8e13099d4f3000b176c0246d97
export TIVAWARE="$SDK"
python -m pip install -r map_nav/requirements-test.txt
{
 git rev-parse HEAD
 git -C "$SDK" rev-parse HEAD
 arm-none-eabi-gcc --version
 python --version
 java -version
 python -m pip freeze
} > artifacts/versions.txt 2>&1
for package in libnewlib-arm-none-eabi libnewlib-dev gcc-arm-none-eabi; do
 test ! -f "/usr/share/doc/$package/copyright" || cp "/usr/share/doc/$package/copyright" "artifacts/licenses/$package.txt"
done
make -C map_nav test log-test sensors-test output-guard-test sanitize 2>&1 | tee artifacts/logs/unit-tests.txt
make -C map_nav firmware arm-core 2>&1 | tee artifacts/logs/firmware-build.txt
mkdir -p map_nav/build/personal
cp patrol/tests/hotspot.h map_nav/build/personal/hotspot.h
make -C map_nav PERSONAL=1 firmware 2>&1 | tee artifacts/logs/personal-build.txt
arm-none-eabi-size -A map_nav/build/map_nav.elf > artifacts/firmware/sections.txt
arm-none-eabi-nm -n map_nav/build/map_nav.elf > artifacts/firmware/symbols.txt
cp map_nav/*.su artifacts/firmware/ 2>/dev/null || true
if ! test -f "$ANDROID_HOME/platforms/android-35/android.jar" || ! test -x "$ANDROID_HOME/build-tools/35.0.0/aapt"; then
 "$ANDROID_HOME/cmdline-tools/latest/bin/sdkmanager" 'platforms;android-35' 'build-tools;35.0.0'
fi
bash map_nav/android/build.sh 2>&1 | tee artifacts/logs/android-build.txt
for source in envs/maps/*.json; do
 python map_nav/tools/convert_map.py "$source" "artifacts/maps/$(basename "$source" .json).nav"
done
python - <<'PY'
from pathlib import Path
import hashlib,json
files=list(Path('map_nav').rglob('*.c'))+list(Path('map_nav').rglob('*.h'))+list(Path('map_nav').rglob('*.java'))
files += [Path('map_nav/build')/name for name in ('map_nav.bin','map_nav.elf','arm_core.elf','map-nav-debug.apk')]
files=[p for p in files if '/build/' not in str(p) or p.name in ('map_nav.bin','map_nav.elf','arm_core.elf','map-nav-debug.apk')]
Path('artifacts/build-sha256.json').write_text(json.dumps({str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},indent=2)+'\n')
PY
