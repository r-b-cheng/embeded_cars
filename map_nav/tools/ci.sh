#!/usr/bin/env bash
# GitHub-hosted Linux only: no access to a developer workstation.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
mkdir -p artifacts/logs artifacts/firmware artifacts/licenses artifacts/reports
collect() {
  cp -f map_nav/build/map_nav.bin map_nav/build/map_nav.elf map_nav/build/map_nav.map artifacts/firmware/ 2>/dev/null || true
  cp -f map_nav/build/map-nav-debug.apk artifacts/ 2>/dev/null || true
  cp -f map_nav/README.md map_nav/PROTOCOL.md map_nav/VALIDATION.md map_nav/THIRD_PARTY_NOTICES.md artifacts/ 2>/dev/null || true
  cp -f map_nav/reports/manifest.json artifacts/reports/ 2>/dev/null || true
  for profile in nominal-native noisy-arm fault-native; do
    if test -d "map_nav/reports/$profile"; then cp -r "map_nav/reports/$profile" artifacts/reports/; fi
  done
  git archive --format=tar.gz HEAD -o artifacts/source.tar.gz
}
trap collect EXIT
sudo apt-get update -qq
sudo apt-get install -y --no-install-recommends gcc-arm-none-eabi libnewlib-arm-none-eabi
SDK=/tmp/map-nav-tivaware
if ! test -d "$SDK/.git"; then git clone https://github.com/float32/tivaware.git "$SDK"; fi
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
make -C map_nav test log-test sensors-test sanitize 2>&1 | tee artifacts/logs/unit-tests.txt
make -C map_nav firmware arm-core 2>&1 | tee artifacts/logs/firmware-build.txt
mkdir -p map_nav/build/personal
cp patrol/tests/hotspot.h map_nav/build/personal/hotspot.h
make -C map_nav PERSONAL=1 firmware 2>&1 | tee artifacts/logs/personal-build.txt
# Fixture credentials are compile-only; do not distribute the fixture binary.
arm-none-eabi-size -A map_nav/build/map_nav.elf > artifacts/firmware/sections.txt
arm-none-eabi-nm -n map_nav/build/map_nav.elf > artifacts/firmware/symbols.txt
cp map_nav/*.su artifacts/firmware/ 2>/dev/null || true
if ! test -f "$ANDROID_HOME/platforms/android-35/android.jar" || ! test -x "$ANDROID_HOME/build-tools/35.0.0/aapt"; then
  "$ANDROID_HOME/cmdline-tools/latest/bin/sdkmanager" 'platforms;android-35' 'build-tools;35.0.0'
fi
bash map_nav/android/build.sh 2>&1 | tee artifacts/logs/android-build.txt
make -C patrol test 2>&1 | tee artifacts/logs/patrol-regression.txt
(cd envs && python -m pytest -q) 2>&1 | tee artifacts/logs/env-regression.txt
for setting in 'nominal native' 'noisy arm' 'fault native'; do
  read -r profile engine <<< "$setting"
  python -u map_nav/tests/acceptance.py --profile "$profile" --engine "$engine" --workers 4 2>&1 | tee "artifacts/logs/$profile-$engine.txt"
done
python - <<'PY'
from pathlib import Path
import hashlib,json
root=Path('map_nav')
files=[p for p in root.rglob('*') if p.is_file() and
       (p.suffix in ('.c','.h','.java','.py') and 'build' not in p.parts or
        p.name in ('map_nav.bin','map_nav.elf','arm_core.elf','map-nav-debug.apk'))]
Path('artifacts/source-sha256.json').write_text(json.dumps({str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},indent=2)+'\n')
PY
