#!/usr/bin/env bash
# Isolated Linux build helper. Does not access any developer workstation.
set -euo pipefail
mkdir -p artifacts
sudo apt-get update -qq
sudo apt-get install -y --no-install-recommends gcc-arm-none-eabi libnewlib-arm-none-eabi
mkdir -p /tmp/map-nav-deps
git clone --depth 1 https://github.com/float32/tivaware.git /tmp/map-nav-deps/tivaware
(cd /tmp/map-nav-deps/tivaware && git rev-parse HEAD && head -40 driverlib/i2c.c) > artifacts/tivaware-version.txt
tar -czf artifacts/tivaware.tar.gz -C /tmp/map-nav-deps tivaware
# Export only the Cortex-M4F multilib plus compiler needed by the offline sandbox.
python3 - <<'PY'
import pathlib, tarfile
roots=[pathlib.Path('/usr/bin'),pathlib.Path('/usr/lib/gcc/arm-none-eabi'),pathlib.Path('/usr/lib/arm-none-eabi'),pathlib.Path('/usr/include/newlib')]
with tarfile.open('artifacts/arm-toolchain.tar.gz','w:gz') as t:
 for root in roots:
  if not root.exists(): continue
  for p in root.rglob('*'):
   if root == pathlib.Path('/usr/bin') and not p.name.startswith('arm-none-eabi-'): continue
   if p.is_dir(): continue
   s=str(p)
   if '/thumb/' in s and '/thumb/v7e-m+fp/hard/' not in s: continue
   if '/arm/' in s or 'libstdc++' in p.name or 'g++' in p.name or 'cc1plus' in p.name: continue
   t.add(p,arcname=s[1:],recursive=False)
PY
arm-none-eabi-gcc --version > artifacts/compiler.txt
if test -f map_nav/Makefile; then
  make -C map_nav test
  make -C map_nav firmware TIVAWARE=/tmp/map-nav-deps/tivaware
  cp -r map_nav/build artifacts/build
fi
