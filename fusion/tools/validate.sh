#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export LC_ALL=C.UTF-8
mkdir -p fusion/results fusion/build
make -C patrol test | tee fusion/results/host-tests.txt
make -C patrol active-sonar-test | tee fusion/results/java-tests.txt
cc -std=c11 -O2 -Wall -Wextra -Werror -Ipatrol/firmware fusion/tests/pose_delta_test.c -lm -o fusion/build/pose-test
fusion/build/pose-test
cc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -Ipatrol/firmware patrol/tests/control_test.c patrol/firmware/control.c patrol/firmware/radio.c patrol/firmware/journal.c patrol/firmware/protocol.c -lm -o fusion/build/control-sanitize
ASAN_OPTIONS=detect_leaks=1 fusion/build/control-sanitize | tee fusion/results/sanitizer.txt
cc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -Ipatrol/firmware fusion/tests/pose_delta_test.c -lm -o fusion/build/pose-sanitize
ASAN_OPTIONS=detect_leaks=1 fusion/build/pose-sanitize | tee -a fusion/results/sanitizer.txt
javac --release 8 -encoding UTF-8 -cp patrol/build/java -d patrol/build/java fusion/tests/FusionTest.java
java -ea -cp patrol/build/java org.embeddedcars.patrol.FusionTest | tee fusion/results/fusion-tests.txt
python3 fusion/tools/protocol_scenes.py | tee fusion/results/protocol-tests.txt
python3 fusion/tools/simulate.py --seeds 10 --seed-start 100 | tee fusion/results/replay-tests.txt
python3 fusion/tools/summarize.py | tee fusion/results/statistics-tests.txt
if command -v arm-none-eabi-gcc >/dev/null; then
  python3 fusion/tools/arm_budget.py | tee fusion/results/arm-tests.txt
fi
python3 - <<'PY'
import hashlib,json,platform,subprocess
from pathlib import Path
paths=[p for root in ['patrol/firmware','patrol/android/src','fusion/tests','fusion/tools'] for p in Path(root).rglob('*') if p.suffix in ['.c','.h','.java','.py','.sh','.ld']]
metadata={'source_sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},'python':platform.python_version(),'platform':platform.platform(),'compiler':subprocess.check_output(['cc','--version'],text=True).splitlines()[0]}
Path('fusion/results/source_manifest.json').write_text(json.dumps(metadata,indent=2))
PY
