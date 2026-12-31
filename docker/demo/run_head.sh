#!/bin/bash
# Current branch: unit tests, then the current benchmark on the smaller systems.
# At e68a6ec the systems with an implicit loop constraint (four-bar, connecting rod, Tello) give NaN with casadi::SX,
# because GenericImplicit::runCasadiFcn (GenericJoint.cpp:222 and :271) copies the symbols to casadi::DM.
set -uo pipefail
OUT=${OUT_DIR:-/out}
ulimit -n 8192
(cd /src/build && ctest --timeout 1200) | tee "$OUT/ctest.log" | tail -20
f=""
for i in $(seq 4 13) $(seq 44 50) $(seq 72 78); do f="$f:*/$i"; done
/src/build_demo/pinocchio_benchmark --gtest_filter="${f#:}" > "$OUT/head_benchmark.log" 2>&1
echo "[head] benchmark: $(grep -cE '^\[       OK' "$OUT/head_benchmark.log") passed," \
  "$(grep -cE '^\[  FAILED  \].*ms\)' "$OUT/head_benchmark.log") failed; NaN lines: $(grep -c 'actual: -*nan' "$OUT/head_benchmark.log")"
