#!/bin/bash
# Figs. 8, 10 and 12 with the authors' benchmarks as of autumn 2024, Fig. 13 and an own KKT check with the current library.
# The authors' programs draw new random states in every run. If the constraint-embedding ABA misses their absolute tolerance
# at one of them (about 1 run in 5, at very large accelerations), the result is FAIL, and a point of Fig. 10 can be missing.
set -uo pipefail
OUT=${OUT_DIR:-/out}
U=/src/Benchmarking/urdfs
M=/src/robot-models
fail=0
# the benchmarks keep their output files open for every registered system: over the usual limit of 1024
ulimit -n 8192
mkdir -p "$OUT/csv"

bench() { # <source dir> <program> <log name> [gtest filter]
  "$1/build/bin/$2" --gtest_filter="${4:-*}" > "$OUT/$3.log" 2>&1
  echo "   $3: $(grep -cE '^\[       OK' "$OUT/$3.log") tests passed," \
    "$(grep -cE '^\[  FAILED  \].*ms\)' "$OUT/$3.log") failed"
  grep -hE '^Expected.*actual' "$OUT/$3.log" | sed 's/^/     /' | cut -c1-120
  if grep -qE 'Expected: \(grbda_error' "$OUT/$3.log" || ! grep -qE '^\[  PASSED' "$OUT/$3.log"; then fail=1; fi
}

echo "[demo] 1/5 Fig. 8: authors' branch and depth benchmark (commit 7e62f3f)"
D=/src_paper/Benchmarking/data
bench /src_paper rotors_benchmark fig8
cp "$D"/InstructionPinocchioFD_{revolute_chain,revolute_pair_chain,four_bar_chain}.csv "$OUT/csv/"
# a system whose random states miss the tolerance is not written to the file: run it again alone
again=$(sed -nE 's#^\[  FAILED  \] PinocchioBenchmark/.*/([0-9]+), where.*ms\)#*Benchmark*/\1#p' "$OUT/fig8.log" | paste -sd:)
if [ -n "$again" ]; then
  bench /src_paper rotors_benchmark fig8_again "$again"
  for m in revolute_chain revolute_pair_chain four_bar_chain; do
    cat "$D/InstructionPinocchioFD_$m.csv" >> "$OUT/csv/InstructionPinocchioFD_$m.csv"
  done
fi

echo "[demo] 2/5 Fig. 10: authors' parallel chain benchmark (commit 7e62f3f)"
bench /src_paper parallel_chains_benchmark fig10
cp "$D"/InstructionPinocchioFD_{Explicit,Implicit}.csv "$OUT/csv/"

echo "[demo] 3/5 Fig. 12: authors' legged robot benchmark (commit 3912627)"
bench /src_fig12 approx_benchmark fig12
cp /src_fig12/Benchmarking/data/InstructionPinocchioFD_Approx*.csv "$OUT/csv/"

echo "[demo] 4/5 Fig. 13: own driver of the current library's leg model"
/src/build_demo/fig13 "$OUT/csv/fig13_torque.csv" || fail=1

echo "[demo] 5/5 independent dense KKT check of the current library"
/src/build_demo/dump_states 20 "$OUT/states.txt" \
  "$U/variable_revolute_urdf/revolute_rotor_branch_2_5.urdf" \
  "$U/variable_revolute_pair_urdf/revolute_rotor_pair_branch_2_3.urdf" \
  "$U/variable_four_bar_urdf/four_bar_branch_2_3.urdf" \
  "$U/parallel_chains/Implicit/depth5/loop_size5.urdf" \
  "$M/mini_cheetah.urdf" "$M/mit_humanoid.urdf" || fail=1
python3 /src/docker/demo/kkt_check.py "$OUT/states.txt" || fail=1

python3 /src/docker/demo/analyse.py "$OUT/csv" "$OUT/demo.png" | tee "$OUT/checks.txt" || fail=1
if grep -qE 'Expected: \(grbda_error' "$OUT"/fig*.log; then
  echo "[demo] C-ABA missed the authors' absolute tolerance at a random state. This happens in about 1 run in 5"
  echo "[demo] (see docker/REPLICATION_LOG.md); a new run draws other states."
fi
if [ "$fail" = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$fail"
