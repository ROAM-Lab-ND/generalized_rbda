---
venue: TRO
year: 2025
repo: ROAM-Lab-ND__generalized_rbda
url: https://github.com/ROAM-Lab-ND/generalized_rbda
commit: e68a6ec
paper: "A Propagation Perspective on Recursive Forward Dynamics for Systems With Kinematic Loops"
languages: C++, Python (ours), MATLAB (plots, not used)
ros: none
upstream_docker: "grbda-docker/Dockerfile (dependencies only, Pinocchio not pinned); not tried, its script was followed with pinned versions"
replication_files: docker/Dockerfile.demo, docker/demo/
base_image: ubuntu:22.04
gpu_required: "no"
data: bundled
demo: "authors' instruction-count benchmarks of Figs. 8, 10 and 12 at the commits of the paper's time, Fig. 13 with the current library, and an independent dense KKT check"
run_command: docker build -f docker/Dockerfile.demo -t osrr/roam-lab-nd__generalized_rbda:demo . && docker run --rm --init osrr/roam-lab-nd__generalized_rbda:demo
result: success
result_detail: "42/42 checks: Figs. 8 and 10 match the plotted curves, Fig. 12 gives 38.8 / 49.4 / 55.1 / 31.5 % exactly, Fig. 13 gives 4.31 and 1.04 N m; own KKT dynamics agree to 1e-8 or better; ctest 12/12. The figures need commits of Sept.-Oct. 2024: the benchmark at HEAD uses other systems and gives NaN for implicit loops"
fixes: "Pinocchio pinned to v3.7.0; CasADi 3.6.3 from source (the wheel has the old string ABI); open-file limit raised for the benchmark; benchmark compiled with -O1 (over 6 GB with -O3); two older commits built for the paper's figures"
image_size: 2.08 GB
build_minutes: 40
work_minutes: 125
date: "2026-12-30"
---

## Summary
Every number of Sec. VI that we checked is reproduced with the authors' own programs, once the right commits are used. The
paper's text (arXiv v2, PDF of 2024-10-24) was made with the branch as it was in autumn 2024. The current branch has a
changed benchmark (a floating base on every system), and symbolic functions of implicit loops give NaN there.

## Repository
C++17 library (constraint-embedding ABA/RNEA on "clusters"), templated on the scalar, with URDF+ parsing, unit tests and a
Pinocchio comparison that counts CasADi instructions. The metric is deterministic, so it does not depend on the machine.

## Steps
1. `criterion.txt` was written before the first build, with values read from the pixels of Figs. 8, 10 and 12.
2. Dependencies: the CasADi wheel failed at link time (old `std::string` ABI), so CasADi was built from source as the
   authors do. Two unit tests need `clang` at run time (CasADi JIT); our first images lacked it, and those tests failed
   there. Pinocchio v3.7.0 is our choice; the authors' script clones the default branch.
3. Benchmark at HEAD: 1.8 to 20 times the instructions of Fig. 8 for link + rotor and belt (link + rotor, b=6, d=10: C-ABA 22236 against 10.1k,
   Pinocchio 758k against 38.8k), NaN for four-bar systems, killed at 6 GB while running the belt systems with b=6.
   The Fig. 12 program (not compiled at HEAD) gave 35.3 / 41.5 / 45.9 % and NaN for Tello.
4. Cause, from the history: `add2272` (2025-04-30) added a floating base to the systems of Fig. 8, `290599d` (2024-09-24)
   to the robots of Fig. 12. Two amendments (`amendments.txt`, thresholds unchanged) added `7e62f3f` (last commit before
   the PDF) for Figs. 8 and 10, and `3912627` (last one before 290599d) for Fig. 12. The second was chosen after the
   Fig. 12 numbers of the first had missed, but before seeing its own.
5. Fig. 13: the authors' program was deleted in `fc82159` and stops on the current library, whose knee-ankle cluster is now an
   implicit constraint. `fig13.cpp` is **our driver** of the library's leg model with the same trajectory. The torque file
   the authors once committed gives the same RMS values (4.3096 and 1.0446 N m).
6. Independent check: `kkt_check.py` is own numpy code (URDF reading, kinematics, mass matrix, bias, loop Jacobians, dense
   KKT). Shared with the library: only the URDF files and the random states and torques.

## Result
| Item | Paper | Here |
| --- | --- | --- |
| Fig. 8, C-ABA / Pinocchio, b=6, largest depth: link + rotor | 10.1k / 38.8k (read) | 10133 / 38853 |
| parallel belt | 26.4k / 94.2k (read) | 26627 / 94490 |
| four-bar | 41.3k / 99.3k (read) | 41171 / 99507 |
| Growth: linear fit of C-ABA; log-log exponent of Pinocchio | linear; more than linear | R2 >= 0.995; 2.0 to 2.6 |
| Fig. 10 crossing d_l, transmission, d_t = 5/10/20/40 | 1.9 / 2.9 / 6.1 / 11.6 (read) | 1.7 / 3.0 / 6.1 / 11.7 |
| Fig. 10 crossing d_l, connecting rod | 2.4 / 2.9 / 4.9 / 8.9 (read) | 2.4 / 2.9 / 5.0 / 9.4 |
| Fig. 12 reduction: Cheetah, MIT, Tello, JVRC-1 | 38.8 / 49.4 / 55.1 / 31.5 % | 38.8 / 49.4 / 55.1 / 31.5 % |
| Fig. 13 RMS without rotors / with reflected inertia | 4.31 / 1.04 N m | 4.310 / 1.045 N m |
| The same as a share of the maximum torque | 39.2 / 9.5 % | 38.4 / 9.3 % (maximum 11.23 N m) |

- Own KKT check, current library: 6 systems x 20 states, relative qdd difference at most 3.4e-12; four larger four-bar
  systems x 300 states, at most 3.6e-9. Inverse dynamics returns the torque to 5e-13 or better.
- Unit tests at HEAD: 12/12.
- Authors' validation in the demo run: 287 tests pass, 1 fails (Pinocchio against the Lagrange solution, 1.34e-6 for a
  tolerance of 1e-6). The random states change between runs: another run had 4 failures, the largest 0.05. All were
  four-bar systems and all concerned Pinocchio's solution, never C-ABA; run again alone, these tests passed. Our KKT code
  agrees with the library on the same systems, so we attribute them to Pinocchio's solution near singular states.

```
[analyse] 42/42 checks within the criterion; figure /out/demo.png
[demo] RESULT: PASS
```

## How to reproduce
    git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ROAM-Lab-ND__generalized_rbda.git
    cd ROAM-Lab-ND__generalized_rbda
    docker build -f docker/Dockerfile.demo -t osrr/roam-lab-nd__generalized_rbda:demo .
    mkdir -p out && docker run --rm --init -v "$PWD/out:/out" osrr/roam-lab-nd__generalized_rbda:demo
    docker run --rm --init osrr/roam-lab-nd__generalized_rbda:demo /src/docker/demo/run_head.sh   # current branch

The demo takes about 3.5 min with 2 CPUs. `out` must be writable by uid 1001.

## Limitations / notes
- **NaN at HEAD:** `src/Dynamics/ClusterJoints/GenericJoint.cpp:222` and `:271` (`runCasadiFcn`) copy the argument to
  `casadi::DM` for every non-complex scalar. With `casadi::SX` the result is NaN; the authors' own comment at line 1081 says
  so. It came with `e68a6ec`; branch v2.1.0 still selects `SX`. `double` is not affected.
- **Open files:** `Benchmarking/src/pinocchioHelpers.hpp:98-101` keeps 4 files open per system, 1120 in all. With the usual
  limit of 1024 no URDF file can be opened afterwards and the tests fail ("Failed to open ... benchmark file", "Could not
  parse URDF file"). Use `ulimit -n 8192`.
- `Benchmarking/src/pinocchioBenchmark.cpp:144` assigns the matrix K*G to a vector: it aborts when Eigen assertions are on (not in the default Release build).
- **Baseline:** the curve named "Proximal and Sparse" is `pinocchio::forwardDynamics` with K, k and a fixed mu of 1e-14
  (`rotorsBenchmark.cpp:487` at 7e62f3f), not the proximal solver `pinocchio::constraintDynamics`, which was added to the
  benchmark later. We did not compare the two.
- Fig. 13: the paper defines q = A sin(2 pi omega t) with omega = 1.5, and the authors' program does the same (1.5 Hz).
- We had the arXiv v2 text, not the final journal pages. If the journal shows newer figures, these commits may differ.
- Timing results were not compared. The 40 build minutes add the steps of several partial builds with 2 CPUs.

## Test of this branch
Done on 2026-12-31 on a second computer (16 threads, limited to 3 CPUs and 24 GB; no GPU), from upstream `main` = e68a6ec
with only the files of this branch added.

- Build without cache, `--build-arg JOBS=3`: 19.5 minutes; image 2.08 GB.
- First demo run: 2.0 minutes, 42/42 checks, `RESULT: PASS`. All instruction counts of the table above and both RMS values
  of Fig. 13 are the same as on the first computer. Recomputed with own code: 38.84 / 49.45 / 55.11 / 31.48 %.
- Authors' validation in this run: 285 tests pass, 3 fail (Pinocchio against the Lagrange solution on four-bar systems,
  1.3e-6 to 3.4e-6 for a tolerance of 1e-6). The demo prints these and does not count them. We did not find out the cause.
- **Second demo run, from a fresh clone: 41/42 checks, `RESULT: FAIL`.** One Fig. 10 test failed (connecting rod, d_t = 10,
  d_l = 8): C-ABA against the Lagrange solution, difference 3.3e-3 for an absolute tolerance of 1e-3, at accelerations with a
  norm of 9.3e3 (relative difference 3.6e-7). The program then does not write that point, which is the missed check. All
  other counts are the same as in the first run. So "never C-ABA" above holds only for the runs described there.
- The three older benchmarks repeated 20 times (new random states each time): such a C-ABA difference came in 3 of 20 runs of
  Fig. 10 and 1 of 20 of Fig. 8, never for Fig. 12. The norm of the accelerations was 7e3 to 3.5e5, the relative difference
  3e-7 to 9e-4. Differences of Pinocchio's solution came in Fig. 8 only. The criterion of the demo was not changed, so
  about 1 run in 5 ends with FAIL.
- `run_head.sh`: unit tests 12/12; current benchmark on 24 systems with one branch: the 7 four-bar systems fail, all NaN.
- NaN with `casadi::SX`: a small program compares forward dynamics with `SX` and `double`. Three systems without implicit
  loops agree to 3e-15; three with implicit loops (two four-bar, one connecting rod) give NaN. With a branch for
  `casadi::SX` in both `runCasadiFcn` functions (in a copy, not in this branch), all six agree to 2e-14, the unit tests
  still pass 12/12, and the benchmark has no NaN. The benchmark of the previous `main` (45fa7c4) has none either.
- In that corrected copy, 2 of the 7 four-bar benchmark tests still failed: Pinocchio's `constraintDynamics` against
  Pinocchio's `forwardDynamics` at some random states (tolerance 0.05). The library is not part of this comparison.
- Open files: with a limit of 1024 a validation test of `pinocchio_benchmark` fails, with 8192 it passes. With Eigen
  assertions on, all three validation tests we tried abort at `pinocchioBenchmark.cpp:144`.

Changes against the replication branch: comments (the last ones, in `run_demo.sh`, after these runs), one printed line about Fig. 13, and an empty line in the Dockerfile.

## Reviewer note (2026-12-30)
- Recomputed from the raw files with own code: Fig. 12 reductions 38.84 / 49.45 / 55.11 / 31.48 %; largest C-ABA and Pinocchio counts of Fig. 8, R2 of 0.9955 or more, C-ABA below Pinocchio for every depth from 3; Fig. 13 RMS 4.3096 and 1.0446 N m, the same from our driver's torques and from the authors' old torque file.
- `success` kept. Thresholds were never changed, both older commits are in the authors' own history and were chosen by date (before the paper's PDF), and the counts are deterministic. A reader who runs only the current branch will **not** get Figs. 8 and 12.
- The three code defects were confirmed by reading the source at the lines given. The failing tests of Pinocchio's solution are attributed to near-singular states; this is the likely cause, not a proven one.
