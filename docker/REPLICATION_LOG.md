---
venue: ICRA
year: 2026
repo: AiRLab-UNO__STLcBoT-KCBS
url: https://github.com/AiRLab-UNO/STLcBoT-KCBS
commit: 88a5589
paper: Multi-Robot Trajectory Planning via Constrained Bayesian Optimization and Local Cost Map Learning with STL-Based Conflict Resolution
languages: C++17 (vendored OMPL), Python (viz)
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/summarize.py, docker/plan_stats.py, docker/render_plan.py
base_image: ubuntu:24.04
gpu_required: "no"
data: bundled (test/*.yaml scenarios)
demo: 6 task/motion planner combos (KCBS/STLCBS/PP x RRT/BOW) on simple_4n, circle_4n, bugtrap_8n, forest_8n, 3 runs each, 10 s limit; single-robot BOW test; headless PNG of one plan
run_command: docker build --progress=plain -t osrr/airlab-uno__stlcbot-kcbs:demo . && docker run --rm --name osrr_stlbow --user $(id -u):$(id -g) -v $PWD/out:/out osrr/airlab-uno__stlcbot-kcbs:demo
result: success
result_detail: 72/72 runs solved (6 combos x 4 scenarios x 3); BOW cuts duration-based path length ~2.2-2.8x vs RRT (e.g. forest_8n 753-786 vs 1672-1784); planning 0.02-3.6 s; single-robot BOW 2/2; whole demo 53 s
fixes: limbo (header-only BO lib) missing from repo (gitignored) -> cloned resibots/limbo at pinned 43c67a6; BOW.h includes limbo experimental cboptimizer.hpp before limbo.hpp ('acquiopt' is not a member of 'limbo::tag') -> sed-patched cboptimizer.hpp to include limbo.hpp first; USE_NLOPT defined globally
image_size: 2.15 GB
build_minutes: 3
work_minutes: 35
date: "2026-12-05"
---

## Summary
The STL-BOW multi-robot planner (vendored OMPL + KCBS/STLCBS/PP task planners + RRT/BOW motion
planners) builds on Ubuntu 24.04 once the missing limbo library is supplied and a limbo include-order
problem is patched. A headless benchmark of all six combinations on four bundled scenarios solved
every run; BOW-based combinations give paths roughly 2-3x shorter (in duration) than RRT-based ones,
which matches what the paper says qualitatively. The single-robot BOW test passes as well.

## Repository
- C++17, CMake >= 3.27; `main.cpp` + `src/MultiRobotPlanner.cpp`, vendored OMPL in `ompl/` (with
  multirobot KCBS/STLCBS/PP, BOW planner, STLRom STL monitor). Deps: Eigen, yaml-cpp, Boost, NLopt, FCL, CCD, limbo.
- `test/*.yaml`: scenarios (simple/circle/bugtrap/forest/wall, 2-50 robots). No unit tests; the
  "tests" are these scenarios plus `single_robot/test/env{1,2}.yaml` for the single-robot BOW executable.
- `run.sh`, `run_all.sh` (10 seeds per env, metrics.csv), `viz/` matplotlib animation, `scripts/` analysis.
- No Dockerfile upstream, no ROS, no GPU, no neural networks.

## Steps
1. Read README/CMake. `CMakeLists.txt` adds `include/limbo` to the include path and
   `ompl/control/planners/bow/bow_param.h` includes `limbo/limbo.hpp`, but limbo is in `.gitignore`
   and not in the repo (although the only commit is called "limbo lib added").
2. Dockerfile on ubuntu:24.04 (cmake 3.28) with apt deps; limbo cloned at resibots/limbo
   43c67a6 (current master) into /opt/limbo, passed via `-DCMAKE_CXX_FLAGS=-I/opt/limbo/src`.
3. First build failed:
   `cboptimizer.hpp:81:111: error: 'acquiopt' is not a member of 'limbo::tag'` -- `BOW.h` includes
   `limbo/experimental/bayes_opt/cboptimizer.hpp` before anything that includes `boptimizer.hpp`.
   Fix (in Docker, on the downloaded limbo only): sed inserts `#include <limbo/limbo.hpp>` at the top of
   cboptimizer.hpp, and `-DUSE_NLOPT=` is passed globally so the NLopt optimizers that
   `bow_param.h` expects (`defaults::opt_nloptnograd`) are always compiled in, whatever the include order.
   Second build succeeded (about 3 min, OMPL compiled with -O3).
4. One-off STBOW run on simple_4n: solved in 0.05 s, `plan.txt` written (rows `x y theta v w dt`).
5. Wrote `docker/run_demo.sh`: copies each scenario with `solver_time` overridden, runs each planner
   N times in its own work dir (the binary writes spec_file.txt/plan.txt to CWD), parses
   "Total path length" / "Planning took", computes makespan and sum-of-costs from plan.txt
   (`plan_stats.py`), summarises (`summarize.py`), runs the single-robot BOW binary on both
   single_robot scenarios, renders one plan to PNG with the upstream `viz/TrajectoryVisualizer`
   (Agg backend), prints RESULT.
6. First run with simple_4n + circle_4n: all 36 runs solved in under 5 s total, so bugtrap_8n and
   forest_8n were added to the default set (also tried circle_12n: 12/12 solved). Final default run takes 53 s.
7. Outputs were root-owned on the bind mount -> documented `--user $(id -u):$(id -g)` (tested, works).

## Result
Final default run:
```
[demo] ---- benchmark summary ----
env        planner   success  time[s]  pathlen makespan   SoC[s]
simple_4n  KRRT       3/3       0.06  270.73   83.87  270.73
simple_4n  KBOW       3/3       0.03   95.73   27.73   95.73
simple_4n  STRRT      3/3       0.08  285.57   92.93  285.57
simple_4n  STBOW      3/3       0.05   94.93   28.80   94.93
simple_4n  PPRRT      3/3       0.14  246.27   75.77  246.27
simple_4n  PPBOW      3/3       0.09   92.80   26.13   92.80
circle_4n  KRRT       3/3       0.04  284.00   84.87  284.00
circle_4n  KBOW       3/3       0.02  106.13   28.53  106.13
circle_4n  STRRT      3/3       0.06  289.87   82.27  289.87
circle_4n  STBOW      3/3       0.02  109.07   28.80  109.07
circle_4n  PPRRT      3/3       0.11  266.30   78.30  266.30
circle_4n  PPBOW      3/3       0.07  107.47   30.67  107.47
bugtrap_8n KRRT       3/3       0.05  365.23   58.67  365.23
bugtrap_8n KBOW       3/3       1.01  176.00   37.03  176.00
bugtrap_8n STRRT      3/3       0.13  368.87   62.33  368.87
bugtrap_8n STBOW      3/3       0.81  199.83   40.70  199.83
bugtrap_8n PPRRT      3/3       0.16  388.57   61.17  388.57
bugtrap_8n PPBOW      3/3       2.93  185.17   38.13  185.17
forest_8n  KRRT       3/3       1.46 1672.03  260.67 1672.03
forest_8n  KBOW       3/3       0.54  753.13  125.03  753.13
forest_8n  STRRT      3/3       3.55 1724.43  261.77 1724.43
forest_8n  STBOW      3/3       0.51  760.83  153.27  760.83
forest_8n  PPRRT      3/3       3.44 1784.37  284.37 1784.37
forest_8n  PPBOW      3/3       1.61  785.77  145.93  785.77
(time/pathlen/makespan/SoC = mean over successful runs)

[demo] ---- single-robot BOW test (single_robot/test/env1.yaml, env2.yaml) ----
  [bow planner]: env env1 solution 1
  [bow planner]: env env1 solution 1
[demo] ---- rendering one successful plan to PNG (headless) ----
  wrote /out/plan_simple_4n_STBOW_run1.png
[demo] RESULT: PASS (all six combinations solved at least one run; single-robot BOW solved 2/2)
```
Extra run (ENVS="bugtrap_8n forest_8n circle_12n", RUNS=2): 36/36 solved; circle_12n path length
KRRT 873 / KBOW 332 / STRRT 794 / STBOW 314 / PPRRT 884 / PPBOW 323.
A rendered PNG of a bugtrap_8n STBOW plan looked plausible (8 robots reach their goals around the U-shaped obstacles).

## How to reproduce
```
git clone https://github.com/AiRLab-UNO/STLcBoT-KCBS.git
cd STLcBoT-KCBS
docker build --progress=plain -t osrr/airlab-uno__stlcbot-kcbs:demo .
docker run --rm --name osrr_stlbow --user $(id -u):$(id -g) -v $PWD/out:/out osrr/airlab-uno__stlcbot-kcbs:demo
# knobs: -e ENVS="simple_4n circle_12n" -e RUNS=10 -e SOLVER_TIME=30 -e PLANNERS="STBOW KRRT"
```
Outputs: `out/metrics.csv`, per-run logs/plan.txt in `out/work/<env>/<planner>/runN/`, PNG render.

## Limitations / notes
- "Path length" printed by the code is OMPL PathControl::length(), i.e. the summed trajectory
  duration in seconds over all robots (= sum of costs), not a Euclidean length; makespan is the max
  per-robot duration from plan.txt.
- Runs are not seeded (random each time); 3 runs per cell is far fewer than the paper's 10 seeds and
  larger scenarios (50 robots) were not run, so the numbers are a smoke-level benchmark, not a
  reproduction of the paper's tables. The stgcs baseline comparison was not run.
- BOW plans in plan.txt contain short branch stubs (visible in the PNG), which are counted in the durations.
- The single-robot env2.yaml has `name: "env1"`, hence both test lines print "env env1".
- limbo is pinned to current master (the authors' exact limbo version is unknown); the patch only
  changes include order.
