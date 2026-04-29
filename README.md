# STL-BOW: Signal Temporal Logic Guided Multi-Robot Motion Planning
[![arXiv](https://img.shields.io/badge/arXiv-cs.RO%202604.22189-b31b1b.svg)](https://arxiv.org/abs/2604.22189)


A C++17 framework for coordinating multiple robots under Signal Temporal Logic (STL) constraints. It couples a high-level conflict resolution layer with a low-level kinodynamic motion planner, enabling scalable multi-robot planning in complex environments.

---

## Overview

The planner is organized in two layers:

**Task planners** (high-level, conflict resolution)
| Name | Flag | Description |
|------|------|-------------|
| KCBS | `--tp 0` | Kinodynamic Conflict-Based Search |
| STLCBS | `--tp 1` | STL-constrained CBS — validates plans against STL specifications |
| PP | `--tp 2` | Prioritized Planning — sequential, no replanning |

**Motion planners** (low-level, per-robot control)
| Name | Flag | Description |
|------|------|-------------|
| RRT | `--mp 0` | Kinodynamic Rapidly-exploring Random Tree |
| BOW | `--mp 1` | Bayesian Optimization Waypoint planner |

All six combinations (KRRT, KBOW, STRRT, STBOW, PPRRT, PPBOW) are supported and used in benchmarking.

---

## Dependencies

| Library | Notes |
|---------|-------|
| CMake ≥ 3.27 | Build system |
| C++17 compiler | GCC or Clang |
| Eigen3 ≥ 3.3 | Linear algebra |
| Boost | `filesystem`, `program_options`, `serialization`, `system` |
| yaml-cpp | Configuration loading |
| NLopt (`nlopt_cxx`) | Numerical optimization (BOW planner) |
| FCL + CCD | Collision detection |

Python packages for visualization: `matplotlib`, `numpy`, `pyyaml`.

---

## Build

```bash
mkdir -p build && cd build
cmake ..
make -j4
```

This produces two executables in `build/`:
- `STL_BOW_Lite` — multi-robot planner
- `STL_BOW_Lite_single_robot` — single-robot benchmarking

---

## Running

```bash
# Run with default planners (STLCBS + BOW) and open visualizer
./run.sh <scenario>.yaml

# Specify task and motion planners explicitly
./run.sh circle_4n.yaml --tp 1 --mp 1
```

The script runs the planner and then launches the Python visualizer automatically.

**Visualization options:**

```bash
# Save as MP4
./run.sh circle_4n.yaml --save-video mp4 --video-out /tmp/traj.mp4 --fps 30

# Save as GIF
./run.sh circle_4n.yaml --save-video gif --video-out /tmp/traj.gif --fps 20

# Save PNG frames
./run.sh circle_4n.yaml --save-frames --frames-dir /tmp/frames
```

Planner output is written to `build/plan.txt` (trajectories) and `build/spec_file.txt`.

---

## Test Scenarios

Scenario configs live in `test/`, named `<environment>_<N>n.yaml` where `N` is the number of robots.

| Environment | Description | Robot counts |
|-------------|-------------|--------------|
| `simple` | Open workspace | 2 – 50 |
| `circle` | Robots swap positions on a circle | 2 – 50 |
| `bugtrap` | Narrow passage environment | 2 – 50 |
| `forest` | Cluttered obstacle field | 2 – 50 |

Each YAML file specifies workspace bounds, start/goal poses, obstacle geometry, robot radius, and planner parameters (solver time, BOW sampling settings, merge bound, etc.).

---

## Benchmarking

Run all planner combinations across environments:

```bash
# Run all planners on all environments
./run_all.sh

# Run a specific planner on all environments
./run_all.sh STBOW

# Run a specific planner on one environment
./run_all.sh STBOW circle_4n.yaml
```

Planner codes: `KRRT`, `KBOW`, `STRRT`, `STBOW`, `PPRRT`, `PPBOW`.

Results are saved to `results/<env_name>/<planner>/metrics.csv` with columns: `Seed, EnvType, NumRobots, PathLength, PlanningTime, Success`. Each configuration is repeated for 10 random seeds by default.

Analyze and plot results:

```bash
python scripts/result_analyzer.py
python scripts/bench_fig.py
```

---

## Citation

If you use this code in your research, please cite:

```bibtex
@article{raxit2026multi,
  title={Multi-Robot Trajectory Planning via Constrained Bayesian Optimization and Local Cost Map Learning with STL-Based Conflict Resolution},
  author={Raxit, Sourav and Newaz, Abdullah Al Redwan and Fuentes, Jose and Padrao, Paulo and Cavalcanti, Ana and Bobadilla, Leonardo},
  journal={arXiv preprint arXiv:2603.05767},
  year={2026}
}
```

## Baseline Comparison

Results in the paper are compared against [stgcs](https://github.com/reso1/stgcs).

---

## Repository Structure

```
├── main.cpp                    # Entry point
├── include/                    # Headers (MultiRobotPlanner, ParamManager, collision checker)
├── src/                        # MultiRobotPlanner implementation
├── ompl/                       # Extended OMPL library
│   ├── control/planners/bow/   # BOW motion planner
│   └── multirobot/control/planners/
│       ├── kcbs/               # Kinodynamic CBS
│       └── stlcbs/             # STL-guided CBS + STLRom monitor
├── test/                       # YAML scenario configs
├── viz/                        # Python trajectory visualizer
├── scripts/                    # Plotting and analysis utilities
├── demos/                      # Demo videos
├── gui/                        # Interactive 2D environment editor (standalone)
├── single_robot/               # Single-robot benchmarking
└── run.sh / run_all.sh         # Convenience run scripts
```
