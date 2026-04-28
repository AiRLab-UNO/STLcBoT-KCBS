# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

**STL_BOW_Lite** is a Signal Temporal Logic (STL) guided multi-robot motion planning system. It combines:
- **Task-level planners** (high-level coordination): PP, KCBS, STLCBS
- **Motion-level planners** (low-level control): RRT, BOW (Bayesian Optimization Waypoint)

The planner hierarchy: high-level CBS-style planners decompose inter-robot conflicts; low-level planners (RRT/BOW) solve individual robot trajectories under unicycle dynamics on an SE2 state space.

## Build

```bash
cd build
cmake ..
make -j4
```

Requires CMake 3.27+, C++17. Key dependencies: Eigen3, yaml-cpp, Boost (filesystem, program_options, serialization, system), nlopt_cxx, FCL, CCD.

Main executables: `build/STL_BOW_Lite` (multi-robot), `build/STL_BOW_Lite_single_robot` (benchmarking).

## Running

```bash
# From repo root
./run.sh test/<scenario>.yaml [--tp TASK_PLANNER] [--mp MOTION_PLANNER]

# Task planner: 0=KCBS, 1=STLCBS (default), 2=PP
# Motion planner: 0=RRT, 1=BOW (default)
./run.sh test/circle_4n.yaml --tp 1 --mp 1

# Run all benchmarks
./run_all.sh
```

Output: `build/plan.txt` (robot trajectories), `build/spec_file.txt`.

## Test Scenarios

YAML config files in `test/` — naming convention: `<environment>_<N>n.yaml` where N is robot count.

- **simple**: open workspace, 2–50 robots
- **circle**: circular layout, 2–50 robots
- **bugtrap**: narrow passage, 2–50 robots
- **forest/wall**: cluttered environments

## Visualization & Analysis

```bash
# Visualize trajectory (requires matplotlib, numpy)
python viz/main_viz.py

# Save as video
./run.sh test/env.yaml --save-video mp4 --video-out /tmp/traj.mp4 --fps 30
./run.sh test/env.yaml --save-video gif --video-out /tmp/traj.gif

# Save PNG frames
./run.sh test/env.yaml --save-frames --frames-dir /tmp/frames

# Analyze benchmark results
python result_analyzer.py

# Visualize environment only
python env_visualizer.py
```

## Architecture

### Planner Dispatch (`src/MultiRobotPlanner.cpp`, `include/MultiRobotPlanner.h`)

Entry point that reads config, sets up per-robot `SpaceInformation` (SE2 state space + 2D velocity control), merges into multi-robot `SpaceInformation`, then dispatches to the selected task/motion planner combination.

### Task Planners (high-level, `ompl/multirobot/`)

| Planner | File | Description |
|---------|------|-------------|
| PP | `geometric/planners/pp/PP.h` | Prioritized Planning — sequential, no replanning |
| KCBS | `control/planners/kcbs/KCBS.h` | Kinodynamic Conflict-Based Search |
| STLCBS | `control/planners/stlcbs/STLCBS.h` | STL-constrained CBS; validates against STL specs via STLRom |

KCBS/STLCBS can merge conflicting robots into coupled subsystems when conflict resolution fails.

### Motion Planners (low-level, `ompl/control/planners/`)

| Planner | File | Description |
|---------|------|-------------|
| RRT | `rrt/RRT.h` | Sampling-based kinodynamic planner |
| BOW | `bow/BOW.h`, `bow/src/BOW.cpp` | Bayesian Optimization Waypoint planner using Limbo GP library |

### Collision Checking (`include/DemoStateValidityChecker.h`)

`myDemoStateValidityChecker`: dual-level checking:
1. **Static obstacles**: QuadTree spatial index (`olcUTIL_QuadTree.h`)
2. **Inter-robot**: disk-based collision with configurable radius

Robot dynamics: unicycle model in `DemoPropagateFunction`.

### STL Monitoring (`ompl/multirobot/control/planners/stlcbs/STLRom/`)

Embedded STL runtime monitor with parser, monitor, and transducer. Used by STLCBS to validate trajectories against temporal logic specifications.

### Configuration (`include/ParamManager.h`)

YAML-based parameter loading. Each test YAML specifies: workspace bounds, obstacle positions/sizes, per-robot start/goal poses, robot radius, planner timeouts, STL specifications.

## Key Files

```
include/
  MultiRobotPlanner.h          # Main orchestration interface
  ParamManager.h               # YAML config loader
  DemoStateValidityChecker.h   # Collision checking
src/
  MultiRobotPlanner.cpp        # Planner dispatch logic
ompl/
  control/planners/bow/        # BOW motion planner
  multirobot/control/planners/
    kcbs/KCBS.h                # Kinodynamic CBS
    stlcbs/STLCBS.h            # STL-guided CBS
    stlcbs/STLRom/             # STL monitoring library
  multirobot/geometric/planners/pp/PP.h
test/                          # YAML scenario configs
viz/
  main_viz.py                  # Visualization entry point
  trajectory_visualizer.py     # Visualization logic
result_analyzer.py             # Benchmark result analysis
```
