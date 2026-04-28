#!/usr/bin/env python3
"""
Unified MRMP solver runner (no visualization)

Supports:
- PBS+STGCS
- RP+STGCS
- SP+STGCS
- SP+TPRM
- SP+TPRM-C
- SP+STRRTStar
- SP+STRRTStar-C

Examples:
  # Run a single method
  python3 run_solvers.py --method PBS+STGCS

  # Run several methods
  python3 run_solvers.py --method PBS+STGCS --method SP+STGCS --seed 2 --timeout 180

  # Run all methods
  python3 run_solvers.py --all
"""

from __future__ import annotations
from typing import List, Tuple, Dict, Any
import argparse
import time
import os, sys, pickle
from dataclasses import dataclass

import numpy as np

# --- Project imports ----------------------------------------------------------
sys.path.append(os.path.join(os.path.dirname(__file__), ".."))
try:
    # Environments
    from environment import examples as ex

    # Solvers
    from mrmp.pbs import PBS
    from baselines.rp_stgcs import randomized_prioritized_planning as PP_STGCS
    from baselines.rp_stgcs import sequential_planning as SP_STGCS
    from baselines.sp_strrtstar import sequential_planning as SP_STRRTStar
    from baselines.sp_tprm import sequential_planning as SP_TPRM
except Exception as e:
    raise ImportError("You should run this script from the project root (so relative imports work).") from e


# --- Metrics helpers ----------------------------------------------------------
def agent_length(p, vlimit: float = 1.0) -> float:
    """
    Compute geometric path length for a single agent solution object `p`.
    Tries several common layouts; if not available, falls back to cost * vlimit.
    """
    # Array-like containers with explicit xy
    for attr in ["xy", "path", "points", "waypoints"]:
        if hasattr(p, attr):
            arr = np.asarray(getattr(p, attr))
            if arr.ndim == 2 and arr.shape[1] >= 2:
                xy = arr[:, :2]
                return float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())

    # Sequences of state objects with x,y fields
    for attr in ["states", "nodes"]:
        if hasattr(p, attr):
            seq = getattr(p, attr)
            if len(seq) >= 2 and hasattr(seq[0], "x") and hasattr(seq[0], "y"):
                xy = np.array([[s.x, s.y] for s in seq], dtype=float)
                return float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())

    # Cost fallback
    if hasattr(p, "cost"):
        return float(p.cost) * float(vlimit)
    return float("nan")


def agent_finish_time(p) -> float:
    """
    Try to extract an agent's finish time robustly.
    """
    if hasattr(p, "itvl") and hasattr(p.itvl, "end"):
        return float(p.itvl.end)
    for cand in ["t_end", "T", "t1", "time", "duration", "makespan"]:
        if hasattr(p, cand):
            try:
                return float(getattr(p, cand))
            except Exception:
                pass
    # As a last resort, 0.0 (so max over agents still works, but you'll notice)
    return 0.0


def compute_metrics(sol: List[Any], vlimit: float) -> Dict[str, Any]:
    if not sol:
        return {
            "success": False,
            "soc": float("inf"),
            "makespan": float("inf"),
            "per_agent_lengths": [],
            "total_path_length": float("inf"),
        }

    # Sum of costs if available, else sum of geometric lengths
    try:
        soc = float(sum(getattr(p, "cost", agent_length(p, vlimit)) for p in sol))
    except Exception:
        soc = float(sum(agent_length(p, vlimit) for p in sol))

    makespan = float(max(agent_finish_time(p) for p in sol))
    lengths = [float(agent_length(p, vlimit)) for p in sol]
    total_len = float(sum(lengths))

    return {
        "success": True,
        "soc": soc,
        "makespan": makespan,
        "per_agent_lengths": lengths,
        "total_path_length": total_len,
    }


# --- Solver wrappers ----------------------------------------------------------
@dataclass
class RunConfig:
    method: str
    env: Any
    tmax: float
    vlimit: float
    starts: List[np.ndarray]
    goals: List[np.ndarray]
    T0s: List[float]
    seed: int
    timeout_secs: float
    scaler_multiplier: float = 3.0
    max_ordering_trials: int = 1000
    use_cspace: bool | None = None
    tprm_coupled: bool | None = None


def run_solver(cfg: RunConfig) -> Tuple[List[Any], Dict[str, Any]]:
    """
    Calls the appropriate backend with a unified signature.
    Returns (solution_list, extra_info_dict).
    """
    method = cfg.method.upper()

    if method == "PBS+STGCS":
        # PBS returns (solution, extra)
        sol, extra = PBS(
            cfg.env, cfg.tmax, cfg.vlimit,
            cfg.starts, cfg.goals, cfg.T0s,
            timeout_secs=cfg.timeout_secs,
            scaler_multiplier=cfg.scaler_multiplier
        )
        return sol, {"extra": extra}

    if method == "RP+STGCS":
        sol, extra = PP_STGCS(
            cfg.env, cfg.tmax, cfg.vlimit,
            cfg.starts, cfg.goals, cfg.T0s,
            seed=cfg.seed,
            max_ordering_trials=cfg.max_ordering_trials,
            timeout_secs=cfg.timeout_secs
        )
        return sol, {"extra": extra}

    if method == "SP+STGCS":
        # Many repos return (solution, num_edges); accept either
        out = SP_STGCS(
            cfg.env, cfg.tmax, cfg.vlimit,
            cfg.starts, cfg.goals, cfg.T0s,
            cfg.timeout_secs
        )
        if isinstance(out, tuple) and len(out) == 2:
            sol, num_edges = out
            return sol, {"num_edges": num_edges}
        return out, {}

    if method == "SP+TPRM" or method == "SP+TPRM-C":
        coupled = (method == "SP+TPRM-C")
        sol = SP_TPRM(
            cfg.env, cfg.tmax, cfg.vlimit,
            cfg.starts, cfg.goals, cfg.T0s,
            cfg.seed, cfg.timeout_secs, coupled
        )
        return sol, {"coupled": coupled}

    if method == "SP+STRRTSTAR" or method == "SP+STRRTSTAR-C":
        use_cspace = (method == "SP+STRRTSTAR-C")
        # Some forks accept kwargs, some positional — try kwargs first, then fallback
        try:
            sol = SP_STRRTStar(
                cfg.env, cfg.tmax, cfg.vlimit,
                cfg.starts, cfg.goals, cfg.T0s,
                cfg.seed, cfg.timeout_secs,
                use_CSpace=use_cspace
            )
        except TypeError:
            sol = SP_STRRTStar(
                cfg.env, cfg.tmax, cfg.vlimit,
                cfg.starts, cfg.goals, cfg.T0s,
                cfg.seed, cfg.timeout_secs, use_cspace
            )
        return sol, {"use_cspace": use_cspace}

    raise ValueError(f"Unknown method: {cfg.method}")


# --- CLI / main ---------------------------------------------------------------
ALL_METHODS = [
    "PBS+STGCS",
    "RP+STGCS",
    "SP+STGCS",
    # "SP+TPRM",
    # "SP+TPRM-C",
    "SP+STRRTStar",
    "SP+STRRTStar-C",
]


def main():
    ap = argparse.ArgumentParser(description="Run MRMP solvers (no visualization).")
    ap.add_argument("--method", action="append", choices=ALL_METHODS,
                    help="Method to run (can be repeated).")
    ap.add_argument("--all", action="store_true", help="Run all methods.")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=150.0)
    ap.add_argument("--vlimit", type=float, default=1.0)
    ap.add_argument("--tmax", type=float, default=50.0)
    ap.add_argument("--env", type=str, default="SIMPLE_ENV",
                    help="Environment constant from environment.examples (e.g., SIMPLE_ENV).")
    ap.add_argument("--scaler-multiplier", type=float, default=3.0,
                    help="PBS scaler_multiplier.")
    ap.add_argument("--save-pickle", type=str, default="",
                    help="If set, save a pickle with all results to this path.")
    args = ap.parse_args()

    # Resolve environment by name from environment.examples
    if not hasattr(ex, args.env):
        raise ValueError(f"environment.examples has no attribute '{args.env}'")
    env = getattr(ex, args.env)

    # Example start/goal/T0s (customize as needed or wire your own loader)
    # You can replace these with env-provided ones if your env exposes them.
    starts = [np.array([6.0, 2.5]),
              np.array([2.5, 6.0]),
              np.array([13.5, 17.5]),
              np.array([17.5, 13.5]),
              np.array([2.5, 13.0]),
              np.array([6.5, 17.5]),
              np.array([17.5, 7.5]),
              np.array([13.0, 2.5]),
              np.array([4.0, 16.0]),
              np.array([16.0, 16.0]),
              np.array([5.0, 3.0]),
              np.array([16.0, 6.0])
]
    goals  = [np.array([13.5, 17.5]),
              np.array([17.5, 13.5]),
              np.array([6.0, 2.5]),
              np.array([2.5, 6.0]),
              np.array([17.5, 7.5]),
              np.array([13.0, 2.5]),
              np.array([2.5, 13.0]),
              np.array([6.5, 17.5]),
              np.array([16.0, 4.0]),
              np.array([4.0, 4.0]),
              np.array([17.0, 15.0]),
              np.array([3.0, 15.0])

]
    T0s    = [0.0, 0.0,0.0, 0.0,0.0, 0.0,0.0, 0.0,0.0, 0.0,0.0, 0.0]

    methods = ALL_METHODS if args.all else (args.method or ["PBS+STGCS"])

    all_results: Dict[str, Dict[str, Any]] = {}

    for m in methods:
        print(f"\n=== Running {m} ===")
        cfg = RunConfig(
            method=m,
            env=env,
            tmax=args.tmax,
            vlimit=args.vlimit,
            starts=starts,
            goals=goals,
            T0s=T0s,
            seed=args.seed,
            timeout_secs=args.timeout,
            scaler_multiplier=args.scaler_multiplier,
        )

        ts = time.perf_counter()
        try:
            sol, extra = run_solver(cfg)
        except Exception as e:
            print(f"[{m}] ERROR during solve: {e}")
            all_results[m] = {"success": False, "error": str(e)}
            continue
        elapsed = time.perf_counter() - ts

        metrics = compute_metrics(sol, args.vlimit)
        metrics.update({
            "method": m,
            "seed": args.seed,
            "elapsed_sec": elapsed,
            "num_agents": len(sol) if sol else 0,
        })
        if extra:
            metrics["extra"] = extra

        all_results[m] = metrics

        # Pretty print
        if metrics["success"]:
            print(f"[{m}] time: {metrics['elapsed_sec']:.3f}s | "
                  f"SoC: {metrics['soc']:.3f} | makespan: {metrics['makespan']:.3f}")
            print(f"[{m}] per-agent lengths: {[round(L, 3) for L in metrics['per_agent_lengths']]}")
            print(f"[{m}] total path length: {metrics['total_path_length']:.3f}")
        else:
            print(f"[{m}] FAILED to find solution.")

    # Optional: save everything
    if args.save_pickle:
        try:
            with open(args.save_pickle, "wb") as f:
                pickle.dump(all_results, f)
            print(f"\nSaved results to {args.save_pickle}")
        except Exception as e:
            print(f"\nWARNING: failed to save pickle to {args.save_pickle}: {e}")


if __name__ == "__main__":
    main()
