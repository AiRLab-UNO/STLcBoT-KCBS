import numpy as np
import matplotlib.pyplot as plt

import time
import os, sys, pickle
sys.path.append(os.path.join(os.path.dirname(__file__), ".."))
try:
    from mrmp.pbs import PBS
    from baselines.rp_stgcs import sequential_planning as SP_STGCS  
    from baselines.sp_strrtstar import sequential_planning as SP_STRRTStar
    from environment import examples as ex
except:
    raise ImportError("You should run this script from the root directory")

def agent_length(p, vlimit=1.0):
    """
    Compute geometric path length from the solution object `p`.
    Falls back to cost * vlimit if coordinates are not exposed.
    """
    import numpy as np

    for attr in ["xy", "path", "points", "waypoints"]:
        if hasattr(p, attr):
            arr = np.asarray(getattr(p, attr))
            if arr.ndim == 2 and arr.shape[1] >= 2:
                xy = arr[:, :2]
                return np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()

    for attr in ["states", "nodes"]:
        if hasattr(p, attr):
            seq = getattr(p, attr)
            if len(seq) >= 2 and hasattr(seq[0], "x") and hasattr(seq[0], "y"):
                xy = np.array([[s.x, s.y] for s in seq], dtype=float)
                return np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()

    return p.cost * vlimit  # fallback

if __name__ == "__main__":
    env = ex.SIMPLE_ENV
    seed = 0
    vlimit = 1
    tmax = 50

    starts = [np.array([6.0, 2.5]),
              np.array([13.0, 2.5])
              ]
    goals  = [np.array([13.5, 17.5]),
              np.array([6.5, 17.5])
              ]
    T0s = [0.0, 1.0]
    
    ts = time.perf_counter()
    sol, _ = PBS(env, tmax, vlimit, starts, goals, T0s, 150, scaler_multiplier=3.0)
    # sol = SP+STRRT*(env, tmax=tmax, vlimit=vlimit, starts=starts, goals=goals, t0s=T0s, seed=seed, timeout_secs=150, use_CSpace=True)
    print("Solution time", time.perf_counter() - ts)
    print("SoC", sum([p.cost for p in sol]), "makespan", max([p.itvl.end for p in sol]))
    lengths = [agent_length(p, vlimit) for p in sol]
    print("Per-agent lengths:", [round(L, 3) for L in lengths])
    print("Total path length:", round(sum(lengths), 3))
    fig, ax = plt.subplots()
    env.animate_2d(ax, sol, draw_CSpace=True, save_anim=True)
    plt.show()


