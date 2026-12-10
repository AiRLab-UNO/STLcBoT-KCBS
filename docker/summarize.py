"""Aggregate metrics.csv per (env, planner); exit 0 iff every planner solved >=1 run somewhere."""
import csv, sys, statistics as st
from collections import defaultdict
rows = list(csv.DictReader(open(sys.argv[1])))
g = defaultdict(list)
for r in rows:
    g[(r["env"], r["planner"])].append(r)
def m(v):
    return f"{st.mean(v):8.2f}" if v else "       -"
print(f"{'env':<11}{'planner':<8}{'success':>9}{'time[s]':>9}{'pathlen':>9}{'makespan':>9}{'SoC[s]':>9}")
solved = defaultdict(int)
for (e, p), rs in g.items():
    ok = [r for r in rs if r["success"] == "1"]
    solved[p] += len(ok)
    print(f"{e:<11}{p:<8}{len(ok):>4}/{len(rs):<4}"
          f"{m([float(r['planning_time_s']) for r in ok])}{m([float(r['path_length']) for r in ok])}"
          f"{m([float(r['makespan_s']) for r in ok])}{m([float(r['sum_of_costs_s']) for r in ok])}")
print("(time/pathlen/makespan/SoC = mean over successful runs)")
planners = sorted({r["planner"] for r in rows})
sys.exit(0 if all(solved[p] > 0 for p in planners) else 1)
