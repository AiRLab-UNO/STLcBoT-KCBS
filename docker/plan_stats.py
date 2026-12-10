"""Print makespan, sum-of-costs (seconds, sum of the dt column) and robot count of a plan.txt."""
import sys
durs, cur = [], None
for line in open(sys.argv[1]):
    s = line.split()
    if not s:
        continue
    if s[0] == "Robot":
        cur = 0.0; durs.append(0.0); continue
    durs[-1] += float(s[-1])
print(f"{max(durs):.2f} {sum(durs):.2f} {len(durs)}")
