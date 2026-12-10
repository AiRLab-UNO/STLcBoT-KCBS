#!/usr/bin/env bash
# Headless benchmark of the six task/motion planner combinations of STL-BOW.
# Env vars: ENVS, RUNS, SOLVER_TIME, PLANNERS, OUT (default /out or /tmp/out)
set -u
ROOT=/ws
EXE=$ROOT/build/STL_BOW_Lite
ENVS=${ENVS:-"simple_4n circle_4n bugtrap_8n forest_8n"}
RUNS=${RUNS:-3}
SOLVER_TIME=${SOLVER_TIME:-10}
PLANNERS=${PLANNERS:-"KRRT KBOW STRRT STBOW PPRRT PPBOW"}
OUT=${OUT:-/out}
mkdir -p "$OUT" 2>/dev/null || OUT=/tmp/out; mkdir -p "$OUT"
CSV=$OUT/metrics.csv
echo "env,planner,run,success,planning_time_s,path_length,makespan_s,sum_of_costs_s,num_robots" > "$CSV"

flags() { case "$1" in
  KRRT) echo "--tp 0 --mp 0";; KBOW) echo "--tp 0 --mp 1";;
  STRRT) echo "--tp 1 --mp 0";; STBOW) echo "--tp 1 --mp 1";;
  PPRRT) echo "--tp 2 --mp 0";; PPBOW) echo "--tp 2 --mp 1";; esac; }

echo "[demo] envs=($ENVS) planners=($PLANNERS) runs=$RUNS solver_time=${SOLVER_TIME}s"
for env in $ENVS; do
  work=$OUT/work/$env; mkdir -p "$work"
  # copy of the bundled scenario with a shorter solver time limit (upstream file untouched)
  sed -E "s/^solver_time:.*/solver_time: $SOLVER_TIME/" "$ROOT/test/$env.yaml" > "$work/$env.yaml"
  for p in $PLANNERS; do
    for r in $(seq 1 "$RUNS"); do
      d=$work/$p/run$r; mkdir -p "$d"; cd "$d"
      timeout $((SOLVER_TIME * 4 + 30)) "$EXE" "$work/$env.yaml" $(flags $p) > log.txt 2>&1
      rc=$?
      pl=$(grep -i "Total path length" log.txt | awk '{print $4}' | tail -1)
      pt=$(grep -i "Planning took" log.txt | awk '{print $3}' | tail -1)
      if [ -n "$pl" ] && [ -f plan.txt ]; then
        read ms soc nr < <(python3 "$ROOT/docker/plan_stats.py" plan.txt)
        echo "$env,$p,$r,1,$pt,$pl,$ms,$soc,$nr" >> "$CSV"
        printf "[run] %-10s %-6s #%d rc=%d SUCCESS t=%ss len=%s makespan=%s\n" "$env" "$p" "$r" "$rc" "$pt" "$pl" "$ms"
      else
        echo "$env,$p,$r,0,$pt,,,," >> "$CSV"
        printf "[run] %-10s %-6s #%d rc=%d FAIL t=%ss\n" "$env" "$p" "$r" "$rc" "$pt"
      fi
    done
  done
done
cd "$ROOT"

echo; echo "[demo] ---- benchmark summary ----"
python3 "$ROOT/docker/summarize.py" "$CSV"
bench_ok=$?

echo; echo "[demo] ---- single-robot BOW test (single_robot/test/env1.yaml, env2.yaml) ----"
single_ok=0
for e in env1 env2; do
  mkdir -p "$OUT/single/$e"; cd "$OUT/single/$e"
  timeout 120 "$ROOT/build/single_robot/STL_BOW_Lite_single_robot" "$ROOT/single_robot/test/$e.yaml" > log.txt 2>&1
  line=$(grep "\[bow planner\]" log.txt | tail -1); echo "  $line"
  echo "$line" | grep -q "solution 1" && single_ok=$((single_ok+1))
done
cd "$ROOT"

echo; echo "[demo] ---- rendering one successful plan to PNG (headless) ----"
first=$(awk -F, 'NR>1 && $4==1 && $2=="STBOW"{print $1"/"$2"/run"$3; exit}' "$CSV")
[ -z "$first" ] && first=$(awk -F, 'NR>1 && $4==1{print $1"/"$2"/run"$3; exit}' "$CSV")
if [ -n "$first" ]; then
  env=${first%%/*}
  MPLBACKEND=Agg timeout 300 python3 "$ROOT/docker/render_plan.py" "$OUT/work/$first/plan.txt" "$OUT/work/$env/$env.yaml" "$OUT/plan_${first//\//_}.png" \
    && echo "  wrote $OUT/plan_${first//\//_}.png"
fi

echo
if [ $bench_ok -eq 0 ] && [ $single_ok -ge 1 ]; then
  echo "[demo] RESULT: PASS (all six combinations solved at least one run; single-robot BOW solved $single_ok/2)"
else
  echo "[demo] RESULT: FAIL (bench_ok=$bench_ok single_ok=$single_ok)"
fi
