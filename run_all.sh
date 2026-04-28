#!/usr/bin/env bash

BUILD="build"
EXE_FILE="STL_BOW_Lite"
ROOT_DIR=$(pwd)
RESULTS_DIR="$ROOT_DIR/results"
NUM_SEEDS=10

# ----------------------------
# Planners & Environments
# ----------------------------
planners=(
  "KRRT"
  "KBOW"
  "STRRT"
  "STBOW"
  "PPRRT"
  "PPBOW"
)

envs=(
#  "simple_2n.yaml"
#  "simple_4n.yaml"
#  "simple_6n.yaml"
#  "simple_8n.yaml"
#  "simple_10n.yaml"
#  "simple_12n.yaml"
#  "simple_50n.yaml"
#  "bugtrap_2n.yaml"
#  "bugtrap_4n.yaml"
#  "bugtrap_6n.yaml"
#  "bugtrap_8n.yaml"
#  "bugtrap_10n.yaml"
#  "bugtrap_12n.yaml"
#  "forest_2n.yaml"
#  "forest_4n.yaml"
#  "forest_6n.yaml"
#  "forest_8n.yaml"
#  "forest_10n.yaml"
#  "forest_12n.yaml"
#  "forest_50n.yaml"
#"circle_2n.yaml"
#"circle_4n.yaml"
#"circle_6n.yaml"
#"circle_8n.yaml"
#"circle_10n.yaml"
#"circle_12n.yaml"
#"circle_50n.yaml"
"bugtrap_50n.yaml"
)

# ----------------------------
# Args
# ----------------------------
# Usage: script.sh [planner_name|ALL] [specific_env.yaml]
ARG_PLANNER="${1:-ALL}"
SPECIFIC_ENV="$2"

# ----------------------------
# Helpers
# ----------------------------
get_planner_flags() {
    case "$1" in
        KRRT)   echo "--mp 0 --tp 0" ;;
        KBOW)   echo "--mp 1 --tp 0" ;;
        STRRT)  echo "--mp 0 --tp 1" ;;
        STBOW)  echo "--mp 1 --tp 1" ;;
        PPRRT)  echo "--mp 0 --tp 2" ;;
        PPBOW)  echo "--mp 1 --tp 2" ;;
        *)
            echo "Unknown planner: $1" >&2
            exit 1
            ;;
    esac
}

extract_env_info() {
    local env_file="$1"
    local base
    base=$(basename "$env_file" .yaml)

    local map_type
    map_type=$(echo "$base" | cut -d'_' -f1)
    local agent_str
    agent_str=$(echo "$base" | cut -d'_' -f2)
    local num_agents
    num_agents=$(echo "$agent_str" | sed 's/n//')

    echo "$map_type,$num_agents"
}

run_experiments_for_env() {
    local env_file="$1"
    local planner_name="$2"

    local env_path="$ROOT_DIR/test/$env_file"
    local env_name
    env_name=$(basename "$env_file" .yaml)

    local env_results_dir="$RESULTS_DIR/$env_name"
    local planner_results_dir="$env_results_dir/$planner_name"
    mkdir -p "$planner_results_dir"

    local csv_file="$planner_results_dir/metrics.csv"

    if [ ! -f "$env_path" ]; then
        echo "Error: Environment file $env_path not found."
        return 1
    fi

    # Extract env type + robots from filename
    local map_info map_type num_robots
    map_info=$(extract_env_info "$env_file")
    map_type=$(echo "$map_info" | cut -d',' -f1)
    num_robots=$(echo "$map_info" | cut -d',' -f2)

    echo "Running experiments:"
    echo "  Environment: $env_name"
    echo "  Planner: $planner_name"
    echo "  Type: $map_type"
    echo "  Number of Robots: $num_robots"
    echo "  Results will be saved to: $planner_results_dir"

    # CSV header (overwrite each run to keep it clean/reproducible)
    echo "Seed,EnvType,NumRobots,PathLength,PlanningTime,Success" > "$csv_file"

    cd "$BUILD" || return 1

    if [ ! -f "$EXE_FILE" ]; then
        echo "Error: $EXE_FILE not found in $BUILD directory."
        cd "$ROOT_DIR"
        return 1
    fi

    local PLANNER_FLAGS
    PLANNER_FLAGS=$(get_planner_flags "$planner_name")

    for SEED in $(seq 1 $NUM_SEEDS); do
        echo "Running $EXE_FILE (env: $env_name, planner: $planner_name, iteration: $SEED)"

        OUTPUT=$(./$EXE_FILE "$env_path" $PLANNER_FLAGS 2>&1)

        if echo "$OUTPUT" | grep -qi "No solution found\|STL-CBS: No solution found"; then
            echo "  Seed $SEED: No solution found"
            echo "$SEED,$map_type,$num_robots,,,false" >> "$csv_file"
            continue
        fi

        PATH_LENGTH=$(echo "$OUTPUT" | grep -i "Total path length" | awk '{print $4}')
        PLANNING_TIME=$(echo "$OUTPUT" | grep -i "Planning took" | awk '{print $3}')

        if [ -z "$PATH_LENGTH" ] || [ -z "$PLANNING_TIME" ]; then
            echo "Warning: Could not extract metrics for seed $SEED"
            echo "$SEED,$map_type,$num_robots,,,false" >> "$csv_file"
        else
            echo "$SEED,$map_type,$num_robots,$PATH_LENGTH,$PLANNING_TIME,true" >> "$csv_file"
            echo "  Seed $SEED: Path Length = $PATH_LENGTH, Planning Time = $PLANNING_TIME"
        fi
    done

    echo ""
    echo "Experiment completed for $env_name with planner $planner_name!"
    echo "Results saved to: $csv_file"

    local successful_runs total_runs success_rate
    successful_runs=$(awk -F',' 'NR>1 && $6=="true" {count++} END {print count+0}' "$csv_file")
    total_runs=$(awk -F',' 'NR>1 {count++} END {print count+0}' "$csv_file")
    success_rate=$(awk "BEGIN {if($total_runs>0) print ($successful_runs/$total_runs)*100; else print 0}")

    echo "Summary for $env_name / $planner_name:"
    echo "  Successful runs: $successful_runs/$total_runs ($success_rate%)"
    echo ""

    cd "$ROOT_DIR"
}

# ----------------------------
# Main
# ----------------------------
echo "========================================"
if [[ "$ARG_PLANNER" == "ALL" ]]; then
  echo "Starting experiments for planners: ${planners[*]}"
else
  # Validate single planner name
  if ! printf '%s\n' "${planners[@]}" | grep -qx "$ARG_PLANNER"; then
      echo "Unknown planner: $ARG_PLANNER"
      echo "Valid planners: ${planners[*]} or use 'ALL'"
      exit 1
  fi
  echo "Starting experiments for planner: $ARG_PLANNER"
fi
echo "========================================"

if [ -n "$SPECIFIC_ENV" ]; then
    echo "Running for specific environment: $SPECIFIC_ENV"
    if [[ "$ARG_PLANNER" == "ALL" ]]; then
        for planner in "${planners[@]}"; do
            echo ""
            echo "----------------------------------------"
            echo "Planner: $planner"
            run_experiments_for_env "$SPECIFIC_ENV" "$planner"
        done
    else
        run_experiments_for_env "$SPECIFIC_ENV" "$ARG_PLANNER"
    fi
else
    echo "Running for all environments: ${envs[*]}"
    if [[ "$ARG_PLANNER" == "ALL" ]]; then
        for env in "${envs[@]}"; do
            echo ""
            echo "Starting experiments for environment: $env"
            echo "----------------------------------------"
            for planner in "${planners[@]}"; do
                run_experiments_for_env "$env" "$planner"
            done
        done
    else
        for env in "${envs[@]}"; do
            echo ""
            echo "Starting experiments for environment: $env"
            echo "----------------------------------------"
            run_experiments_for_env "$env" "$ARG_PLANNER"
        done
    fi
fi

echo ""
echo "All experiments completed!"
echo ""
echo "CSV format: Seed,EnvType,NumRobots,PathLength,PlanningTime,Success"
echo "Note: Success=false for runs where no solution was found or metrics couldn't be extracted"
echo ""
echo "Final directory structure (per env ➜ per planner):"
if [ -n "$SPECIFIC_ENV" ]; then
    ENV_NAME=$(basename "$SPECIFIC_ENV" .yaml)
    echo "$RESULTS_DIR/"
    echo "├── $ENV_NAME/"
    if [[ "$ARG_PLANNER" == "ALL" ]]; then
        for planner in "${planners[@]}"; do
            echo "│   ├── $planner/"
            echo "│   │   └── metrics.csv"
        done
    else
        echo "│   └── $ARG_PLANNER/"
        echo "│       └── metrics.csv"
    fi
else
    echo "$RESULTS_DIR/"
    for env in "${envs[@]}"; do
        ENV_NAME=$(basename "$env" .yaml)
        echo "├── $ENV_NAME/"
        if [[ "$ARG_PLANNER" == "ALL" ]]; then
            for planner in "${planners[@]}"; do
                echo "│   ├── $planner/"
                echo "│   │   └── metrics.csv"
            done
        else
            echo "│   └── $ARG_PLANNER/"
            echo "│       └── metrics.csv"
        fi
    done
fi
