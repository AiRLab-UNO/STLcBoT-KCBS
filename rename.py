#!/usr/bin/env python3
import os

# Root results directory
root_dir = "/home/airlab/Cppdev/stlbow/results"

# Mapping of old planner names to new ones
rename_map = {
    "KBOW": "KcBOT",
    "STBOW": "STLcBOT",
    "PPBOW": "PPcBOT",
    "STRRT": "STLRRT"
}

for env_name in os.listdir(root_dir):
    env_path = os.path.join(root_dir, env_name)
    if not os.path.isdir(env_path):
        continue  # skip non-directories

    for planner_name in os.listdir(env_path):
        old_path = os.path.join(env_path, planner_name)

        if not os.path.isdir(old_path):
            continue  # skip files

        if planner_name in rename_map:
            new_name = rename_map[planner_name]
            new_path = os.path.join(env_path, new_name)

            print(f"Renaming: {old_path} -> {new_path}")
            os.rename(old_path, new_path)
