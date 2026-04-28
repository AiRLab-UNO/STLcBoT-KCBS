#!/usr/bin/env python3
"""
Benchmark panel plotter

Supports:
1) Flat CSV with columns like:
   Seed,EnvType,NumRobots,PathLength,PlanningTime,Success[,Planner]
   (EnvType → Environment, NumRobots → NumAgents)
   If Environment contains suffix like 'simple_8n', it will be split into:
     Environment='simple', NumAgents=8

2) Legacy directory layout:
   <root>/<environment_or_environment_8n>/<planner>/metrics.csv
   (parses '<env>_<X>n' into Environment=<env>, NumAgents=<X>)

Outputs one figure per environment:
- Row 1: Success Rate (%)
- Row 2: Planning Time (boxplots OR mean±std shaded lines)
- Row 3: Path Length (optional; same style as Row 2)

Usage:
  python bench_panel.py results.csv -o figs --planner-name BOW --style shadow --log-scale
  python bench_panel.py /path/to/results_root -o figs --style box
  python bench_panel.py results.csv --no-pathlen
"""

import os
import sys
import re
import argparse
from pathlib import Path
from typing import Optional, Tuple, List

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# =========================
# Default Config
# =========================
DPI = 300
INCLUDE_PATHLEN_ROW = True     # True → include Path Length row as 3rd panel
BAR_COLOR = "#1f77b4"          # success bars (only used in box style)
BOX_COLOR = "#1f77b4"          # box outlines & markers (box style)
ROT_DEG = 60                   # x tick label rotation
FIG_W = 14                     # figure width (inches)
ROW_H = 3.0                    # height per row (inches)
GROUP_PAD = 0.75               # (only for box style) horizontal gap between groups
STYLE = "shadow"               # 'box' or 'shadow' (default 'shadow')

# =========================
# Helpers
# =========================
_ENV_SUFFIX_RX = re.compile(r"^(?P<env>.+?)_(?P<num>\d+)n$", flags=re.IGNORECASE)

def parse_env_and_agents(name: str) -> Tuple[str, Optional[int]]:
    """
    Parse names like 'simple_8n' → ('simple', 8).
    If no match, return (name, None).
    """
    s = str(name).strip()
    m = _ENV_SUFFIX_RX.match(s)
    if m:
        env = m.group("env")
        try:
            num = int(m.group("num"))
        except ValueError:
            num = None
        return env, num
    return s, None

def extract_agent_count_from_env(env_name: str) -> Optional[int]:
    """Fallback: pull the first number from a string; returns None if no number."""
    m = re.search(r'(\d+)', str(env_name))
    return int(m.group(1)) if m else None

def coerce_success(series: pd.Series) -> pd.Series:
    if series.dtype == bool:
        return series
    return series.astype(str).str.strip().str.lower().isin(["true", "1", "yes", "y", "t"])

def compute_success_rate(g: pd.DataFrame) -> float:
    return 100.0 * g["Success"].mean() if len(g) else 0.0

def grouped_positions(n_groups: int, n_items: int, start=0.0, gap=GROUP_PAD) -> Tuple[np.ndarray, np.ndarray, float]:
    """(Box style) positions laid out as groups with spacing."""
    xs = []
    group_centers = []
    stride = n_items + gap
    for gi in range(n_groups):
        base = start + gi * stride
        group_centers.append(base + (n_items - 1) / 2.0)
        for ii in range(n_items):
            xs.append(base + ii)
    return np.array(xs), np.array(group_centers), stride

def draw_group_separators(ax, group_centers, stride):
    xmin, xmax = ax.get_xlim()
    for gc in group_centers:
        xline = gc + stride / 2.0
        if xmin < xline < xmax:
            ax.axvline(xline, color="k", lw=0.5, alpha=0.25)

def get_line_colors(n: int) -> List:
    import matplotlib.cm as cm
    return [cm.tab10(i % 10) for i in range(n)]

# =========================
# Loading
# =========================
def load_from_directory(results_dir: str) -> Optional[pd.DataFrame]:
    """Load legacy layout: <root>/<env or env_8n>/<planner>/metrics.csv."""
    rows = []
    for root, _, files in os.walk(results_dir):
        for f in files:
            if f != "metrics.csv":
                continue
            path = os.path.join(root, f)
            rel = os.path.relpath(path, results_dir)
            parts = rel.split(os.sep)
            if len(parts) < 2:
                continue

            env_dir, planner = parts[0], parts[1]
            env_clean, num_from_name = parse_env_and_agents(env_dir)

            try:
                df = pd.read_csv(path)
            except Exception as e:
                print(f"[load(dir)] error reading {path}: {e}")
                continue

            # Normalize columns
            rename_map = {}
            if "NumRobots" in df.columns and "NumAgents" not in df.columns:
                rename_map["NumRobots"] = "NumAgents"
            if "EnvType" in df.columns and "Environment" not in df.columns:
                rename_map["EnvType"] = "Environment"
            df = df.rename(columns=rename_map)

            # Environment: prefer explicit column, else from folder (parsed)
            if "Environment" not in df.columns or df["Environment"].isna().all():
                df["Environment"] = env_clean
            else:
                # If CSV has Environment like 'simple_8n', parse & split
                env_parsed, num_in_env = parse_env_and_agents(df["Environment"].iloc[0])
                if env_parsed != df["Environment"].iloc[0]:
                    df["Environment"] = env_parsed
                    if "NumAgents" not in df.columns or df["NumAgents"].isna().all():
                        df["NumAgents"] = num_in_env

            # NumAgents priority: column → parsed from env dir → extract numbers
            if "NumAgents" not in df.columns or df["NumAgents"].isna().any():
                if num_from_name is not None:
                    df["NumAgents"] = num_from_name
                else:
                    extracted = extract_agent_count_from_env(df["Environment"].iloc[0])
                    if extracted is not None:
                        df["NumAgents"] = extracted

            if "Planner" not in df.columns:
                df["Planner"] = planner

            if "Success" in df.columns:
                df["Success"] = coerce_success(df["Success"])
            else:
                df["Success"] = ~df.get("PathLength", pd.Series([np.nan] * len(df))).isna()

            rows.append(df)
            print(f"Loaded {env_clean}/{planner}: {len(df)} rows")

    if not rows:
        return None
    out = pd.concat(rows, ignore_index=True)
    print(f"[load(dir)] total rows: {len(out)}")
    return out

def _normalize_env_and_agents_columns(df: pd.DataFrame) -> pd.DataFrame:
    """Unify Environment + NumAgents; split suffix like 'simple_8n' if present."""
    # Rename to canonical
    rename_map = {}
    if "NumRobots" in df.columns and "NumAgents" not in df.columns:
        rename_map["NumRobots"] = "NumAgents"
    if "EnvType" in df.columns and "Environment" not in df.columns:
        rename_map["EnvType"] = "Environment"
    df = df.rename(columns=rename_map)

    if "Environment" not in df.columns:
        df["Environment"] = "env"

    # If Environment has suffix, split it
    env0 = str(df["Environment"].iloc[0])
    env_parsed, num_in_env = parse_env_and_agents(env0)
    if env_parsed != env0:
        df["Environment"] = env_parsed
        if "NumAgents" not in df.columns or df["NumAgents"].isna().all():
            df["NumAgents"] = num_in_env

    return df

def load_from_csv(csv_path: str, default_planner: str) -> pd.DataFrame:
    """Load a single flat CSV in the new format; parse env suffix if present."""
    df = pd.read_csv(csv_path)
    df = _normalize_env_and_agents_columns(df)

    if "Planner" not in df.columns:
        df["Planner"] = default_planner

    if "Success" in df.columns:
        df["Success"] = coerce_success(df["Success"])
    else:
        df["Success"] = ~df.get("PathLength", pd.Series([np.nan] * len(df))).isna()

    # Coerce NumAgents numeric if present
    if "NumAgents" in df.columns:
        df["NumAgents"] = pd.to_numeric(df["NumAgents"], errors="coerce")

    return df

def smart_load(input_path: str, default_planner: str) -> pd.DataFrame:
    if os.path.isdir(input_path):
        df = load_from_directory(input_path)
        if df is None:
            raise FileNotFoundError("No metrics.csv files found in directory.")
        return df
    if os.path.isfile(input_path):
        return load_from_csv(input_path, default_planner)
    raise FileNotFoundError(f"Input path not found: {input_path}")

# =========================
# Plotting (two styles)
# =========================
def plot_env_panel_box(
        df_env: pd.DataFrame,
        out_dir: str,
        include_pathlen_row: bool,
        bar_color: str = BAR_COLOR,
        box_color: str = BOX_COLOR,
        rot_deg: int = ROT_DEG,
        fig_w: float = FIG_W,
        row_h: float = ROW_H,
        group_pad: float = GROUP_PAD,
        dpi: int = DPI,
):
    """Original style: Success bars + boxplots."""
    planners = sorted(df_env["Planner"].unique())
    agents_list = sorted(df_env["NumAgents"].dropna().unique())
    n_planners = len(planners)
    n_groups = len(agents_list)

    if n_planners == 0 or n_groups == 0:
        print(f"[warn] Nothing to plot for environment={df_env['Environment'].iloc[0]}")
        return

    xs, group_centers, stride = grouped_positions(n_groups, n_planners, start=0.0, gap=group_pad)
    xticklabels = []
    for _ in agents_list:
        xticklabels.extend(planners)

    nrows = 2 + (1 if include_pathlen_row else 0)
    fig_h = row_h * nrows + 0.6
    fig, axes = plt.subplots(nrows=nrows, ncols=1, figsize=(fig_w, fig_h), sharex=True)
    if nrows == 1:
        axes = [axes]

    # Row 1: Success Rate
    ax1 = axes[0]
    success_vals = []
    for na in agents_list:
        for p in planners:
            cell = df_env[(df_env["NumAgents"] == na) & (df_env["Planner"] == p)]
            success_vals.append(compute_success_rate(cell))
    ax1.bar(xs, success_vals, color=bar_color, width=0.8)
    ax1.set_ylabel("Success Rate (%)")
    ax1.set_ylim(0, 105)
    ax1.set_yticks([0, 20, 40, 60, 80, 100])
    ax1.grid(axis="y", alpha=0.3)
    top = ax1.get_ylim()[1]
    for gc, na in zip(group_centers, agents_list):
        ax1.text(gc, top * 1.02, f"{int(na)} Agents", ha="center", va="bottom", fontsize=9)

    # Row 2: Planning Time (successful only)
    ax2 = axes[1]
    time_data = []
    for na in agents_list:
        for p in planners:
            cell = df_env[(df_env["NumAgents"] == na) & (df_env["Planner"] == p) & (df_env["Success"])]
            vals = cell["PlanningTime"].dropna().to_numpy() if "PlanningTime" in cell.columns else np.array([])
            time_data.append(vals if len(vals) else np.array([]))
    bp = ax2.boxplot(
        time_data, positions=xs, widths=0.7, patch_artist=True,
        showfliers=True,
        boxprops=dict(facecolor="white", edgecolor=box_color),
        medianprops=dict(color="red", linewidth=1.2),
        whiskerprops=dict(color=box_color),
        capprops=dict(color=box_color),
        flierprops=dict(marker="o", markersize=3, markerfacecolor="white", markeredgecolor=box_color, alpha=0.8),
    )
    for patch in bp["boxes"]:
        patch.set_edgecolor(box_color)
    ax2.set_ylabel("Computation Time (s)")
    ax2.grid(axis="y", alpha=0.3)

    # Row 3: Path Length (optional, successful only)
    if include_pathlen_row:
        ax3 = axes[2]
        len_data = []
        for na in agents_list:
            for p in planners:
                cell = df_env[(df_env["NumAgents"] == na) & (df_env["Planner"] == p) & (df_env["Success"])]
                vals = cell["PathLength"].dropna().to_numpy() if "PathLength" in cell.columns else np.array([])
                len_data.append(vals if len(vals) else np.array([]))
        bp2 = ax3.boxplot(
            len_data, positions=xs, widths=0.7, patch_artist=True,
            showfliers=True,
            boxprops=dict(facecolor="white", edgecolor=box_color),
            medianprops=dict(color="red", linewidth=1.2),
            whiskerprops=dict(color=box_color),
            capprops=dict(color=box_color),
            flierprops=dict(marker="o", markersize=3, markerfacecolor="white", markeredgecolor=box_color, alpha=0.8),
        )
        for patch in bp2["boxes"]:
            patch.set_edgecolor(box_color)
        ax3.set_ylabel("Path Length")
        ax3.grid(axis="y", alpha=0.3)

    axes[-1].set_xticks(xs)
    axes[-1].set_xticklabels(xticklabels, rotation=rot_deg, ha="right")
    for ax in axes:
        draw_group_separators(ax, group_centers, stride)

    env_name = str(df_env["Environment"].iloc[0])
    fig.suptitle(f"Benchmarks for the {env_name} Environment", y=0.995, fontsize=12)
    fig.tight_layout(rect=[0.02, 0.03, 0.98, 0.97])

    Path(out_dir).mkdir(parents=True, exist_ok=True)
    out_path = os.path.join(out_dir, f"bench_{env_name}.png")
    fig.savefig(out_path, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    print(f"[save] {out_path}")

def plot_env_panel_shadow(
        df_env: pd.DataFrame,
        out_dir: str,
        include_pathlen_row: bool,
        rot_deg: int = ROT_DEG,
        fig_w: float = FIG_W,
        row_h: float = ROW_H,
        dpi: int = DPI,
        log_scale: bool = False,   # NEW: option to log-scale time/length
):
    """Shadow style: Success bars + mean±std shaded lines with distinct markers/linestyles."""
    planners = sorted(df_env["Planner"].unique())
    agents_list = sorted(df_env["NumAgents"].dropna().unique())
    n_planners = len(planners)

    if n_planners == 0 or len(agents_list) == 0:
        print(f"[warn] Nothing to plot for environment={df_env['Environment'].iloc[0]}")
        return

    colors = get_line_colors(n_planners)
    linestyles = ["-", "--", "-.", ":"]
    markers = ["o", "s", "^", "D", "x", "P", "*", "v", "<", ">"]

    nrows = 2 + (1 if include_pathlen_row else 0)
    fig_h = row_h * nrows + 0.6
    fig, axes = plt.subplots(nrows=nrows, ncols=1, figsize=(fig_w, fig_h), sharex=True)
    if nrows == 1:
        axes = [axes]

    # ---------- Row 1: Success Rate (grouped bars by planner) ----------
    ax1 = axes[0]
    width = 0.8 / n_planners
    for pi, p in enumerate(planners):
        vals = []
        for na in agents_list:
            cell = df_env[(df_env["NumAgents"] == na) & (df_env["Planner"] == p)]
            vals.append(compute_success_rate(cell))
        xs = np.arange(len(agents_list)) + pi * width
        ax1.bar(xs, vals, width=width, label=p, color=colors[pi])
    ax1.set_ylabel("Success Rate (%)")
    ax1.set_xticks(np.arange(len(agents_list)) + width * (n_planners - 1) / 2)
    ax1.set_xticklabels([f"{int(na)} Agents" for na in agents_list])
    ax1.set_ylim(0, 105)
    ax1.legend(ncols=min(n_planners, 3), fontsize=9)
    ax1.grid(axis="y", alpha=0.3)

    # ---------- Helper to plot line+std ----------
    def plot_with_shadow(ax, y_col: str):
        xs = np.arange(len(agents_list))
        for pi, p in enumerate(planners):
            means, stds = [], []
            for na in agents_list:
                cell = df_env[(df_env["NumAgents"] == na) &
                              (df_env["Planner"] == p) &
                              (df_env["Success"])]
                vals = cell[y_col].dropna().to_numpy() if y_col in cell.columns else np.array([])
                means.append(np.nanmean(vals) if len(vals) else np.nan)
                stds.append(np.nanstd(vals) if len(vals) else 0.0)
            means, stds = np.array(means), np.array(stds)
            ax.plot(
                xs, means,
                linestyle=linestyles[pi % len(linestyles)],
                marker=markers[pi % len(markers)],
                color=colors[pi],
                label=p,
                linewidth=1.6,
                markersize=5
            )
            ax.fill_between(xs, means - stds, means + stds, alpha=0.2, color=colors[pi])

        ax.set_xticks(xs)
        ax.set_xticklabels([f"{int(na)} Agents" for na in agents_list], rotation=rot_deg, ha="right")
        ax.grid(axis="y", alpha=0.3)
        if log_scale:
            ax.set_yscale("log")

    # ---------- Row 2: Planning Time ----------
    ax2 = axes[1]
    plot_with_shadow(ax2, "PlanningTime")
    ax2.set_ylabel("Computation Time (s)")

    # ---------- Row 3: Path Length ----------
    if include_pathlen_row:
        ax3 = axes[2]
        plot_with_shadow(ax3, "PathLength")
        ax3.set_ylabel("Path Length")

    # ---------- Title ----------
    env_name = str(df_env["Environment"].iloc[0])
    fig.suptitle(f"Benchmarks for the {env_name} Environment", y=0.995, fontsize=12)
    fig.tight_layout(rect=[0.02, 0.03, 0.98, 0.97])

    Path(out_dir).mkdir(parents=True, exist_ok=True)
    out_path = os.path.join(out_dir, f"bench_{env_name}_shadow.png")
    fig.savefig(out_path, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    print(f"[save] {out_path}")

# =========================
# Driver
# =========================
def analyze(
        input_path: str,
        out_dir: Optional[str],
        include_pathlen_row: bool,
        default_planner: str,
        style: str,
        log_scale: bool,
):
    if out_dir is None:
        out_dir = os.path.join(os.path.dirname(os.path.abspath(input_path)), "paper_panels")

    df = smart_load(input_path, default_planner=default_planner)

    # Normalize env ordering (optional)
    env_order = {"empty": 0, "open": 0, "simple": 1, "narrow": 1, "complex": 2, "cluttered": 2}
    envs = sorted(df["Environment"].astype(str).unique(), key=lambda e: env_order.get(e.lower(), 10))

    # Coerce NumAgents numeric if present
    if "NumAgents" in df.columns:
        df["NumAgents"] = pd.to_numeric(df["NumAgents"], errors="coerce")

    for env in envs:
        df_env = df[df["Environment"].astype(str).str.lower() == str(env).lower()].copy()
        if style == "box":
            plot_env_panel_box(
                df_env,
                out_dir,
                include_pathlen_row=include_pathlen_row,
            )
        else:
            plot_env_panel_shadow(
                df_env,
                out_dir,
                include_pathlen_row=include_pathlen_row,
                log_scale=log_scale,
            )

    print(f"All done. Figures saved in: {out_dir}")

def build_argparser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Generate benchmark panels by environment.")
    p.add_argument(
        "input",
        help="Either a results directory (legacy layout) OR a CSV file (new format)."
    )
    p.add_argument(
        "-o", "--out",
        help="Output directory for figures. Default: <input_dir>/paper_panels (or CSV parent).",
        default=None
    )
    p.add_argument(
        "--no-pathlen",
        action="store_true",
        help="Disable the Path Length row (only Success + Time)."
    )
    p.add_argument(
        "--planner-name",
        default="Method",
        help="Default planner name if CSV has no 'Planner' column. (Default: 'Method')"
    )
    p.add_argument(
        "--style",
        choices=["box", "shadow"],
        default=STYLE,
        help="Plot style for time/length rows: 'box' for boxplots or 'shadow' for mean±std shaded lines (default: shadow)."
    )
    p.add_argument(
        "--log-scale",
        action="store_true",
        help="Use log scale on Y axes for time and length (shadow style only)."
    )
    return p

def main():
    parser = build_argparser()
    args = parser.parse_args()

    include_len = not args.no_pathlen

    if not (os.path.isdir(args.input) or os.path.isfile(args.input)):
        print(f"Error: '{args.input}' does not exist.")
        sys.exit(1)

    analyze(
        input_path=args.input,
        out_dir=args.out,
        include_pathlen_row=include_len,
        default_planner=args.planner_name,
        style=args.style,
        log_scale=args.log_scale,
    )

if __name__ == "__main__":
    main()
