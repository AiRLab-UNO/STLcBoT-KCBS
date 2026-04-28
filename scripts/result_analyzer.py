#!/usr/bin/env python3
"""
Bench panel & paper-grid plotter (planner-specific line styles)
+ Env thumbnail column (optional) for grid mode.

DATA COMPAT:
- Flat CSV: Seed,EnvType,NumRobots,PathLength,PlanningTime,Success[,Planner]
  (aliases accepted: Runtime/ComputeTime -> PlanningTime; Cost/PathLen -> PathLength)
- Legacy dir: <root>/<environment_or_environment_8n>/<planner>/metrics.csv

MODES:
- panel (default): one figure per environment
- grid: one paper-style figure with rows=environments and columns:
        [Env thumbnail (optional)], Success Rate, Runtime (secs), Path Length

Examples:
  # Per-environment panels (your current behavior)
  python3 plot_bench.py results.csv -o figs --mode panel

  # Paper-style grid like the screenshot
  python3 plot_bench.py results.csv -o figs --mode grid --env-order empty simple complex

New in this version:
- Distinct line styles/markers per Planner in grid mode (see PLANNER_STYLE_MAP below).
  Unknown planners get a sensible default rotation of styles.
- Grid mode shows MEANS ONLY (no std/CI).
- Runtime column (grid) uses one global y-limit across environments (upper bound fixed to 1e2).
- Environment names are remapped: circle→ENV1, simple→ENV2, forest→ENV3, bugtrap→ENV4.
- **NEW:** Optional leftmost "Env" column rendering obstacle thumbnails from YAML
  via --env-specs (dir OR mapping file).
"""

import os
import sys
import re
import math
import argparse
import json
from pathlib import Path
from typing import Optional, Tuple, List, Dict, Any

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.patches as patches

try:
    import yaml  # only needed if you pass YAML env specs or mapping
    _HAVE_YAML = True
except Exception:
    _HAVE_YAML = False

# =========================
# Default Config
# =========================
DPI = 300
INCLUDE_PATHLEN_ROW = True  # panel mode: include Path Length row as 3rd panel
BAR_COLOR = "#1f77b4"       # success bars (panel mode)
BOX_COLOR = "#1f77b4"       # box outlines & markers (panel mode)
ROT_DEG = 60                # x tick label rotation (panel mode)
FIG_W = 14                  # panel-mode figure width (inches)
ROW_H = 3.0                 # panel-mode height per row (inches)
GROUP_PAD = 0.75            # horizontal gap between NumAgents groups (panel mode)
# Force categorical x-axis across all plots
ROBOT_COUNTS = [2, 4, 6, 8, 10, 12, 50]


# =========================
# Environment mapping
# =========================
ENV_NAME_MAP = {
    "circle": "ENV1",
    "simple": "ENV2",
    "forest": "ENV3",
    "bugtrap": "ENV4",
}

def remap_environments(df: pd.DataFrame) -> pd.DataFrame:
    df["Environment"] = df["Environment"].astype(str).map(
        lambda e: ENV_NAME_MAP.get(e.lower(), e)
    )
    return df

# =========================
# Planner-specific line styles (for GRID mode)
# =========================
PLANNER_STYLE_MAP: Dict[str, Dict[str, Any]] = {
    "KRRT":        {"linestyle": "-",               "marker": "o", "linewidth": 2.0, "color": "tab:orange"},
    "KBOW":        {"linestyle": "--",              "marker": "s", "linewidth": 2.0, "color": "tab:blue"},
    "STRRT":       {"linestyle": ":",               "marker": "^", "linewidth": 2.0, "color": "tab:cyan"},
    "STBOW":       {"linestyle": (0, (1, 1)),       "marker": "v", "linewidth": 2.0, "color": "tab:purple"},
    "PPBOW":       {"linestyle": (0, (5, 1, 1, 1)), "marker": "h", "linewidth": 2.0, "color": "tab:red"},
    "PPRRT":       {"linestyle": (0, (2, 1)),       "marker": ">", "linewidth": 2.0, "color": "tab:pink"},

    # STGCS family
    "RP+STGCS":    {"linestyle": "-",               "marker": "p", "linewidth": 2.0, "color": "tab:brown"},
    "SP+STGCS":    {"linestyle": "-.",              "marker": "*", "linewidth": 2.0, "color": "tab:purple"},  # 👈 boosted visibility
    "SP+STRRTStar": {"linestyle": (0, (3, 1, 1, 1)), "marker": "d", "linewidth": 2.0, "color": "tab:olive"},
    "PBS+STGCS":   {"linestyle": "--",              "marker": "<", "linewidth": 2.0, "color": "tab:green"},

}

_FALLBACK_LINESTYLES: List[Any] = ["-", "--", ":", "-.", (0, (1, 1)), (0, (3, 1, 1, 1)), (0, (5, 2)), (0, (5, 1, 1, 1))]
_FALLBACK_MARKERS = ["o", "s", "^", "D", "v", "P", "X", "*", "h", ">", "<"]

def style_for_planner(planner: str, idx: int) -> Dict[str, Any]:
    ps = PLANNER_STYLE_MAP.get(planner)
    if ps is not None:
        return ps
    # Fallback rotation
    return {
        "linestyle": _FALLBACK_LINESTYLES[idx % len(_FALLBACK_LINESTYLES)],
        "marker": _FALLBACK_MARKERS[idx % len(_FALLBACK_MARKERS)],
        "linewidth": 1.8,
    }

# =========================
# Helpers
# =========================
_ENV_SUFFIX_RX = re.compile(r"^(?P<env>.+?)_(?P<num>\d+)n$", flags=re.IGNORECASE)

def parse_env_and_agents(name: str) -> Tuple[str, Optional[int]]:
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
    m = re.search(r'(\d+)', str(env_name))
    return int(m.group(1)) if m else None

def coerce_success(series: pd.Series) -> pd.Series:
    if series.dtype == bool:
        return series
    return series.astype(str).str.strip().str.lower().isin(["true", "1", "yes", "y", "t"])

def compute_success_rate(g: pd.DataFrame) -> float:
    return 100.0 * g["Success"].mean() if len(g) else 0.0

def grouped_positions(n_groups: int, n_items: int, start=0.0, gap=GROUP_PAD) -> Tuple[np.ndarray, np.ndarray, float]:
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

# -------- aliases & normalization

def _normalize_env_and_agents_columns(df: pd.DataFrame) -> pd.DataFrame:
    """Unify Environment + NumAgents; split suffix like 'simple_8n' if present.
       Accept runtime/length aliases.
    """
    rename_map = {}
    if "NumRobots" in df.columns and "NumAgents" not in df.columns:
        rename_map["NumRobots"] = "NumAgents"
    if "EnvType" in df.columns and "Environment" not in df.columns:
        rename_map["EnvType"] = "Environment"
    # runtime aliases
    if "Runtime" in df.columns and "PlanningTime" not in df.columns:
        rename_map["Runtime"] = "PlanningTime"
    if "ComputeTime" in df.columns and "PlanningTime" not in df.columns:
        rename_map["ComputeTime"] = "PlanningTime"
    # path length aliases
    if "Cost" in df.columns and "PathLength" not in df.columns:
        rename_map["Cost"] = "PathLength"
    if "PathLen" in df.columns and "PathLength" not in df.columns:
        rename_map["PathLen"] = "PathLength"

    df = df.rename(columns=rename_map)

    if "Environment" not in df.columns:
        df["Environment"] = "env"

    env0 = str(df["Environment"].iloc[0])
    env_parsed, num_in_env = parse_env_and_agents(env0)
    if env_parsed != env0:
        df["Environment"] = env_parsed
        if "NumAgents" not in df.columns or df["NumAgents"].isna().all():
            df["NumAgents"] = num_in_env

    if "NumAgents" in df.columns:
        df["NumAgents"] = pd.to_numeric(df["NumAgents"], errors="coerce")

    return df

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

            df = _normalize_env_and_agents_columns(df)

            # Environment
            if "Environment" not in df.columns or df["Environment"].isna().all():
                df["Environment"] = env_clean

            # NumAgents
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
# Env thumbnail utilities (NEW)
# =========================

def _load_env_yaml(path: str) -> dict:
    if not _HAVE_YAML:
        raise RuntimeError("PyYAML is required to read env specs. Install `pyyaml` or use JSON mapping.")
    with open(path, "r") as f:
        return yaml.safe_load(f) or {}

def _obstacle_patch(
    ob,
    face_alpha: float = 0.55,
    facecolor: str = None,
    edgecolor: str = "black",
    lw: float = 0.8,
) -> patches.Patch:
    """
    Build a matplotlib Patch from obstacle entry (type_id, cx, cy, half_w, half_h).
    type_id 1/2 = axis-aligned rectangle, 3 = circle (half_w as radius).
    """
    if len(ob) < 5:
        raise ValueError(f"Obstacle must have 5 entries, got: {ob}")
    t, cx, cy, hw, hh = ob
    t = int(t)
    cx, cy, hw, hh = float(cx), float(cy), float(hw), float(hh)

    if t == 3:
        return patches.Circle(
            (cx, cy),
            radius=hw,
            facecolor=facecolor,
            edgecolor=edgecolor,
            linewidth=lw,
            alpha=face_alpha,
        )
    elif t in (1, 2):
        return patches.Rectangle(
            (cx - hw, cy - hh),
            2 * hw,
            2 * hh,
            facecolor=facecolor,
            edgecolor=edgecolor,
            linewidth=lw,
            alpha=face_alpha,
        )
    else:
        raise ValueError(f"Unknown obstacle type_id '{t}'. Expected 1/2 (rect) or 3 (circle).")


def _draw_env_thumbnail(
    ax,
    env_spec_path: Optional[str],
    env_name: str,
    pad: float = 0.5,
):
    """
    Draw a compact env preview into `ax` with boundary + colored obstacles,
    and put the env name as a label below the thumbnail.

    YAML/JSON schema:
      obstacles: [ [type_id, cx, cy, half_w, half_h], ... ]
      bounds: [xmin, ymin, xmax, ymax]   # optional
    """
    ax.set_aspect("equal", adjustable="box")
    # ax.set_xticks([]); ax.set_yticks([])
    ax.grid(False)
    ax.set_frame_on(True)

    spec = {}
    # Try to load spec (but don't return early; we still place the label)
    if env_spec_path and os.path.isfile(env_spec_path):
        try:
            if env_spec_path.lower().endswith((".yml", ".yaml")):
                spec = _load_env_yaml(env_spec_path)
            else:
                with open(env_spec_path, "r") as f:
                    spec = json.load(f)
        except Exception:
            # Show failure message in the center
            ax.text(0.5, 0.5, "Failed to\nread env", ha="center", va="center", fontsize=8, transform=ax.transAxes)
            spec = {}
    else:
        # Show missing message in the center
        ax.text(0.5, 0.5, "No env\nspec", ha="center", va="center", fontsize=8, transform=ax.transAxes)
        spec = {}

    obstacles = spec.get("obstacles", []) or []

    # Compute bounds
    bounds = spec.get("bounds", None)
    if bounds and len(bounds) == 4:
        xmin, ymin, xmax, ymax = map(float, bounds)
    else:
        xs, ys = [], []
        for ob in obstacles:
            try:
                t, cx, cy, hw, hh = ob
                if int(t) == 3:  # circle
                    xs.extend([cx - hw, cx + hw])
                    ys.extend([cy - hw, cy + hw])
                else:            # rect
                    xs.extend([cx - hw, cx + hw])
                    ys.extend([cy - hh, cy + hh])
            except Exception:
                continue
        if xs and ys:
            xmin, xmax = min(xs) - pad, max(xs) + pad
            ymin, ymax = min(ys) - pad, max(ys) + pad
        else:
            xmin, ymin, xmax, ymax = -1.0, -1.0, 1.0, 1.0  # fallback

    # Draw boundary
    ax.add_patch(
        patches.Rectangle(
            (xmin, ymin), xmax - xmin, ymax - ymin,
            facecolor="none", edgecolor="0.4", linewidth=1.0
        )
    )

    # Draw colored obstacles
    if obstacles:
        TYPE_COLORS = {1: "#1f77b4", 2: "#2ca02c", 3: "#d62728"}  # stable by type
        cycle = plt.rcParams.get("axes.prop_cycle", None)
        cycle_colors = (cycle.by_key().get("color", []) if cycle else []) or [
            "#1f77b4", "#ff7f0e", "#2ca02c", "#d62728",
            "#9467bd", "#8c564b", "#e377c2", "#7f7f7f",
            "#bcbd22", "#17becf"
        ]
        for i, ob in enumerate(obstacles):
            try:
                t = int(ob[0])
                facecolor = TYPE_COLORS.get(t, cycle_colors[i % len(cycle_colors)])
                patch = _obstacle_patch(
                    ob,
                    face_alpha=0.65,
                    facecolor="red",
                    edgecolor="black",
                    lw=0.8,
                )
                ax.add_patch(patch)
            except Exception:
                continue

    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)

    # --- Env name label BELOW the thumbnail (always shown)
    ax.text(
        0.5, -0.12, str(env_name),
        ha="center", va="top", transform=ax.transAxes,
        fontsize=9, fontweight="bold"
    )
    # show ticks & numbers
    ax.tick_params(axis="both", which="major", labelsize=7)
    ax.set_xlabel("", fontsize=7)
    ax.set_ylabel("", fontsize=7)


def _load_env_specs_arg(env_specs: Optional[str]) -> Dict[str, str]:
    """
    Interpret --env-specs argument:
      - directory: map {stem: fullpath} for *.yaml|*.yml|*.json
      - file     : parse JSON or YAML mapping {env_name: file_path}
      - None     : {}
    Keys are case-insensitive at lookup time.
    """
    if not env_specs:
        return {}
    p = Path(env_specs)
    mapping: Dict[str, str] = {}
    if p.is_dir():
        for ext in ("*.yaml", "*.yml", "*.json"):
            for f in p.glob(ext):
                mapping[f.stem] = str(f)
    elif p.is_file():
        text = p.read_text()
        try:
            mapping = json.loads(text)
        except Exception:
            if not _HAVE_YAML:
                raise RuntimeError("Install pyyaml to read YAML mapping files.")
            mapping = yaml.safe_load(text) or {}
        if not isinstance(mapping, dict):
            raise ValueError("--env-specs file must contain a mapping {env_name: path}.")
    else:
        raise FileNotFoundError(f"--env-specs path not found: {env_specs}")

    # normalize to absolute paths
    mapping = {str(k): str(Path(v).expanduser()) for k, v in mapping.items()}
    return mapping

def _resolve_env_spec_path(env_name: str, env_specs_map: Dict[str, str]) -> Optional[str]:
    """
    Try common keys: exact, lower, upper; also try reverse-remap names (ENV1->circle etc.).
    """
    keys = [env_name, env_name.lower(), env_name.upper(), env_name.capitalize()]
    # allow original names if using remapped ENV*
    reverse_map = {v: k for k, v in ENV_NAME_MAP.items()}
    if env_name in reverse_map:
        orig = reverse_map[env_name]
        keys += [orig, orig.lower(), orig.upper(), orig.capitalize()]
    for k in keys:
        if k in env_specs_map:
            return env_specs_map[k]
    # if filenames exist that match stem directly in same dir set (common case)
    # already handled by directory loader (stem keys)
    return None

# =========================
# PANEL PLOTTING (unchanged)
# =========================

def plot_env_panel(
        df_env: pd.DataFrame,
        out_dir: str,
        include_pathlen_row: bool = INCLUDE_PATHLEN_ROW,
        bar_color: str = BAR_COLOR,
        box_color: str = BOX_COLOR,
        rot_deg: int = ROT_DEG,
        fig_w: float = FIG_W,
        row_h: float = ROW_H,
        group_pad: float = GROUP_PAD,
        dpi: int = DPI,
):
    planners = sorted(df_env["Planner"].unique())
    # If NumAgents absent everywhere, treat as single group "unknown"
    if "NumAgents" not in df_env.columns or df_env["NumAgents"].isna().all():
        df_env = df_env.assign(NumAgents=-1)
        agents_list = [-1]
        agents_labels = ["(unspecified)"]
    else:
        agents_list = sorted(df_env["NumAgents"].dropna().unique())
        agents_labels = [f"{int(a)} Agents" for a in agents_list]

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
    for gc, label in zip(group_centers, agents_labels):
        ax1.text(gc, top * 1.02, label, ha="center", va="bottom", fontsize=9)

    # Row 2: Planning Time (successful only)
    ax2 = axes[1]
    time_data = []
    for na in agents_list:
        for p in planners:
            cell = df_env[(df_env["NumAgents"] == na) & (df_env["Planner"] == p) & (df_env["Success"] == True)]
            vals = cell["PlanningTime"].dropna().to_numpy() if "PlanningTime" in cell.columns else np.array([])
            time_data.append(vals if len(vals) else np.array([]))
    bp = ax2.boxplot(
        time_data, positions=xs, widths=0.7, patch_artist=True, showfliers=True,
        boxprops=dict(facecolor="white", edgecolor=BOX_COLOR),
        medianprops=dict(color="red", linewidth=1.2),
        whiskerprops=dict(color=BOX_COLOR),
        capprops=dict(color=BOX_COLOR),
        flierprops=dict(marker="o", markersize=3, markerfacecolor="white", markeredgecolor=BOX_COLOR, alpha=0.8),
    )
    for patch in bp["boxes"]:
        patch.set_edgecolor(BOX_COLOR)
    ax2.set_ylabel("Computation Time (s)")
    ax2.grid(axis="y", alpha=0.3)

    # Row 3: Path Length (optional, successful only)
    if include_pathlen_row:
        ax3 = axes[2]
        len_data = []
        for na in agents_list:
            for p in planners:
                cell = df_env[(df_env["NumAgents"] == na) & (df_env["Planner"] == p) & (df_env["Success"] == True)]
                vals = cell["PathLength"].dropna().to_numpy() if "PathLength" in cell.columns else np.array([])
                len_data.append(vals if len(vals) else np.array([]))
        bp2 = ax3.boxplot(
            len_data, positions=xs, widths=0.7, patch_artist=True, showfliers=True,
            boxprops=dict(facecolor="white", edgecolor=BOX_COLOR),
            medianprops=dict(color="red", linewidth=1.2),
            whiskerprops=dict(color=BOX_COLOR),
            capprops=dict(color=BOX_COLOR),
            flierprops=dict(marker="o", markersize=3, markerfacecolor="white", markeredgecolor=BOX_COLOR, alpha=0.8),
        )
        for patch in bp2["boxes"]:
            patch.set_edgecolor(BOX_COLOR)
        ax3.set_ylabel("Path Length")
        ax3.grid(axis="y", alpha=0.3)

    # X labels
    axes[-1].set_xticks(xs)
    axes[-1].set_xticklabels(xticklabels, rotation=ROT_DEG, ha="right")

    # Group separators
    for ax in axes:
        draw_group_separators(ax, group_centers, stride)

    # Title, save
    env_name = str(df_env["Environment"].iloc[0])
    fig.suptitle(f"Benchmarks for the {env_name} Environment", y=0.995, fontsize=12)
    fig.tight_layout(rect=[0.02, 0.03, 0.98, 0.97])

    Path(out_dir).mkdir(parents=True, exist_ok=True)
    out_path = os.path.join(out_dir, f"bench_{env_name}.png")
    fig.savefig(out_path, dpi=DPI, bbox_inches="tight")
    plt.close(fig)
    print(f"[save] {out_path}")

# =========================
# PAPER-STYLE GRID PLOTTING (means only; no std/CI)
# =========================

def series_by_planner(
        df: pd.DataFrame,
        metric: str,
        success_only: bool,
        agg: str = "mean",
        robot_counts: Optional[List[int]] = None,   # NEW
) -> Dict[str, Dict[str, np.ndarray]]:
    """
    Return per-planner series on categorical x = indices of ROBOT_COUNTS.

    - x are *indices* into `robot_counts` so ticks are equally spaced.
    - y are means (Success as fraction 0..1; caller can convert to %).
    """
    if robot_counts is None:
        robot_counts = ROBOT_COUNTS
    robot_to_idx = {v: i for i, v in enumerate(robot_counts)}

    out: Dict[str, Dict[str, np.ndarray]] = {}
    for planner, dfp in df.groupby("Planner"):
        xs_idx, ys = [], []
        for na, g in dfp.groupby("NumAgents"):
            # ignore robot counts we don't chart
            if na not in robot_to_idx:
                continue
            gg = g[g["Success"] == True] if success_only else g

            if metric == "Success":
                n = len(gg)
                y = gg["Success"].mean() if n > 0 else np.nan
            else:
                vals = gg.get(metric, pd.Series([], dtype=float)).dropna().to_numpy()
                y = getattr(np, agg)(vals) if len(vals) > 0 else np.nan

            xs_idx.append(robot_to_idx[na])
            ys.append(y)

        if xs_idx:
            order = np.argsort(xs_idx)
            out[planner] = {
                "x": np.array(xs_idx)[order],  # categorical indices
                "y": np.array(ys)[order],
            }
        else:
            out[planner] = {"x": np.array([]), "y": np.array([])}
    return out


def plot_paper_grid(
        df: pd.DataFrame,
        out_path: str,
        env_order: Optional[List[str]] = None,
        dpi: int = 300,
        success_fixed: bool = True,     # set False to allow per-env Success y-lims
        env_specs_map: Optional[Dict[str, str]] = None,  # NEW: mapping env->spec path
        show_env_column: bool = True,   # NEW: toggle env column
):
    # Row order
    robot_counts = ROBOT_COUNTS
    num_cats = len(robot_counts)
    cat_xlim = (-0.5, num_cats - 0.5)

    envs = sorted(
        df["Environment"].astype(str).unique(),
        key=lambda e: (env_order.index(e) if env_order and e in env_order else 999, e),
    )
    planners = sorted(df["Planner"].unique())

    # Columns: (optional Env), Success, Runtime, Path Length
    metric_cols = [
        ("Success",      "Success Rates",  dict(success_only=False, log=False)),
        ("PlanningTime", "Runtime (secs)", dict(success_only=True,  log=True)),
        ("PathLength",   "Path Length",    dict(success_only=True,  log=False)),
    ]

    have_env_col = show_env_column and (env_specs_map is not None)
    nrows = len(envs)
    ncols = len(metric_cols) + (1 if have_env_col else 0)

    fig_w = 3.2 * len(metric_cols) + (1.6 if have_env_col else 0.0) + 2.0
    fig_h = 2.8 * nrows + 1.2
    fig, axes = plt.subplots(nrows=nrows, ncols=ncols, figsize=(fig_w, fig_h), sharex=False)

    if nrows == 1 and ncols == 1:
        axes = np.array([[axes]])
    elif nrows == 1:
        axes = axes[np.newaxis, :]
    elif ncols == 1:
        axes = axes[:, np.newaxis]

    # ---- global runtime y-limits (success-only, >0), robust to outliers
    UPPER_RT = 1e2
    rt_ok = pd.Series(dtype=float)
    if "PlanningTime" in df.columns:
        rt = pd.to_numeric(df["PlanningTime"], errors="coerce")
        if "Success" in df.columns:
            rt = rt[df["Success"] == True]
        rt_ok = rt[np.isfinite(rt) & (rt > 0)]

    if len(rt_ok) == 0:
        global_runtime_ylim = (1e-2, UPPER_RT)
    else:
        lo_rt, hi_rt = np.nanpercentile(rt_ok.to_numpy(), [2, 98])
        pad = 0.08 * (hi_rt - lo_rt if hi_rt > lo_rt else 1.0)
        lo_rt = max(1e-2, lo_rt - pad)
        global_runtime_ylim = (lo_rt, UPPER_RT)  # hi fixed

    # -------- per-row x-lims (env-specific)
    xlims: List[Tuple[float, float]] = []
    for env in envs:
        dfe = df[df["Environment"] == env]
        xs = np.sort(dfe["NumAgents"].dropna().unique())
        if len(xs) == 0:
            xlims.append((0.0, 1.0))
        else:
            pad = 0.5 if len(xs) > 1 else 0.75
            xlims.append((xs.min() - pad, xs.max() + pad))

    # -------- per-(row, col) y-lims (env- & metric-specific)
    ylims: List[List[Tuple[Optional[float], Optional[float]]]] = [
        [(None, None) for _ in range(len(metric_cols))] for _ in range(nrows)
    ]

    for r, env in enumerate(envs):
        dfe = df[df["Environment"] == env]
        for c, (key, _, cfg) in enumerate(metric_cols):
            # Success fixed 0–100 unless success_fixed=False
            if key == "Success" and success_fixed:
                ylims[r][c] = (0, 105)
                continue
            # Fixed global y-limit for Runtime column (index 1 of metric_cols)
            if key == "PlanningTime":
                ylims[r][c] = global_runtime_ylim
                continue

            # Otherwise, compute env+metric-specific limits via spread (2–98%)
            series = series_by_planner(dfe, key, success_only=cfg["success_only"], robot_counts=robot_counts)
            vals = []
            for pl in planners:
                if pl not in series:
                    continue
                y = series[pl]["y"]
                if key == "Success":
                    y = 100 * y
                vals.extend(list(y[~np.isnan(y)]))

            if len(vals) == 0:
                ylims[r][c] = (None, None)
                continue

            vals = np.array(vals)
            if cfg.get("log", False):
                vals = vals[vals > 0]
                if len(vals) == 0:
                    ylims[r][c] = (None, None)
                    continue

            lo, hi = np.nanpercentile(vals, [2, 98])
            pad = 0.08 * (hi - lo if hi > lo else 1.0)
            lo = max(1e-12 if cfg.get("log", False) else 0.0, lo - pad)
            hi = hi + pad
            ylims[r][c] = (lo, hi)

    # -------- plotting
    for r, env in enumerate(envs):
        dfe = df[df["Environment"] == env]
        col_offset = 1 if have_env_col else 0

        # leftmost env thumbnail
        if have_env_col:
            ax_env = axes[r, 0]
            spec_path = _resolve_env_spec_path(env, env_specs_map)
            _draw_env_thumbnail(ax_env, spec_path, env_name=env)
            if r == 0:
                ax_env.set_title("Env", fontsize=10)

        # metric columns
        for c, (key, title, cfg) in enumerate(metric_cols):
            ax = axes[r, c + col_offset]
            series = series_by_planner(dfe, key, success_only=cfg["success_only"], robot_counts=robot_counts)

            for i, pl in enumerate(planners):
                if pl not in series:
                    continue
                sty = style_for_planner(pl, i)
                x = series[pl]["x"]
                y = series[pl]["y"]
                if key == "Success":
                    y = 100 * y  # plot as %
                ax.plot(
                    x, y,
                    linestyle=sty["linestyle"],
                    marker=sty["marker"],
                    lw=sty.get("linewidth", 1.8),
                    label=pl,
                )

            if r == 0:
                ax.set_title(title, fontsize=10)
            # if c == 0:
            #     # Put env label on the row (left margin)
            #     ax.set_ylabel(env, rotation=0, ha="right", va="center", labelpad=20, fontsize=10)

            # apply env-specific xlim
            ax.set_xlim(*cat_xlim)
            ax.set_xticks(range(num_cats))
            ax.set_xticklabels(robot_counts)
            # apply env+metric-specific/global ylim
            if key == "PlanningTime":
                ax.set_yscale("log")
                lo, hi = global_runtime_ylim
                ax.set_ylim(max(lo, 1e-12), 1e2)  # upper fixed
            else:
                lo, hi = ylims[r][c]
                if cfg.get("log", False):
                    ax.set_yscale("log")
                    if lo is not None and hi is not None:
                        ax.set_ylim(max(lo, 1e-12), hi)
                else:
                    if lo is not None and hi is not None:
                        ax.set_ylim(lo, hi)

            if key == "Success":
                ax.set_yticks([0, 20, 40, 60, 80, 100])

            ax.set_xlabel("Number of Robots")
            ax.grid(alpha=0.25)

    # single legend across top (reuse first metric axis)
    first_metric_ax = axes[0, (1 if have_env_col else 0)]
    handles, labels = first_metric_ax.get_legend_handles_labels()
    if handles:
        fig.legend(handles, labels, loc="upper center", ncols=min(len(labels), 5),
                   frameon=False, fontsize=9, bbox_to_anchor=(0.5, 1.02))

    fig.tight_layout(rect=[0.02, 0.02, 0.98, 0.95])
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    print(f"[saved] {out_path}")

# =========================
# Driver
# =========================

def analyze(input_path: str, out_dir: Optional[str], mode: str, include_pathlen_row: bool,
            default_planner: str, env_order_cli: Optional[List[str]],
            env_specs: Optional[str]):
    if out_dir is None:
        out_dir = os.path.join(os.path.dirname(os.path.abspath(input_path)), "paper_panels")

    df = smart_load(input_path, default_planner=default_planner)
    df = remap_environments(df)  # <-- apply ENV mapping

    # Optional environment ordering for panel mode
    # Recognize both original names and new ENV* labels
    default_env_order_map = {
        "env1": 0, "circle": 0,
        "env2": 1, "simple": 1,
        "env3": 2, "forest": 2,
        "env4": 3, "bugtrap": 3,
        "empty": 0, "open": 0, "narrow": 1, "complex": 2, "cluttered": 2,
    }
    envs_sorted = sorted(df["Environment"].astype(str).unique(),
                         key=lambda e: default_env_order_map.get(e.lower(), 10))

    # Coerce NumAgents numeric if present
    if "NumAgents" in df.columns:
        df["NumAgents"] = pd.to_numeric(df["NumAgents"], errors="coerce")

    if mode == "panel":
        for env in envs_sorted:
            df_env = df[df["Environment"].astype(str).str.lower() == str(env).lower()].copy()
            plot_env_panel(df_env, out_dir, include_pathlen_row=include_pathlen_row)
        print(f"Panels saved in: {out_dir}")
    else:
        out_path = os.path.join(out_dir, "paper_grid.png")
        env_specs_map = _load_env_specs_arg(env_specs) if env_specs else {}
        plot_paper_grid(
            df,
            out_path=out_path,
            env_order=env_order_cli,
            dpi=DPI,
            env_specs_map=env_specs_map if env_specs_map else None,
            show_env_column=bool(env_specs_map),
        )

def build_argparser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Generate benchmark plots (panel or paper-style grid) with optional leftmost environment thumbnails."
    )
    p.add_argument("input", help="A results directory (legacy) OR a CSV file (new format).")
    p.add_argument("-o", "--out", help="Output directory for figures.", default=None)
    p.add_argument("--mode", choices=["panel", "grid"], default="panel", help="Plot style to generate.")
    p.add_argument("--no-pathlen", action="store_true", help="(panel) Disable the Path Length row.")
    p.add_argument("--planner-name", default="Method", help="Default planner if CSV lacks 'Planner'.")
    p.add_argument("--env-order", nargs="*", default=None, help="(grid) Explicit row order, e.g., --env-order ENV1 ENV2 ENV3 ENV4")
    p.add_argument("--env-specs", type=str, default=None,
                   help="(grid) Path to env specs: a directory of *.yaml|*.yml|*.json (stems used as env names), "
                        "or a JSON/YAML mapping file {env_name: file_path}. Enables Env column.")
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
        mode=args.mode,
        include_pathlen_row=include_len,
        default_planner=args.planner_name,
        env_order_cli=args.env_order,
        env_specs=args.env_specs,
    )

if __name__ == "__main__":
    main()
