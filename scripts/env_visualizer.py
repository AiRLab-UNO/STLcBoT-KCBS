#!/usr/bin/env python3
"""
Environment-only visualizer (obstacles only, no CSpace).

- Draws obstacles from the 'obstacles' list in YAML:
    [type_id, center_x, center_y, half_width, half_height]

  where:
    type_id = 1 or 2 -> axis-aligned rectangle
    type_id = 3      -> circle (uses half_width as radius)

Usage:
  python3 viz_env.py --env /path/to/env.yaml
  python3 viz_env.py --env env.yaml --save env.png --dpi 200
"""

import argparse
from pathlib import Path
from typing import Tuple, Optional

import yaml
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches


def _load_env_yaml(path: str) -> dict:
    with open(path, "r") as f:
        return yaml.safe_load(f) or {}


def _obstacle_patch(ob, face_alpha: float = 0.3, color: str = "red") -> patches.Patch:
    """
    Build a matplotlib Patch from obstacle entry:
      [type_id, cx, cy, half_w, half_h]
    - For type_id 3 (circle), half_w is treated as radius.
    """
    if len(ob) < 5:
        raise ValueError(f"Obstacle must have 5 entries, got: {ob}")

    t, cx, cy, hw, hh = ob
    t = int(t)
    cx, cy, hw, hh = float(cx), float(cy), float(hw), float(hh)

    if t == 3:
        return patches.Circle((cx, cy), radius=hw, color=color, alpha=face_alpha, fill=True)
    elif t in (1, 2):
        return patches.Rectangle((cx - hw, cy - hh), 2 * hw, 2 * hh,
                                 color=color, alpha=face_alpha, fill=True)
    else:
        raise ValueError(f"Unknown obstacle type_id '{t}'. Expected 1/2 (rect) or 3 (circle).")


def visualize_environment(
    env_path: str,
    figsize: Tuple[int, int] = (12, 10),
    pad: float = 0.5,
    save_path: Optional[str] = None,
    dpi: int = 150,
    obstacle_alpha: float = 0.3,
    obstacle_color: str = "red",
):
    spec = _load_env_yaml(env_path)
    obstacles = spec.get("obstacles", []) or []

    fig, ax = plt.subplots(figsize=figsize)

    # Draw obstacles
    xs, ys = [], []
    for idx, ob in enumerate(obstacles):
        try:
            patch = _obstacle_patch(ob, face_alpha=obstacle_alpha, color=obstacle_color)
            ax.add_patch(patch)

            # Collect bounds for axis
            t, cx, cy, hw, hh = ob
            if int(t) == 3:
                xs.extend([cx - hw, cx + hw])
                ys.extend([cy - hw, cy + hw])
            else:
                xs.extend([cx - hw, cx + hw])
                ys.extend([cy - hh, cy + hh])

        except Exception as e:
            print(f"[warn] Skipping obstacle #{idx}: {e}")

    ax.set_title(f"Environment: {Path(env_path).name}")
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.axis("equal")
    ax.grid(True, alpha=0.4)

    # Fit axis limits
    if xs and ys:
        ax.set_xlim(min(xs) - pad, max(xs) + pad)
        ax.set_ylim(min(ys) - pad, max(ys) + pad)

    plt.tight_layout()

    if save_path:
        out = Path(save_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out, dpi=dpi, bbox_inches="tight")
        print(f"[info] Saved figure to: {out}")
        plt.close(fig)
    else:
        plt.show()


def main():
    parser = argparse.ArgumentParser(description="Visualize environment obstacles from YAML.")
    parser.add_argument("--env", required=True, type=str, help="Path to environment YAML.")
    parser.add_argument("--save", type=str, default=None, help="Optional path to save PNG.")
    parser.add_argument("--dpi", type=int, default=300, help="DPI for saved image.")
    parser.add_argument("--width", type=float, default=12.0, help="Figure width (inches).")
    parser.add_argument("--height", type=float, default=10.0, help="Figure height (inches).")
    parser.add_argument("--pad", type=float, default=0.5, help="Axis padding (units).")
    parser.add_argument("--ob-alpha", type=float, default=0.3, help="Obstacle face alpha.")
    args = parser.parse_args()

    visualize_environment(
        env_path=args.env,
        figsize=(args.width, args.height),
        pad=args.pad,
        save_path=args.save,
        dpi=args.dpi,
        obstacle_alpha=args.ob_alpha,
    )


if __name__ == "__main__":
    main()
