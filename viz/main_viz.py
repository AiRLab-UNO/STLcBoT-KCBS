import argparse
from pathlib import Path
from typing import List

from robot import Robot
from trajectory_visualizer import TrajectoryVisualizer


def load_robots_from_txt_file(path: str, robot_radius: float) -> List[Robot]:
    """
    Load all robots from a trajectory file like plan.txt.

    Format:
        Robot <id>
        x y theta v w dt
        ...
    """
    robots = []
    current_id = None
    current_lines = []

    with open(path, 'r') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue

            if line.startswith("Robot"):
                if current_id is not None and current_lines:
                    robots.append(Robot.from_txt_block(current_id, current_lines, robot_radius))
                current_id = int(line.split()[1])
                current_lines = []
            else:
                current_lines.append(line)

        if current_id is not None and current_lines:
            robots.append(Robot.from_txt_block(current_id, current_lines, robot_radius))

    return robots


def main(args):
    viz = TrajectoryVisualizer(spec_path=args.env)
    robots = load_robots_from_txt_file(args.filename, viz.robot_radius)

    # Infer a default video filename if user requested a video but didn't pass --video-out
    inferred_video_path = None
    if args.save_video != "none" and not args.video_out:
        suffix = ".mp4" if args.save_video == "mp4" else ".gif"
        inferred_video_path = Path(args.filename).with_suffix(suffix)
    else:
        inferred_video_path = Path(args.video_out) if args.video_out else None

    # Keep a reference to avoid "Animation was deleted without rendering anything."
    ani = viz.animate_trajectories(
        robots=robots,
        fps=args.fps,
        save_video=args.save_video,
        save_path=str(inferred_video_path) if inferred_video_path else None,
        dpi=args.dpi,
        save_frames=args.save_frames,
        frames_dir=args.frames_dir,
        frame_prefix=args.frame_prefix
    )
    # Optionally do something with `ani`, e.g., return it if integrating elsewhere.


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Visualize robot trajectories from a text file.")
    parser.add_argument(
        '--filename',
        type=str,
        default='/home/airlab/CppDev/STL-BOW-Lite/cmake-build-debug/plan.txt',
        help='Path to the trajectory file (e.g., plan.txt)'
    )
    parser.add_argument(
        '--env',
        type=str,
        default='/home/airlab/CppDev/STL-BOW-Lite/test/env3.yaml',
        help='Environment yaml for visualization (obstacles, robot_radius)'
    )
    parser.add_argument(
        '--save-video',
        choices=['none', 'mp4', 'gif'],
        default='none',
        help='Export animation as a video (mp4/gif) or not'
    )
    parser.add_argument(
        '--video-out',
        type=str,
        default=None,
        help='Output video filepath (defaults to filename with .mp4/.gif if not provided)'
    )
    parser.add_argument(
        '--save-frames',
        action='store_true',
        help='Also save every frame as a PNG'
    )
    parser.add_argument(
        '--frames-dir',
        type=str,
        default=None,
        help='Directory to save frames (default: ./frames)'
    )
    parser.add_argument(
        '--frame-prefix',
        type=str,
        default='frame',
        help='Filename prefix for frame PNGs'
    )
    parser.add_argument(
        '--fps',
        type=int,
        default=30,
        help='Frames per second for animation/video'
    )
    parser.add_argument(
        '--dpi',
        type=int,
        default=150,
        help='DPI for saved videos/frames'
    )
    parser.add_argument(
        '--radius-scale', type=float, default=1.0,
        help='Visual scale for robot radius (e.g., 0.5 makes robots appear half size)'
    )

    args = parser.parse_args()
    main(args)
