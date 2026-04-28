import matplotlib.pyplot as plt
import matplotlib.patches as patches
import matplotlib.animation as animation
import numpy as np
from typing import List, Tuple, Optional, Dict
import logging
import os
from pathlib import Path

from robot import Robot
from point import Point
import yaml


class TrajectoryVisualizer:
    """
    Class for visualizing robot trajectories using Matplotlib.
    """

    def __init__(self, figsize: Tuple[int, int] = (30, 24),
                 spec_path: Optional[str] = None, radius_scale: float = 1.0
                 ):
        """
        Initialize the visualizer.

        Args:
            figsize (Tuple[int, int], optional): Figure size (width, height)
        """
        self.logger = logging.getLogger(__name__)
        self.figsize = figsize
        self.radius_scale =radius_scale

        # Default colors for robots
        self.colors = [
            '#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd',
            '#8c564b', '#e377c2', '#7f7f7f', '#bcbd22', '#17becf'
        ]
        self.obstacles = []
        self.robot_radius = 0.05  # sensible default
        if spec_path is not None:
            try:
                with open(spec_path, 'r') as f:
                    spec = yaml.safe_load(f) or {}
                    obstacles = spec.get('obstacles', [])
                    self.robot_radius = spec.get('robot_radius', self.robot_radius)

                    for obstacle in obstacles:
                        # expected tuple/list: (type_id, x, y, w, h) where w/h are half-widths (scaled below)
                        if len(obstacle) < 5:
                            continue
                        type_id, x, y, w, h = obstacle
                        w = w * 2
                        h = h * 2
                        if type_id == 3:
                            # circle: use w as radius proxy (original data seems diameter-ish; preserving your logic)
                            self.obstacles.append(
                                patches.Circle(
                                    (x, y),
                                    radius=w,
                                    fill=True,
                                    alpha=0.2,
                                    color='red'
                                )
                            )
                        elif type_id in (1, 2):
                            self.obstacles.append(
                                patches.Rectangle(
                                    (x - w / 2, y - h / 2),
                                    w,
                                    h,
                                    fill=True,
                                    alpha=0.2,
                                    color='red'
                                )
                            )

            except Exception as e:
                self.logger.error(f"Error loading spec file: {e}")
                self.logger.warning("Using default colors and figsize; obstacles not loaded.")

    def plot_static_trajectories(self, robots: List[Robot], save_path: Optional[str] = None):
        """
        Create a static plot of robot trajectories.

        Args:
            robots (List[Robot]): List of robots to visualize
            save_path (str, optional): Path to save the plot image
        """
        fig, ax = plt.subplots(figsize=self.figsize)

        # Draw obstacles once
        for patch in self.obstacles:
            ax.add_patch(patch)

        # Plot each robot's trajectory
        for i, robot in enumerate(robots):
            color = self.colors[i % len(self.colors)]

            x_coords = [point.x for point in robot.path]
            y_coords = [point.y for point in robot.path]

            ax.plot(x_coords, y_coords, '-', color=color, label=f'Robot {robot.id}')
            ax.plot(x_coords[0], y_coords[0], 'o', color=color, markersize=10)
            ax.plot(x_coords[-1], y_coords[-1], 's', color=color, markersize=10)

            circle = patches.Circle(
                (x_coords[0], y_coords[0]),
                robot.radius * self.radius_scale,
                fill=True,
                alpha=0.2,
                color=color
            )
            ax.add_patch(circle)

        ax.set_xlabel('X Position')
        ax.set_ylabel('Y Position')
        ax.set_title('Robot Trajectories')
        ax.grid(True)
        ax.axis('equal')
        ax.legend()

        if save_path:
            fig.savefig(save_path, dpi=300, bbox_inches='tight')
            plt.close(fig)
        else:
            plt.tight_layout()
            plt.show()

    def animate_trajectories(
            self,
            robots: List[Robot],
            time_start: float = 0.0,
            time_end: Optional[float] = None,
            fps: int = 30,
            save_video: str = "none",          # "none" | "mp4" | "gif"
            save_path: Optional[str] = None,   # when saving video, file path; inferred if None
            dpi: int = 150,
            save_frames: bool = False,
            frames_dir: Optional[str] = None,
            frame_prefix: str = "frame"
    ):
        """
        Create an animation of robot trajectories, with optional export to video and/or frames.

        Args:
            robots: robots to animate
            time_start: start time
            time_end: end time (auto = max end_time)
            fps: frames per second
            save_video: "none", "mp4", or "gif"
            save_path: output filepath for video (if None, inferred)
            dpi: DPI for saving
            save_frames: if True, also save each frame as PNG
            frames_dir: directory to write frames into (default: ./frames)
            frame_prefix: file prefix for frames, e.g., frame_00001.png
        """
        if not robots:
            self.logger.warning("No robots to animate")
            return None

        if time_end is None:
            time_end = max(getattr(robot, "end_time", 0.0) for robot in robots)

        if time_end <= time_start:
            self.logger.warning("time_end <= time_start; nothing to animate")
            return None

        time_step = 1.0 / fps
        frames = int(np.floor((time_end - time_start) / time_step)) + 1

        fig, ax = plt.subplots(figsize=self.figsize)

        # Compute plot limits from all path points
        all_points = [p for r in robots for p in r.path]
        x_min = min(p.x for p in all_points) - 2
        x_max = max(p.x for p in all_points) + 2
        y_min = min(p.y for p in all_points) - 2
        y_max = max(p.y for p in all_points) + 2

        ax.set_xlim(x_min, x_max)
        ax.set_ylim(y_min, y_max)
        ax.set_xlabel('X Position')
        ax.set_ylabel('Y Position')
        ax.set_title('Robot Trajectory Animation')
        ax.grid(True)
        ax.axis('equal')

        # Draw obstacles once
        for patch in self.obstacles:
            ax.add_patch(patch)

        # Store artists per robot
        robot_artists: Dict[int, dict] = {}

        for i, robot in enumerate(robots):
            color = self.colors[i % len(self.colors)]
            x_coords = [pt.x for pt in robot.path]
            y_coords = [pt.y for pt in robot.path]

            path_line, = ax.plot(x_coords, y_coords, '-', color=color, alpha=0.3)
            start_point = ax.plot(x_coords[0], y_coords[0], 'o', color=color)[0]
            end_point = ax.plot(x_coords[-1], y_coords[-1], 's', color=color)[0]
            position_marker, = ax.plot([], [], 'o', color=color, markersize=8)

            circle = patches.Circle((0, 0), robot.radius * self.radius_scale, fill=True, alpha=0.3, color=color)
            ax.add_patch(circle)

            robot_artists[robot.id] = {
                'path_line': path_line,
                'start_point': start_point,
                'end_point': end_point,
                'position_marker': position_marker,
                'circle': circle
            }

        # Time text
        time_text = ax.text(
            0.02, 0.98, '',
            transform=ax.transAxes,
            ha='left', va='top',
            bbox=dict(boxstyle='round', facecolor='white', alpha=0.8)
        )

        # Update function
        def update(frame_idx: int):
            current_time = time_start + frame_idx * time_step
            time_text.set_text(f'Time: {current_time:.2f}s')

            for robot in robots:
                # If a robot hasn't started yet, skip until its start time
                if hasattr(robot, "start_time") and current_time < robot.start_time:
                    continue

                position = robot.get_position_at_time(current_time)
                ra = robot_artists[robot.id]
                ra['position_marker'].set_data([position.x], [position.y])
                ra['circle'].center = (position.x, position.y)

            artists = [time_text]
            for r_id, arts in robot_artists.items():
                artists.append(arts['position_marker'])
                artists.append(arts['circle'])
            return artists

        # If we're saving frames manually, prefer not to use blit for reliability
        use_blit = not save_frames

        ani = animation.FuncAnimation(
            fig, update, frames=frames, interval=1000 / fps,
            blit=use_blit, repeat=False
        )

        # ---- Export logic ----
        did_save_anything = False

        # Save video if requested
        sv = (save_video or "none").lower()
        if sv in ("mp4", "gif"):
            out_path = None
            if save_path:
                out_path = Path(save_path)
            else:
                # infer output path from choice
                out_name = f"trajectory.{sv}"
                out_path = Path(out_name)

            try:
                if sv == "mp4":
                    writer = animation.FFMpegWriter(fps=fps, metadata={"artist": "TrajectoryVisualizer"})
                else:
                    writer = animation.PillowWriter(fps=fps)

                ani.save(str(out_path), writer=writer, dpi=dpi)
                self.logger.info(f"Saved video to: {out_path}")
                did_save_anything = True
            except Exception as e:
                self.logger.error(f"Failed to save {sv} video ({out_path}): {e}")
                self.logger.error("Tip: ensure ffmpeg (for mp4) or pillow (for gif) is installed on your system/environment.")

        # Save frames if requested
        if save_frames:
            out_dir = Path(frames_dir or "frames")
            out_dir.mkdir(parents=True, exist_ok=True)
            # Manually step through frames, update, and save
            for f_idx in range(frames):
                update(f_idx)
                fig.canvas.draw()  # ensure render
                out_file = out_dir / f"{frame_prefix}_{f_idx:05d}.png"
                fig.savefig(out_file, dpi=dpi, bbox_inches='tight')
            self.logger.info(f"Saved {frames} frames to: {out_dir}")
            did_save_anything = True

        # Show interactively only if we didn't export anything
        if not did_save_anything:
            plt.tight_layout()
            plt.show()
        else:
            plt.close(fig)

        return ani
