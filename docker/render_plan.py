"""Headless static render of a plan.txt using the upstream viz/ TrajectoryVisualizer."""
import sys
import matplotlib
matplotlib.use("Agg")
sys.path.insert(0, "/ws/viz")
from main_viz import load_robots_from_txt_file
from trajectory_visualizer import TrajectoryVisualizer
plan, env, out = sys.argv[1:4]
viz = TrajectoryVisualizer(figsize=(8, 8), spec_path=env)
robots = load_robots_from_txt_file(plan, viz.robot_radius)
viz.plot_static_trajectories(robots, save_path=out)
