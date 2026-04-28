import time
import os
import numpy as np
import sys
import matplotlib.pyplot as plt

sys.path.append(os.path.join(os.path.dirname(__file__), ".."))
try:
    from mrmp.pbs import PBS
    from baselines.rp_stgcs import sequential_planning as SP_STGCS, randomized_prioritized_planning as RP_STGCS, \
        sequential_planning as SP_STGCS
    from baselines.sp_strrtstar import sequential_planning as SP_STRRTSTAR
    from baselines.sp_tprm import sequential_planning as SP_TPRM
    from mrmp.stgcs import STGCS
    from mrmp.utils import make_hpolytope
    from environment.env import Env, _animate_func_2d
except:
    raise ImportError("You should run this script from the root directory")
from process_waypoints import process_waypoints

def traj_planner(paths: list):
    print("Planning trajectories for paths: ", [path.shape for path in paths])
    timeout_secs = 10 # Timeout for each segment planning
    distance_interval = 5.0 # waypoints distance interval for interpolation
    tf = 20.0 # final time for the trajectories
    vlimit = 2 # velocity limit for the robots
    T_MAX = 20 # simulation speed depends on it
    padding = 1.0 # Add some padding to the boundaries
    robot_radius = 1.20 # radius of the robots
    workspace_extent = 60.0 # workspace extent for robots (minimax scaler)
    init_pos_offset = 1.5 # offset for random initial points


    # Deep copy so original paths stay intact
    paths_points = process_waypoints(paths, distance_interval, workspace_extent, init_pos_offset)
    all_points = np.vstack(paths_points)
    min_xy = np.min(all_points, axis=0)
    max_xy = np.max(all_points, axis=0)
    min_xy -= padding
    max_xy += padding

    # Create a rectangular polygon as the configuration space boundary
    cspace_poly = np.array([
        [min_xy[0], min_xy[1]],
        [max_xy[0], min_xy[1]],
        [max_xy[0], max_xy[1]],
        [min_xy[0], max_xy[1]]
    ])

    env = Env(name="formation", robot_radius=robot_radius, CSpace=[cspace_poly])

    # Plan trajectories for each segment
    n_robots = len(paths_points)
    Pi_total = [list() for _ in range(n_robots)]

    # Find maximum number of waypoints across all robots
    max_waypoints = max(len(path) for path in paths_points)

    current_time = 0.0
    # Process each waypoint transition
    for waypoint_idx in range(max_waypoints - 1):
        print(f"Planning segment {waypoint_idx + 1}/{max_waypoints - 1}")

        # Extract start and goal positions for this segment
        starts = []
        goals = []
        active_robots = []

        for robot_idx, path in enumerate(paths_points):
            if waypoint_idx < len(path) - 1:  # Robot has this transition
                starts.append(path[waypoint_idx])
                goals.append(path[waypoint_idx + 1])
                active_robots.append(robot_idx)

        if len(starts) == 0:
            print(f"No active robots for segment {waypoint_idx + 1}")
            continue

        print(f"Active robots for this segment: {active_robots}")
        print(f"Start positions: {starts}")
        print(f"Goal positions: {goals}")

        # Create environment constraints
        sets = [make_hpolytope(V) for V in env.C_Space]

        # Plan paths using PBS
        try:
            ts = time.perf_counter()
            T0s_active = np.zeros(len(starts))

            sol, _ = PBS(env, tf, vlimit, starts, goals, T0s_active, timeout_secs, scaler_multiplier=5)

            te = time.perf_counter()
            print(f"Planning time for segment {waypoint_idx + 1}: {te - ts:.2f}s")

            if sol is None or len(sol) == 0:
                print(f"Failed to find solution for segment {waypoint_idx + 1}")
                continue
            # Generate time-parameterized trajectories
            max_cost = max([p.cost for p in sol])
            T = np.linspace(0, max_cost, T_MAX)
            # Store trajectories for active robots
            for i, robot_idx in enumerate(active_robots):
                if i < len(sol):
                    pi = np.array([sol[i].lerp(t) for t in T])
                    # Add current time offset to trajectory timestamps
                    pi_with_time = np.array([np.hstack([x[:2], x[2] + current_time]) for x in pi])
                    Pi_total[robot_idx].extend(pi_with_time)

            # Update current time
            current_time += max_cost

        except Exception as e:
            print(f"Error planning segment {waypoint_idx + 1}: {e}")
            continue

    # Convert to numpy arrays
    Pi = [np.array(pi) if len(pi) > 0 else np.array([[0, 0, 0]]) for pi in Pi_total]

    print(f"Final trajectory lengths: {[len(pi) for pi in Pi]}")
    visualize_trajectories(Pi, env, paths_points)
    return Pi, env


def visualize_trajectories(Pi, env, paths_points=None):
    """
    Visualize the planned trajectories with animation.

    Args:
        Pi: List of trajectory arrays for each robot
        env: Environment object
        paths_points: Optional original waypoints for visualization
    """
    fig, ax = plt.subplots(figsize=(12, 8))
    ax.set_aspect('equal')

    # Plot environment boundaries
    for cspace in env.C_Space:
        boundary = np.vstack([cspace, cspace[0]])  # Close the polygon
        ax.plot(boundary[:, 0], boundary[:, 1], 'k-', linewidth=2, label='Environment boundary')

    # Plot waypoints if provided
    if paths_points is not None:
        colors = plt.cm.tab10(np.linspace(0, 1, len(paths_points)))
        for i, (path, color) in enumerate(zip(paths_points, colors)):
            if len(path) > 0:
                ax.plot(path[:, 0], path[:, 1], 'o--', color=color, markersize=8,
                        alpha=0.7, label=f'Robot {i} waypoints')
                # Mark start and end
                ax.plot(path[0, 0], path[0, 1], 's', color=color, markersize=10,
                        markeredgecolor='black', markeredgewidth=2)
                ax.plot(path[-1, 0], path[-1, 1], '*', color=color, markersize=12,
                        markeredgecolor='black', markeredgewidth=2)

    ax.legend()
    ax.grid(True, alpha=0.3)
    ax.set_title('Multi-Robot Trajectory Planning')

    # Create animation
    dt = 0.02
    try:
        anim = _animate_func_2d(ax, env.robot_radius, env.lb, env.ub, Pi, dt=dt)
        plt.show()
        return anim
    except Exception as e:
        print(f"Animation error: {e}")
        plt.show()
        return None
