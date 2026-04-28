import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import hsv_to_rgb
import sys
sys.path.append("..")
from environment.env import Env, _animate_func_2d
from mrmp.pbs import PBS
import copy
def random_initial_points(num_points: int, x_range: (float, float), y_range: (float, float)) -> np.ndarray:
    """
    Generate random initial points within specified ranges.
    :param num_points: Number of points to generate
    :param x_range: Range for x-coordinates (min, max)
    :param y_range: Range for y-coordinates (min, max)
    :return: Array of shape (num_points, 2) with random points
    """
    return np.random.uniform(low=[x_range[0], y_range[0]], high=[x_range[1], y_range[1]], size=(num_points, 2))

# Python
def traj_planner(paths: list, offset: float = 500.0):
    print("Planning trajectories for paths: ", [path.shape for path in paths])

    # Deep copy so original paths stay intact
    paths_points = copy.deepcopy(paths)

    # Adjust start and goal points by sampling near original start and goal respectively
    for i in range(len(paths_points)):
        start = paths_points[i][0]
        goal = paths_points[i][-1]

        new_start = random_initial_points(1,
                                          (start[0] - offset, start[0] + offset),
                                          (start[1] - offset, start[1] + offset))[0]
        new_goal = random_initial_points(1,
                                         (goal[0] - offset, goal[0] + offset),
                                         (goal[1] - offset, goal[1] + offset))[0]

        paths_points[i][0] = new_start
        paths_points[i][-1] = new_goal

    # Environment construction
    # Adjust CSpace polygon to cover the area of starts and goals + some margin
    all_points = np.vstack(paths_points)
    min_xy = np.min(all_points, axis=0) - offset
    max_xy = np.max(all_points, axis=0) + offset

    # Create a rectangular polygon as the configuration space boundary
    cspace_poly = np.array([
        [min_xy[0], min_xy[1]],
        [max_xy[0], min_xy[1]],
        [max_xy[0], max_xy[1]],
        [min_xy[0], max_xy[1]]
    ])

    env = Env(name="formation", robot_radius=2.0, CSpace=[cspace_poly])

    tf = 500.0
    vlimit = 20
    T0s = np.zeros(len(paths_points))

    starts = [path[0] for path in paths_points]
    goals = [path[-1] for path in paths_points]

    # Adjust timeout to reasonable seconds (e.g. 20 seconds)
    timeout_secs = 2000

    sol, _ = PBS(env, tf, vlimit, starts, goals, T0s, timeout_secs=timeout_secs)

    if sol:
        max_cost = max(p.cost for p in sol)
        T = np.linspace(0, max_cost, 100)

        Pi = []
        for p in sol:
            sampled_states = np.array([p.lerp(t) for t in T])
            points = np.hstack([sampled_states[:, :2], sampled_states[:, 2:3]])  # [x, y, t]
            Pi.append(points)

        # Plot and animate
        ax = plt.gca()
        for i in range(len(paths_points)):
            # Plot each path using a distinct color
            ax.plot(paths_points[i][:, 0], paths_points[i][:, 1],
                     color=hsv_to_rgb([0.2 + 0.8 * (i / len(paths_points)), 0.8, 0.8]))


        # Draw environment boundary polygon(s)
        for poly in env.C_Space:
            poly_closed = np.vstack([poly, poly[0]])
            ax.plot(poly_closed[:, 0], poly_closed[:, 1], '-k', linewidth=1)

        dt = (T[1] - T[0]) / 10.0  # timestep between samples
        anim = _animate_func_2d(ax, env.robot_radius, env.lb, env.ub, Pi, dt=dt)

        plt.show()

    else:
        print("Error: No solution found.")


    #
    # for i in range(len(paths_points)):
    #     # Plot each path using a distinct color
    #     plt.plot(paths_points[i][:, 0], paths_points[i][:, 1],
    #              color=hsv_to_rgb([0.2 + 0.8 * (i / len(paths_points)), 0.8, 0.8]))
    #
    # plt.xlabel("x")
    # plt.ylabel("y")
    # plt.title("Trajectory Planner of AOI and generated paths")
    # plt.axis('equal')
    #
    # plt.show()