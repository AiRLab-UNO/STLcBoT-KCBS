import numpy as np
from sklearn.preprocessing import MinMaxScaler
def sample_n_safe_points(initial_location, robot_radius, n_points):
    """
    Samples n_points near the initial location such that their safety distance is 2*robot_radius.
    The points are evenly distributed on a circle around the initial location.

    Args:
        initial_location (np.array): A 2D NumPy array representing the (x, y) coordinates
                                     of the initial location.
        robot_radius (float): The radius of the robot.
        n_points (int): The number of safe points to sample. Must be a positive integer.

    Returns:
        np.array: A 2D NumPy array of shape (n_points, 2) containing the coordinates of the
                  sampled points.
    """
    if not isinstance(n_points, int) or n_points <= 0:
        raise ValueError("n_points must be a positive integer.")

    safety_distance = 2 * robot_radius

    # Generate n_points equally spaced angles from 0 to 2*pi (exclusive of 2*pi)
    angles = np.linspace(0, 2 * np.pi, n_points, endpoint=False)

    # Calculate the x and y offsets for each point
    x_offsets = safety_distance * np.cos(angles)
    y_offsets = safety_distance * np.sin(angles)

    # Create the offset vectors
    offsets = np.vstack((x_offsets, y_offsets)).T

    # Add the offsets to the initial location to get the sampled points
    # initial_location will be broadcasted to match the shape of offsets
    sampled_points = initial_location + offsets

    return sampled_points
def ressolve_conflicts(paths_points):
    """
    Process waypoints to handle conflicts and prepare for planning.

    Args:
        paths: List of numpy arrays, each containing waypoints for a robot

    Returns:
        List of processed waypoint arrays
    """
    # Process each waypoint index across all robots
    max_waypoints = max(len(path) for path in paths_points)

    for waypoint_idx in range(max_waypoints):
        # Collect all positions at this waypoint index
        positions_at_waypoint = []
        robot_indices = []

        for robot_idx, path in enumerate(paths_points):
            if waypoint_idx < len(path):
                positions_at_waypoint.append(path[waypoint_idx])
                robot_indices.append(robot_idx)

        if len(positions_at_waypoint) <= 1:
            continue

        # Check for conflicts (same position for different robots)
        positions_array = np.array(positions_at_waypoint)

        # Find duplicate positions (within small tolerance)
        tolerance = 0.01
        conflicts_found = False

        for i in range(len(positions_array)):
            for j in range(i + 1, len(positions_array)):
                if np.linalg.norm(positions_array[i] - positions_array[j]) < tolerance:
                    conflicts_found = True
                    print(
                        f"Conflict detected at waypoint {waypoint_idx}: robots {robot_indices[i]} and {robot_indices[j]} have same goal position")
                    break
            if conflicts_found:
                break

        # If conflicts found, remove this waypoint from all conflicting robots
        if conflicts_found:
            print(f"Discarding waypoint {waypoint_idx} due to conflicts")
            for robot_idx in robot_indices:
                if waypoint_idx < len(paths_points[robot_idx]):
                    paths_points[robot_idx] = np.delete(paths_points[robot_idx], waypoint_idx, axis=0)
            # Need to reprocess this index since we removed waypoints
            waypoint_idx -= 1

    # Ensure each robot has at least one waypoint (start position)
    for i, path in enumerate(paths_points):
        if len(path) == 0:
            print(f"Warning: Robot {i} has no waypoints after conflict resolution")
            # Add a default position if needed
            paths_points[i] = np.array([[0.0, 0.0]])

    print(f"After processing: {[len(path) for path in paths_points]} waypoints per robot")
    return paths_points
def interpolate_path_uniform_distance(path, distance_interval):
    """
    Uniformly interpolate waypoints along a path based on distance.

    Args:
        path: numpy array of shape (n_waypoints, 2) containing waypoints
        distance_interval: desired distance between interpolated points

    Returns:
        numpy array of uniformly spaced waypoints
    """
    if len(path) < 2:
        return path

    # Calculate cumulative distances along the path
    distances = np.zeros(len(path))
    for i in range(1, len(path)):
        distances[i] = distances[i - 1] + np.linalg.norm(path[i] - path[i - 1])

    total_distance = distances[-1]

    if total_distance < distance_interval:
        # If total path is shorter than interval, just return original path
        return path

    # Create uniform distance points
    uniform_distances = np.arange(0, total_distance + distance_interval, distance_interval)
    if uniform_distances[-1] < total_distance:
        uniform_distances = np.append(uniform_distances, total_distance)

    # Interpolate positions at uniform distances
    interpolated_path = []

    for target_dist in uniform_distances:
        if target_dist == 0:
            interpolated_path.append(path[0])
        elif target_dist >= total_distance:
            interpolated_path.append(path[-1])
        else:
            # Find the segment containing this distance
            segment_idx = np.searchsorted(distances, target_dist) - 1
            segment_idx = max(0, min(segment_idx, len(path) - 2))

            # Linear interpolation within the segment
            dist_in_segment = target_dist - distances[segment_idx]
            segment_length = distances[segment_idx + 1] - distances[segment_idx]

            if segment_length > 0:
                t = dist_in_segment / segment_length
                interpolated_point = path[segment_idx] + t * (path[segment_idx + 1] - path[segment_idx])
            else:
                interpolated_point = path[segment_idx]

            interpolated_path.append(interpolated_point)

    return np.array(interpolated_path)
def process_waypoints(waypoints, distance_interval, workspace_extent, init_pos_offset):

    # Normalize waypoints for better visualization
    scaler = MinMaxScaler()
    all_points = np.vstack(waypoints)
    print("All points shape:", all_points.shape)

    scaler.fit(all_points)
    waypoints = [scaler.transform(wp) * workspace_extent for wp in waypoints]
    # random initial points for each robot
    initial_loc = waypoints[0][0]  # Initial (x, y) location
    initial_points = sample_n_safe_points(initial_loc, init_pos_offset, len(waypoints))
    for i, wp in enumerate(waypoints):
        wp[0] = wp[-1] = initial_points[i]
    paths_points = ressolve_conflicts(waypoints) # list of np.array: [robot0_waypoints, robot1_waypoints, ...]
    # Interpolate paths to ensure uniform distance between waypoints
    for i in range(len(paths_points)):
        paths_points[i] = interpolate_path_uniform_distance(paths_points[i], distance_interval)
    return paths_points
