

import pandas as pd
import numpy as np

# Earth radius in meters
R = 6371000
file_loc = "/home/airlab/Downloads/nav_fiu_three_robots_trajectories_2025-05-07_10-57-26.db/robot_1_path.csv"
def haversine(lat1, lon1, lat2, lon2):
    """Compute the Haversine distance (in meters) between two GPS coordinates."""
    lat1, lon1, lat2, lon2 = map(np.radians, [lat1, lon1, lat2, lon2])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = np.sin(dlat/2.0)**2 + np.cos(lat1) * np.cos(lat2) * np.sin(dlon/2.0)**2
    c = 2 * np.arcsin(np.sqrt(a))
    return R * c

# Load CSV without header (two columns: lat, lon)
df = pd.read_csv(file_loc, header=None, names=["lat", "lon"])

# Start and goal locations
start = (df.iloc[0]["lat"], df.iloc[0]["lon"])
goal = (df.iloc[-1]["lat"], df.iloc[-1]["lon"])

# Consecutive pairs
lat1, lon1 = df["lat"].values[:-1], df["lon"].values[:-1]
lat2, lon2 = df["lat"].values[1:], df["lon"].values[1:]

# Distances
distances = haversine(lat1, lon1, lat2, lon2)
path_length = np.sum(distances)

print("Start location (lat, lon):", start)
print("Goal location (lat, lon):", goal)
print("Path length (meters):", path_length)
print("Path length (NM):", path_length / 1852)
