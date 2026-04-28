import numpy as np

# Load the data (space-separated)
data = np.loadtxt("/home/airlab/Cppdev/stlbow/build/plan_exp_r3_f.txt")

# Extract columns
x = data[:, 0]  # 1st column
y = data[:, 1]  # 2nd column
linear_vel  = data[:, 3]  # 4th column
angular_vel = data[:, 4]  # 5th column

# Average velocities
avg_linear  = np.mean(np.abs(linear_vel))
avg_angular = np.mean(np.abs(angular_vel))

# Path length = sum of distances between consecutive (x,y) points
dx = np.diff(x)
dy = np.diff(y)
path_length = np.sum(np.sqrt(dx**2 + dy**2))

# Print results
print("Average linear velocity:", avg_linear)
print("Average angular velocity:", avg_angular)
print("Path length:", path_length)
