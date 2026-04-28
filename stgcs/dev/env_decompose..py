import numpy as np

a = np.array([[1.9, -0.05], [2.1, -0.05], [2.1, 1.55], [1.9, 1.55]])
b = np.array([[1.9, 2.45], [2.1, 2.45], [2.1, 4.05], [1.9, 4.05]])
c = np.array([[-0.05, 1.9], [1.8, 1.9], [1.8, 2.1], [-0.05, 2.1]])
d = np.array([[2.2, 1.9], [4.05, 1.9], [4.05, 2.1], [2.2, 2.1]])

def calculate_obstacle_geom(polygon):
    centre = np.mean(polygon, axis=0)
    lowest_point = np.min(polygon, axis=0)
    highest_point = np.max(polygon, axis=0)
    width,height = highest_point - lowest_point

    print(f"[1, {centre[0]:.4f}, {centre[1]:.4f}, {width / 2:.4f}, {height / 2:.4f}]")

calculate_obstacle_geom(a)
calculate_obstacle_geom(b)
calculate_obstacle_geom(c)
calculate_obstacle_geom(d)