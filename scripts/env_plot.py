import yaml
import matplotlib
import matplotlib.pyplot as plt
matplotlib.use("tkAgg")  # Use TkAgg backend for interactive plotting
def load_config(config_path):
    with open(config_path, 'r') as file:
        config = yaml.safe_load(file)
    return config

def plot_obstacles(ax, obstacles):
    """Plot rectangular obstacles on the given axes."""
    for obs in obstacles:
        rect = plt.Rectangle(
            (obs['x'] - obs['w']/2, obs['y'] - obs['h']/2),
            obs['w'], obs['h'],
            linewidth=1, edgecolor='black', facecolor='lightgray', alpha=0.5
        )
        ax.add_patch(rect)
        ax.text(obs['x'], obs['y'], f"Obs{obs['id']}", ha='center', va='center')

def convert_obstacle_list(obstacle_list):
    """Convert a list of obstacles to a dictionary format."""
    obstacles = []
    for i, obs in enumerate(obstacle_list):
        obs_id, cx, cy, w, h = obs

        obstacles.append({
            'id': i + 1,
            'x': cx,
            'y': cy,
            'w': 2 * w,
            'h': 2 * h
        })
    return obstacles
def main():
    config_path = '/home/airlab/CppDev/BOW/stlcbs/test/simple_8n.yaml'  # Adjust this path as needed
    config = load_config(config_path)
    print(config)
    obstacles = config.get('obstacles', [])
    obstacles = convert_obstacle_list(obstacles)
    # plot obstacles
    fig, ax = plt.subplots(figsize=(10, 8))
    plot_obstacles(ax, obstacles)
    ax.set_xlim(-1, 20)
    ax.set_ylim(-1, 20)
    ax.set_xlabel('X-axis')
    ax.set_ylabel('Y-axis')
    ax.set_title('Rectangular Obstacles')
    ax.grid(True)
    plt.gca().set_aspect('equal', adjustable='box')
    plt.show()

if __name__ == "__main__":
    main()