import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

# Exact obstacle layout from your current C++ version
obstacles = [
    (5.0, -0.1, 10.4, 0.2),   # bottom
    (5.0,  8.1, 10.4, 0.2),   # top
    (-0.1, 4.0, 0.2, 8.4),    # left
    (10.1, 4.0, 0.2, 8.4),    # right

    (2.0, 2.5, 0.3, 5.0),     # left vertical
    (4.0, 5.5, 0.3, 5.0),     # upper middle vertical
    (6.0, 2.5, 0.3, 5.0),     # lower middle vertical
    (8.0, 5.5, 0.3, 5.0),     # right vertical

    (3.0, 1.5, 2.0, 0.3),     # lower connector
    (5.0, 6.5, 2.0, 0.3),     # upper connector
    (7.0, 1.5, 2.0, 0.3),     # lower right connector
]

start = (0.8, 0.8)
goal = (9.2, 7.2)

tree = pd.read_csv("plot_rrtstar/tree_rrtstar.csv")
path = pd.read_csv("plot_rrtstar/path_rrtstar.csv")

fig, ax = plt.subplots(figsize=(8, 6))

# White background
ax.set_facecolor("white")

# Draw obstacles as black walls
for cx, cy, w, h in obstacles:
    rect = Rectangle(
        (cx - w / 2.0, cy - h / 2.0),
        w,
        h,
        facecolor="black",
        edgecolor="black",
        linewidth=1.0,
        zorder=3
    )
    ax.add_patch(rect)

# Draw tree in orange/yellow for RRT*
tree_sampled = tree.sample(frac=0.2)
for _, row in tree_sampled.iterrows():
    ax.plot(
        [row["x1"], row["x2"]],
        [row["y1"], row["y2"]],
        color="#00E5FF",
        linewidth=0.5,
        alpha=1.0,
        zorder=1
    )

# Draw final path in blue so it differs from RRT plot
ax.plot(
    path["x"],
    path["y"],
    color="red",
    linewidth=1.0,
    zorder=4,
    label="Generated Path (RRT*)"
)

# Start and goal
ax.scatter(start[0], start[1], color="limegreen", s=60, zorder=5, label="Start Pose")
ax.scatter(goal[0], goal[1], color="red", s=60, zorder=5, label="Goal Pose")

# Labels and title
ax.set_title("RRT* Path Planning", fontsize=16, fontweight="bold")
ax.set_xlabel("X [meters]", fontsize=12)
ax.set_ylabel("Y [meters]", fontsize=12)

ax.set_xlim(0, 10)
ax.set_ylim(0, 8)
ax.set_aspect("equal")
ax.grid(False)

legend_lines = [
    plt.Line2D([0], [0], marker='o', color='w', markerfacecolor='limegreen', markersize=8, label='Start Pose'),
    plt.Line2D([0], [0], marker='o', color='w', markerfacecolor='red', markersize=8, label='Goal Pose'),
    plt.Line2D([0], [0], color='#FFA500', lw=1.5, label='Tree expansion (RRT*)'),
    plt.Line2D([0], [0], color='blue', lw=2.5, label='Generated Path (RRT*)'),
]
ax.legend(handles=legend_lines, loc="upper left", framealpha=1.0)

plt.tight_layout()
plt.savefig("plot_rrtstar/rrtstar_paper_style.png", dpi=300, bbox_inches="tight")
plt.show()