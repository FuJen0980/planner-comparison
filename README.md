# Sampling-Based Motion Planning: A Comparative Study

This project implements and compares four sampling-based motion planning algorithms RRT, RRT*, PRM, and Adaptive Goal-Biased RRT. Planners are implented as ROS 2 nodes using OMPL and are evaluated in a structured 2D maze environment across four metrics: planning time, path length, path smoothness, and success rate.

## Overview

Motion planning is a core challenge in mobile robotics. This project systematically benchmarks three standard OMPL planners alongside a custom Adaptive RRT that dynamically adjusts its goal bias during planning based on distance-to-goal and a stagnation detection mechanism. All planners are implemented as ROS 2 Humble nodes that publish computed paths and exploration trees as ROS topics for visualization in RViz.

## Environment

The maze spans a 10 x 8 metre 2D configuration space with obstacles. The start pose is fixed at (0.8, 0.8) and the goal at (9.2, 7.2). All planners operate on a shared `RealVectorStateSpace` with collision checking performed analytically against axis-aligned bounding boxes.

## Planners

**RRT** - Rapidly-exploring Random Tree. Grows a tree from the start state by iteratively sampling random configurations and steering toward them. Configured with step range 0.5 m and goal bias 0.05. Terminates on first solution found.

**RRT*** - Asymptotically optimal extension of RRT. Uses the same parameters as RRT but improves path quality via rewiring using a cost function.

**PRM** - Probabilistic Roadmap Method. Builds a roadmap graph from sampled states.

**Adaptive Goal-Biased RRT** - An extension of RRT. Replaces the fixed goal bias with a dynamically updated value probability p to sample the goal that is recomputed every 0.2 seconds.

## Results

All four planners achieved 100% success across 30 trials. Key results are summarised below:

| Planner | Avg Time (ms) | Avg Path Length | Avg Smoothness |
|---|---|---|---|
| RRT | 5.29 | 31.31 | 24.75 |
| RRT* | 30,066 | 17.67 | 8.58 |
| PRM | 11.13 | 23.19 | 11.54 |
| Adaptive RRT | 6.95 | 28.21 | 40.20 |

RRT is the fastest planner. RRT* produces the shortest and smoothest paths but is four orders of magnitude slower due to continuous rewiring. PRM offers the best balance of speed and path quality. Adaptive RRT improves on RRT's path length by ~10% with minimal time overhead, though at the cost of reduced smoothness.

## Dynamic Obstacle Environment

In addition to the static maze, an extended RRT variant is implemented that operates in the presence of a moving obstacle. The dynamic environment uses the same static maze layout but introduces a single sinusoidally-moving obstacle of size 0.6 x 0.6 metres centred at (5.0, 4.0), which slides left and right according to:

```
x(t) = x0 + A * sin(w * t)
```

with amplitude A = 1.5 m and frequency w = 0.6 rad/s, placing it directly in the middle of the maze where it periodically blocks key corridors.

Rather than replanning on a fixed schedule, the planner captures the current ROS clock time at the start of each planning call and uses it to evaluate the dynamic obstacle's position. The state validity checker then performs two separate collision checks for each sampled state, one against the static obstacles and one against the dynamic obstacle at that timestamp, treating the environment as frozen at the moment planning begins. This snapshot-based approach means the planner always produces a path that is valid for the obstacle configuration at planning time, with replanning triggered automatically by the 1-second timer to adapt as the obstacle moves.

The dynamic obstacle is rendered in blue in RViz to distinguish it from the static red obstacles, and the node is run separately from the static planners:
ros2 run planner_comparison path_publisher_dynamic


https://media.github.sfu.ca/user/3828/files/fd49fabc-4ee0-4923-9740-af0baf7e194f


## Running the Planners

After sourcing the workspace:

source install/setup.bash

# RRT

ros2 run planner_comparison path_publisher

# RRT*

ros2 run planner_comparison path_publisher_rrtstar

# PRM

ros2 run planner_comparison path_publisher_prm

# Adaptive RRT

ros2 run planner_comparison path_publisher_adaptive_rrt


## Running the Analysis

The Python analysis scripts are standalone and do not require ROS 2:

cd analysis

python analyze_results.py



Individual planner plots:

cd plot_rrt && python plot_rrt.py

cd plot_rrtstar && python plot_rrtstar.py

cd plot_prm && python plot_prm.py

cd plot_adaptive_rrt && python plot_adaptive_rrt.py

## Acknowledgements
ChatGPT was used in a limited and supportive way to assist with grammar, wording, and language clarity. All ideas, arguments, examples, and analysis are based on my own research and understanding of course material.

