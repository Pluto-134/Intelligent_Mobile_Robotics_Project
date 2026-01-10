from flight_environment import FlightEnvironment
import numpy as np
# from path_planner import RRTPathPlanner
from path_planner import RRTPathPlanner, RRTConnectPlanner
from trajectory_generator import TrajectoryGenerator
import sys
from matplotlib import pyplot as plt


env = FlightEnvironment(50)
start = (1,2,0)
goal = (18,18,3)

# --------------------------------------------------------------------------------------------------- #
# Call your path planning algorithm here. 
# The planner should return a collision-free path and store it in the variable `path`. 
# `path` must be an N×3 numpy array, where:
#   - column 1 contains the x-coordinates of all path points
#   - column 2 contains the y-coordinates of all path points
#   - column 3 contains the z-coordinates of all path points
# This `path` array will be provided to the `env` object for visualization.

# path = [[0,0,0],[1,1,1],[2,2,2],[3,3,3]

# Using RRT-Connect for faster performance
planner = RRTConnectPlanner(env, step_size=0.8, goal_sample_rate=0.05, max_iter=2000)
# To use RRT*, uncomment below:
# planner = RRTPathPlanner(env, step_size=0.8, goal_sample_rate=0.1, max_iter=5000, search_radius=3.0)
found_path = planner.plan(start, goal)
if found_path is None:
    print("No path found!")
    sys.exit(1)
path = np.array(found_path)


# --------------------------------------------------------------------------------------------------- #


env.plot_cylinders(path)


# --------------------------------------------------------------------------------------------------- #
#   Call your trajectory planning algorithm here. The algorithm should
#   generate a smooth trajectory that passes through all the previously
#   planned path points.
#
#   After generating the trajectory, plot it in a new figure.
#   The figure should contain three subplots showing the time histories of
#   x, y, and z respectively, where the horizontal axis represents time (in seconds).
#
#   Additionally, you must also plot the previously planned discrete path
#   points on the same figure to clearly show how the continuous trajectory
#   follows these path points.

traj_gen = TrajectoryGenerator(avg_speed=1.5)
time_seq, traj_points = traj_gen.generate_trajectory(path, dt=0.05)
traj_gen.visualize(path, time_seq, traj_points)


# --------------------------------------------------------------------------------------------------- #



# You must manage this entire project using Git. 
# When submitting your assignment, upload the project to a code-hosting platform 
# such as GitHub or GitLab. The repository must be accessible and directly cloneable. 
#
# After cloning, running `python3 main.py` in the project root directory 
# should successfully execute your program and display:
#   1) the 3D path visualization, and
#   2) the trajectory plot.
#
# You must also include the link to your GitHub/GitLab repository in your written report.
