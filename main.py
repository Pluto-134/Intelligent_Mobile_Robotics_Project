from flight_environment import FlightEnvironment
import numpy as np
import matplotlib.pyplot as plt
from queue import PriorityQueue
from scipy.interpolate import CubicSpline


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

def A_star(start, goal, env):
    start = tuple(map(int, start))
    goal = tuple(map(int, goal))
    
    open_set = PriorityQueue()
    open_set.put((0, start))
    
    came_from = {}
    
    g_score = {start: 0}
    f_score = {start: np.linalg.norm(np.array(start) - np.array(goal))}
    
    directions = [(1,0,0), (-1,0,0), (0,1,0), (0,-1,0), (0,0,1), (0,0,-1),
                  (1,1,0), (1,-1,0), (-1,1,0), (-1,-1,0),
                  (1,0,1), (1,0,-1), (-1,0,1), (-1,0,-1),
                  (0,1,1), (0,1,-1), (0,-1,1), (0,-1,-1)]
    
    while not open_set.empty():
        current = open_set.get()[1]
        
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            return np.array(path[::-1])
        
        for d in directions:
            neighbor = (current[0] + d[0], current[1] + d[1], current[2] + d[2])
            
            if env.is_outside(neighbor) or env.is_collide(neighbor):
                continue
            
            tentative_g_score = g_score[current] + np.linalg.norm(np.array(d))
            
            if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g_score
                f_score[neighbor] = tentative_g_score + np.linalg.norm(np.array(neighbor) - np.array(goal))
                open_set.put((f_score[neighbor], neighbor))
    
    return None

path = A_star(start, goal, env)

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

def trajectory_planning(path):
    path = np.array(path)
    t = np.linspace(0, len(path)-1, len(path))

    cs_x = CubicSpline(t, path[:, 0])
    cs_y = CubicSpline(t, path[:, 1])
    cs_z = CubicSpline(t, path[:, 2])

    t_fine = np.linspace(0, len(path)-1, 100)
    traj_x = cs_x(t_fine)
    traj_y = cs_y(t_fine)
    traj_z = cs_z(t_fine)

    plt.figure(figsize=(12, 8))

    plt.subplot(3, 1, 1)
    plt.plot(t_fine, traj_x, label='Trajectory X')
    plt.scatter(t, path[:, 0], color='skyblue', label='Path Points X')
    plt.xlabel('Time (s)')
    plt.ylabel('X')
    plt.legend()

    plt.subplot(3, 1, 2)
    plt.plot(t_fine, traj_y, label='Trajectory Y')
    plt.scatter(t, path[:, 1], color='skyblue', label='Path Points Y')
    plt.xlabel('Time (s)')
    plt.ylabel('Y')
    plt.legend()

    plt.subplot(3, 1, 3)
    plt.plot(t_fine, traj_z, label='Trajectory Z')
    plt.scatter(t, path[:, 2], color='skyblue', label='Path Points Z')
    plt.xlabel('Time (s)')
    plt.ylabel('Z')
    plt.legend()

    plt.tight_layout()
    plt.show()
    plt.savefig('trajectory_plot.png')
    
trajectory_planning(path)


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
