"""
In this file, you should implement your trajectory generation class or function.
Your method must generate a smooth 3-axis trajectory (x(t), y(t), z(t)) that 
passes through all the previously computed path points. A positional deviation 
up to 0.1 m from each path point is allowed.

You should output the generated trajectory and visualize it. The figure must
contain three subplots showing x, y, and z, respectively, with time t (in seconds)
as the horizontal axis. Additionally, you must plot the original discrete path 
points on the same figure for comparison.

You are expected to write the implementation yourself. Do NOT copy or reuse any 
existing trajectory generation code from others. Avoid using external packages 
beyond general scientific libraries such as numpy, math, or scipy. If you decide 
to use additional packages, you must clearly explain the reason in your report.
"""

import numpy as np
import math
from flight_environment import FlightEnvironment


class RRTNode:

    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z
        self.parent = None

class RRTPathPlanner:

    def __init__(self, env, step_size=1.0, goal_sample_rate=0.10, max_iter=5000):

        self.env = env
        self.step_size = step_size
        self.goal_sample_rate = goal_sample_rate
        self.max_iter = max_iter
        self.node_list = []

    def plan(self, start_pos, end_pos):

        start_node = RRTNode(start_pos[0], start_pos[1], start_pos[2])
        end_node = RRTNode(end_pos[0], end_pos[1], end_pos[2])
        
        self.node_list = [start_node]

        if self.env.is_outside(start_pos) or self.env.is_collide(start_pos):
            return None
        if self.env.is_outside(end_pos) or self.env.is_collide(end_pos):
            return None

        for i in range(self.max_iter):
            rnd_node = self.get_random_node(end_node)

            nearest_ind = self.get_nearest_node_index(self.node_list, rnd_node)
            nearest_node = self.node_list[nearest_ind]

            new_node = self.steer(nearest_node, rnd_node, self.step_size)

            if not self.check_collision_segment(nearest_node, new_node):
                self.node_list.append(new_node)

                dx = new_node.x - end_node.x
                dy = new_node.y - end_node.y
                dz = new_node.z - end_node.z
                dist_to_goal = math.sqrt(dx**2 + dy**2 + dz**2)

                if dist_to_goal <= self.step_size:
                    if not self.check_collision_segment(new_node, end_node):
                        end_node.parent = new_node
                        return self.generate_final_path(end_node)

        return None

    def get_random_node(self, goal_node):

        if np.random.rand() > self.goal_sample_rate:
            x = np.random.uniform(0, self.env.env_width)
            y = np.random.uniform(0, self.env.env_length)
            z = np.random.uniform(0, self.env.env_height)
            return RRTNode(x, y, z)
        else:
            return RRTNode(goal_node.x, goal_node.y, goal_node.z)

    def get_nearest_node_index(self, node_list, rnd_node):

        dlist = [(node.x - rnd_node.x)**2 + (node.y - rnd_node.y)**2 + (node.z - rnd_node.z)**2
                 for node in node_list]
        min_index = dlist.index(min(dlist))
        return min_index

    def steer(self, from_node, to_node, extend_length=float("inf")):

        new_node = RRTNode(from_node.x, from_node.y, from_node.z)

        d_x = to_node.x - from_node.x
        d_y = to_node.y - from_node.y
        d_z = to_node.z - from_node.z

        dist = math.sqrt(d_x**2 + d_y**2 + d_z**2)

        if dist > extend_length:
            new_node.x += (d_x / dist) * extend_length
            new_node.y += (d_y / dist) * extend_length
            new_node.z += (d_z / dist) * extend_length
        else:
            new_node.x = to_node.x
            new_node.y = to_node.y
            new_node.z = to_node.z

        new_node.parent = from_node
        return new_node

    def check_collision_segment(self, node1, node2):

        dist = math.sqrt((node1.x - node2.x)**2 + (node1.y - node2.y)**2 + (node1.z - node2.z)**2)
        if dist == 0:
            return False
            
        n_steps = int(dist / 0.2) + 1
        
        x_vals = np.linspace(node1.x, node2.x, n_steps)
        y_vals = np.linspace(node1.y, node2.y, n_steps)
        z_vals = np.linspace(node1.z, node2.z, n_steps)

        for i in range(n_steps):
            point = (x_vals[i], y_vals[i], z_vals[i])
            
            if self.env.is_outside(point):
                return True 
            if self.env.is_collide(point):
                return True
                
        return False

    def generate_final_path(self, goal_node):

        path = [[goal_node.x, goal_node.y, goal_node.z]]
        node = goal_node
        while node.parent is not None:
            node = node.parent
            path.append([node.x, node.y, node.z])
        
        return path[::-1]


if __name__ == "__main__":
    
    try:
        env = FlightEnvironment(50)
        start = (1,2,0)
        goal = (18,18,3)

        planner = RRTPathPlanner(env, step_size=1.0, max_iter=2000)
        path = planner.plan(start, goal)
        env.plot_cylinders(path=path)
        
    except NameError:
        pass