"""
In this file, you should implement your own path planning class or function.
Within your implementation, you may call `env.is_collide()` and `env.is_outside()`
to verify whether candidate path points collide with obstacles or exceed the
environment boundaries.

You are required to write the path planning algorithm by yourself. Copying or calling 
any existing path planning algorithms from others is strictly
prohibited. Please avoid using external packages beyond common Python libraries
such as `numpy`, `math`, or `scipy`. If you must use additional packages, you
must clearly explain the reason in your report.
"""
            

import numpy as np
from queue import PriorityQueue

class AStarPathPlanner:

    def __init__(self, env):

        self.env = env

    def plan(self, start, goal):

        start_node = tuple(map(int, start))
        goal_node = tuple(map(int, goal))

        if self.env.is_collide(start_node) or self.env.is_outside(start_node):
            return None
        if self.env.is_collide(goal_node) or self.env.is_outside(goal_node):
            return None

        open_set = PriorityQueue()
        open_set.put((0, start_node))
        
        came_from = {}
        
        g_score = {start_node: 0}
        f_score = {start_node: self.heuristic(start_node, goal_node)}

        directions = [
            (1,0,0), (-1,0,0), (0,1,0), (0,-1,0), (0,0,1), (0,0,-1), 
            (1,1,0), (1,-1,0), (-1,1,0), (-1,-1,0),
            (1,0,1), (1,0,-1), (-1,0,1), (-1,0,-1),
            (0,1,1), (0,1,-1), (0,-1,1), (0,-1,-1) 
        ]

        while not open_set.empty():
            current = open_set.get()[1]
            
            if current == goal_node:
                return self.reconstruct_path(came_from, current, start_node)
            
            for d in directions:
                neighbor = (current[0] + d[0], current[1] + d[1], current[2] + d[2])

                if self.env.is_outside(neighbor) or self.env.is_collide(neighbor):
                    continue

                step_cost = np.linalg.norm(np.array(d))
                tentative_g_score = g_score[current] + step_cost
                
                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + self.heuristic(neighbor, goal_node)
                    f_score[neighbor] = tentative_g_score + self.heuristic(neighbor, goal_node)
                    open_set.put((f_score[neighbor], neighbor))
        
        return None

    def heuristic(self, a, b):

        return np.linalg.norm(np.array(a) - np.array(b))

    def reconstruct_path(self, came_from, current, start):

        path = []
        while current in came_from:
            path.append(current)
            current = came_from[current]
        path.append(start)

        return np.array(path[::-1])
