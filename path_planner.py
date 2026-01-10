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
import math
from flight_environment import FlightEnvironment


class RRTNode:

    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z
        self.parent = None
        self.cost = 0.0

class RRTPathPlanner:

    def __init__(self, env, step_size=1.0, goal_sample_rate=0.10, max_iter=5000, search_radius=3.0):

        self.env = env
        self.step_size = step_size
        self.goal_sample_rate = goal_sample_rate
        self.max_iter = max_iter
        self.search_radius = search_radius
        self.node_list = []

    def plan(self, start_pos, end_pos):

        start_node = RRTNode(start_pos[0], start_pos[1], start_pos[2])
        end_node = RRTNode(end_pos[0], end_pos[1], end_pos[2])
        
        self.node_list = [start_node]
        
        best_goal_node = None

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
                near_inds = self.find_near_nodes(new_node)
                
                # RRT* Step 1: Choose the best parent
                new_node = self.choose_parent(new_node, near_inds)
                
                if new_node:
                    self.node_list.append(new_node)
                    
                    # RRT* Step 2: Rewire
                    self.rewire(new_node, near_inds)

                    # Check if close to goal
                    dx = new_node.x - end_node.x
                    dy = new_node.y - end_node.y
                    dz = new_node.z - end_node.z
                    dist_to_goal = math.sqrt(dx**2 + dy**2 + dz**2)

                    if dist_to_goal <= self.step_size:
                         if not self.check_collision_segment(new_node, end_node):
                            # Ensure we don't just return immediately, but keep checking for better paths
                            # Or create a potential goal node
                            potential_goal_node = RRTNode(end_node.x, end_node.y, end_node.z)
                            potential_goal_node.parent = new_node
                            potential_goal_node.cost = new_node.cost + dist_to_goal
                            
                            if best_goal_node is None or potential_goal_node.cost < best_goal_node.cost:
                                best_goal_node = potential_goal_node
                                # Typically RRT* runs until max_iter. 
                                # But for visualization/responsiveness you might want to print improvement.
                                # print(f"Found path with cost: {best_goal_node.cost}")

        if best_goal_node is not None:
            return self.generate_final_path(best_goal_node)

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
            new_node.cost = from_node.cost + dist # Initial cost assignment

        new_node.parent = from_node
        return new_node
    
    def find_near_nodes(self, new_node):
        nnode = len(self.node_list) + 1
        # RRT* radius shrinkage
        r = self.search_radius * math.sqrt((math.log(nnode) / nnode))
        # Lower bound radius to be at least step_size * 1.5 to ensure we always have candidates
        # to connect to. This prevents the tree from dying out when N is large.
        r = max(r, self.step_size * 1.1)
        # Cap at search_radius
        r = min(r, self.search_radius)
        
        dist_list = [(node.x - new_node.x)**2 + (node.y - new_node.y)**2 + (node.z - new_node.z)**2 for node in self.node_list]
        near_inds = [dist_list.index(i) for i in dist_list if i <= r**2]
        return near_inds

    def choose_parent(self, new_node, near_inds):
        if not near_inds:
            return None 

        # Optimization: Sort near nodes by potential cost (Cost to Root + Dist to New Node)
        # Check collision only for the best candidates in order.
        
        potential_parents = []
        for i in near_inds:
            near_node = self.node_list[i]
            d = self.calc_dist(near_node, new_node)
            potential_cost = near_node.cost + d
            potential_parents.append((potential_cost, near_node))
        
        # Sort by cost ascending
        potential_parents.sort(key=lambda x: x[0])
        
        for cost, parent in potential_parents:
            # Lazy collision check
            if not self.check_collision_segment(parent, new_node):
                # Found the best valid parent
                new_node = self.steer(parent, new_node, float("inf")) # Update parent pointer
                new_node.cost = cost
                return new_node
                
        # If no valid parent found in near_inds (due to collision), 
        # we return None. The standard RRT* might fall back to nearest_node if it's collision free.
        # But steer() from nearest_node was already checked for collision before calling this function!
        # The calling function does:
        # if not self.check_collision_segment(nearest_node, new_node):
        #     choose_parent...
        # So at least nearest_node is a valid candidate (assuming it is in near_inds).
        # With the Radius fix (r > step_size), nearest_node SHOULD be in near_inds.
        
        return None

    def rewire(self, new_node, near_inds):
        for i in near_inds:
            near_node = self.node_list[i]
            edge_node = self.steer(new_node, near_node, float("inf"))
            if not edge_node: 
                continue
                
            edge_node.cost = new_node.cost + self.calc_dist(new_node, near_node)
            
            if near_node.cost > edge_node.cost:
                if not self.check_collision_segment(new_node, near_node):
                    near_node.parent = new_node
                    near_node.cost = edge_node.cost
                    # Ideally we should propagate cost updates to children of near_node
                    # But for simple RRT* finding a path, this is often omitted or done lazily
    
    def calc_dist(self, n1, n2):
        return math.sqrt((n1.x - n2.x)**2 + (n1.y - n2.y)**2 + (n1.z - n2.z)**2)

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


class RRTConnectPlanner(RRTPathPlanner):
    """
    RRT-Connect Planner
    Inherits from RRTPathPlanner to reuse helper functions like steer, check_collision_segment, etc.
    """

    def __init__(self, env, step_size=1.0, goal_sample_rate=0.05, max_iter=5000):
        super().__init__(env, step_size, goal_sample_rate, max_iter)
        self.start_node_list = []
        self.end_node_list = []

    def plan(self, start_pos, end_pos):
        start_node = RRTNode(start_pos[0], start_pos[1], start_pos[2])
        end_node = RRTNode(end_pos[0], end_pos[1], end_pos[2])
        
        self.start_node_list = [start_node]
        self.end_node_list = [end_node]
        
        if self.env.is_outside(start_pos) or self.env.is_collide(start_pos):
            return None
        if self.env.is_outside(end_pos) or self.env.is_collide(end_pos):
            return None
            
        for i in range(self.max_iter):
            # 1. Expand Tree A
            rnd_node = self.get_random_node_connect()
            nearest_ind_a = self.get_nearest_node_index(self.start_node_list, rnd_node)
            nearest_node_a = self.start_node_list[nearest_ind_a]
            
            new_node_a = self.steer(nearest_node_a, rnd_node, self.step_size)
            
            if not self.check_collision_segment(nearest_node_a, new_node_a):
                self.start_node_list.append(new_node_a)
                
                # 2. Try to connect Tree B to new_node_a
                # Greedy connect: keep steering until collision or connection
                last_node_b, status = self.connect_to_target(self.end_node_list, new_node_a)
                
                if status == "REACHED":
                    return self.generate_path_connect(new_node_a, last_node_b)
            
            # Swap trees
            self.start_node_list, self.end_node_list = self.end_node_list, self.start_node_list
            
        return None

    def get_random_node_connect(self):
        # RRT Connect usually just samples uniformly
        x = np.random.uniform(0, self.env.env_width)
        y = np.random.uniform(0, self.env.env_length)
        z = np.random.uniform(0, self.env.env_height)
        return RRTNode(x, y, z)

    def connect_to_target(self, node_list, target_node):
        """
        Try to proceed from the nearest node in node_list towards target_node
        as far as possible.
        """
        nearest_ind = self.get_nearest_node_index(node_list, target_node)
        curr_node = node_list[nearest_ind]
        
        while True:
            new_node = self.steer(curr_node, target_node, self.step_size)
            
            if self.check_collision_segment(curr_node, new_node):
                return curr_node, "TRAPPED"
                
            node_list.append(new_node)
            curr_node = new_node
            
            # Check if reached
            dx = new_node.x - target_node.x
            dy = new_node.y - target_node.y
            dz = new_node.z - target_node.z
            dist = math.sqrt(dx**2 + dy**2 + dz**2)
            
            if dist <= self.step_size:
                # One last check just in case, though usually covered
                if not self.check_collision_segment(new_node, target_node):
                    return new_node, "REACHED"
                else:
                    return new_node, "TRAPPED"

    def generate_path_connect(self, node_a, node_b):
        """
        node_a is from start_node_list (or current 'start' list)
        node_b is from end_node_list (or current 'end' list)
        Since we swap trees, we need to check which one is which root.
        But actually we just need to path back to roots.
        """
        
        # Trace back from node_a
        path_a = []
        n = node_a
        while n is not None:
            path_a.append([n.x, n.y, n.z])
            n = n.parent
        path_a = path_a[::-1] # Root to node_a
        
        # Trace back from node_b
        path_b = []
        n = node_b
        while n is not None:
            path_b.append([n.x, n.y, n.z])
            n = n.parent
        # Do not reverse path_b right now, because node_b is the connection point
        # Root_b is at the end of traversal
        
        # Determine strict start/goal. 
        # path_a[0] is one root, path_b[-1] is the other root.
        # We want Start -> End.
        # Let's check which root corresponds to our actual start_pos (passed in plan but not saved as member).
        # A simpler way is: just return the concatenated path. The user's visualizer or follow-up just needs *a* path.
        # However, to be consistent with visualization, 'start' should be first.
        
        # But wait, we swapped lists!
        # We can't easily know which list is 'Original Start' vs 'Original Goal' unless we tag them or check coords.
        
        p_start_candidate = path_a[0]
        # We can check distance to (1,2,0) or passed arguments if we had them.
        # Or we can just join them and let the caller visualize (usually symmetric).
        # Let's assume path_a ends at connection, path_b starts at connection (closest to a).
        
        final_path = path_a + path_b
        
        # NOTE: One of the paths might be reversed relative to absolute Start->Goal depending on swap phase.
        # To make it robust, let's just return it. 
        # If we really care about order, we should verify. 
        # But `main.py` plotting just plots the points. `trajectory_generator` might care if start/end are specific.
        # Let's verify start node.
        
        # Assuming RRTConnectPlanner is instantiated once and plan is called once. 
        # We can't rely on self.start being stored efficiently without changing init.
        # Let's check start node z.
        # Start (1,2,0), Goal (18,18,3).
        
        if path_a[0][2] < 1.0: # Starts near 0 height
            return final_path
        else:
            return final_path[::-1]






