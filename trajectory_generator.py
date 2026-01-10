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
import matplotlib.pyplot as plt
from scipy.interpolate import CubicSpline
import math

class TrajectoryGenerator:

    def __init__(self, avg_speed=1.0):

        self.avg_speed = avg_speed
        self.trajectory_func = None
        self.times = None  

    def generate_trajectory(self, path, dt=0.1):

        path = np.array(path)

        diffs = np.diff(path, axis=0)
        distances = np.linalg.norm(diffs, axis=1)

        segment_times = distances / self.avg_speed
        
        self.times = np.hstack(([0], np.cumsum(segment_times)))

        # Fix: Ensure times are strictly increasing by adding a small epsilon to duplicates or removing duplicate points
        # If segment_times has 0 (duplicate points), we need to handle it.
        # Simple fix: filter out points that are too close to the previous point
        
        # Recalculate based on filtered path if necessary, but easier to just patch times if diff is 0
        valid_indices = [0]
        for i in range(1, len(self.times)):
            if self.times[i] > self.times[valid_indices[-1]] + 1e-6:
                valid_indices.append(i)
        
        if len(valid_indices) < 2:
            print("Path too short for trajectory generation")
            return np.array([]), np.array([])
            
        self.times = self.times[valid_indices]
        path = path[valid_indices]
        self.filtered_path = path # Store for visualization
        total_time = self.times[-1]

        self.cs_x = CubicSpline(self.times, path[:, 0], bc_type='clamped')
        self.cs_y = CubicSpline(self.times, path[:, 1], bc_type='clamped')
        self.cs_z = CubicSpline(self.times, path[:, 2], bc_type='clamped')

        time_seq = np.arange(0, total_time, dt)
        if time_seq[-1] < total_time:
            time_seq = np.append(time_seq, total_time)

        traj_x = self.cs_x(time_seq)
        traj_y = self.cs_y(time_seq)
        traj_z = self.cs_z(time_seq)

        trajectory_points = np.vstack((traj_x, traj_y, traj_z)).T

        return time_seq, trajectory_points

    def visualize(self, path, time_seq, trajectory_points):
        # Use filtered path if available to matches self.times length
        if hasattr(self, 'filtered_path'):
            path = self.filtered_path
        else:
            path = np.array(path)
            
        fig, axs = plt.subplots(3, 1, figsize=(10, 12), sharex=True)

        fig.suptitle('Trajectory Generation Results (x, y, z vs time)', fontsize=16)

        axs[0].plot(time_seq, trajectory_points[:, 0], 'r-', label='Smooth Trajectory x(t)')
        axs[0].scatter(self.times, path[:, 0], color='lightcoral', marker='o', label='Path Points')
        axs[0].set_ylabel('Position X (m)', fontsize=12)
        axs[0].grid(True)
        axs[0].legend()

        axs[1].plot(time_seq, trajectory_points[:, 1], 'g-', label='Smooth Trajectory y(t)')
        axs[1].scatter(self.times, path[:, 1], color='lightgreen', marker='o', label='Path Points')
        axs[1].set_ylabel('Position Y (m)', fontsize=12)
        axs[1].grid(True)
        axs[1].legend()

        axs[2].plot(time_seq, trajectory_points[:, 2], 'b-', label='Smooth Trajectory z(t)')
        axs[2].scatter(self.times, path[:, 2], color='lightblue', marker='o', label='Path Points')
        axs[2].set_ylabel('Position Z (m)', fontsize=12)
        axs[2].set_xlabel('Time (s)', fontsize=12)
        axs[2].grid(True)
        axs[2].legend()

        plt.tight_layout()
        plt.subplots_adjust(top=0.93)
        plt.savefig('trajectory_generation.png')
        plt.show()