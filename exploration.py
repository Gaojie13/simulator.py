# exploration.py
import numpy as np

import math


class Explorer:
    def find_frontiers(self, slam_map):
        """
        Finds frontier cells in the SLAM map.
        A frontier cell is a known-free cell adjacent to an unknown cell.
        """
        frontiers = []
        map_height, map_width = slam_map.shape

        for y in range(1, map_height - 1):
            for x in range(1, map_width - 1):
                # Check if the cell is known and free (log-odds < threshold)
                if slam_map[y, x] < -0.2:
                    # Check its neighbors
                    for dy, dx in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                        ny, nx = y + dy, x + dx
                        # If a neighbor is unknown (log-odds near 0)
                        if abs(slam_map[ny, nx]) < 0.1:
                            frontiers.append((x, y))
                            break  # Found a reason for it to be a frontier, move to next cell
        return frontiers

    def choose_target_frontier(self, frontiers, robot_pose):
        """
        Chooses the closest frontier point to the robot.
        """
        if not frontiers:
            return None

        robot_pos = (robot_pose['x'], robot_pose['y'])

        min_dist = float('inf')
        closest_frontier = None

        for frontier in frontiers:
            dist = math.sqrt((frontier[0] - robot_pos[0]) ** 2 + (frontier[1] - robot_pos[1]) ** 2)
            if dist < min_dist:
                min_dist = dist
                closest_frontier = frontier

        return closest_frontier