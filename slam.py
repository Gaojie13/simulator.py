# slam.py
import numpy as np
import math
import config


class SLAM:
    def __init__(self, initial_pose_px, is_real_robot=False):  # 添加一个标志
        self.map_grid_size = config.SLAM_MAP_GRID_DIMENSION
        self.slam_map = np.zeros((self.map_grid_size, self.map_grid_size))
        self.visit_map = np.zeros((self.map_grid_size, self.map_grid_size))
        self.is_real_robot = is_real_robot

        # 如果是真实机器人，初始位姿在地图中心；否则按模拟器给定的像素坐标
        if self.is_real_robot:
            self.robot_pose = {
                'x': self.map_grid_size / 2,
                'y': self.map_grid_size / 2,
                'theta': 0
            }
        else:
            initial_grid_x = initial_pose_px['x'] / config.SLAM_CELL_RESOLUTION
            initial_grid_y = initial_pose_px['y'] / config.SLAM_CELL_RESOLUTION
            self.robot_pose = {
                'x': initial_grid_x,
                'y': initial_grid_y,
                'theta': initial_pose_px['theta']
            }

    def update(self, odometry, scan_data):
        # 1. 更新机器人位姿
        if self.is_real_robot:
            # 真实机器人里程计单位是米，需要转换为栅格
            dx_grid = (odometry['dx'] * config.PIXELS_PER_METER) / config.SLAM_CELL_RESOLUTION
            dy_grid = (odometry['dy'] * config.PIXELS_PER_METER) / config.SLAM_CELL_RESOLUTION
        else:
            # 模拟器的里程计单位已经是像素
            dx_grid = odometry['dx'] / config.SLAM_CELL_RESOLUTION
            dy_grid = odometry['dy'] / config.SLAM_CELL_RESOLUTION

        # 里程计更新需要考虑当前朝向
        rad = math.radians(self.robot_pose['theta'])
        self.robot_pose['x'] += dx_grid * math.cos(rad) - dy_grid * math.sin(rad)
        self.robot_pose['y'] -= dx_grid * math.sin(rad) + dy_grid * math.cos(rad)  # 减号因为屏幕Y轴向下
        self.robot_pose['theta'] += odometry['dtheta']
        self.robot_pose['theta'] %= 360

        # ... 后续的访问地图更新和建图逻辑完全保持不变 ...
        rx_grid = int(self.robot_pose['x'])
        ry_grid = int(self.robot_pose['y'])
        if 0 <= ry_grid < self.map_grid_size and 0 <= rx_grid < self.map_grid_size:
            self.visit_map[ry_grid, rx_grid] += 0.5

        rx_float_grid = self.robot_pose['x']
        ry_float_grid = self.robot_pose['y']
        r_theta = self.robot_pose['theta']

        for angle_offset, distance_pixel in scan_data:
            world_angle = r_theta + angle_offset
            rad = math.radians(world_angle)
            distance_grid = distance_pixel / config.SLAM_CELL_RESOLUTION
            for d in range(1, int(distance_grid)):
                path_x = int(rx_float_grid + d * math.cos(rad))
                path_y = int(ry_float_grid - d * math.sin(rad))
                if 0 <= path_x < self.map_grid_size and 0 <= path_y < self.map_grid_size:
                    self.slam_map[path_y, path_x] -= config.LOG_ODDS_FREE

            if distance_pixel < config.LIDAR_RANGE_PIXELS:
                hit_x = int(rx_float_grid + distance_grid * math.cos(rad))
                hit_y = int(ry_float_grid - distance_grid * math.sin(rad))
                if 0 <= hit_x < self.map_grid_size and 0 <= hit_y < self.map_grid_size:
                    self.slam_map[hit_y, hit_x] += config.LOG_ODDS_OCC

        np.clip(self.slam_map, config.LOG_ODDS_MIN, config.LOG_ODDS_MAX, out=self.slam_map)