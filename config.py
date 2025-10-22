# config.py

import pygame

# --- 窗口与显示设置 ---
# 现在只有一个窗口，就是SLAM地图的窗口
SCREEN_WIDTH = 800
SCREEN_HEIGHT = 800
BACKGROUND_COLOR = (128, 128, 128) # 中性灰色背景

# --- 颜色定义 ---
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)
GREEN = (0, 255, 0)
RED = (255, 0, 0)
BLUE = (0, 0, 255)
# --- 【新增】真实世界与地图比例 ---
# 这个参数至关重要，它定义了真实世界1米在SLAM地图上表示为多少像素。
# 可以根据您的场地大小和希望的地图精细度进行调整。
PIXELS_PER_METER = 50.0

# --- 【新增】硬件端口设置 ---
LIDAR_SERIAL_PORT = "COM3"  # 【请修改为您的雷达串口】
LIDAR_BAUDRATE = 460800     # C1雷达的波特率

# --- 机器人设置 (现在是指令参数) ---
ROBOT_SPEED_M_PER_S = 0.1           # 机器人前进速度 (米/秒)
ROBOT_ROTATION_SPEED_DEG_PER_S = 15 # 机器人旋转速度 (度/秒)
ROBOT_VIEW_COLOR = BLUE

# --- 雷达设置 (现在只用于SLAM处理) ---
LIDAR_RANGE_PIXELS = 12.0 * PIXELS_PER_METER  # 雷达最大探测距离 (像素)，根据雷达规格书（12米）

# --- SLAM 核心设置 ---
SLAM_CELL_RESOLUTION = 2
SLAM_MAP_GRID_DIMENSION = 1000
VISIT_COST_WEIGHT = 0.9
LOG_ODDS_OCC = 0.9
LOG_ODDS_FREE = 0.4
LOG_ODDS_MAX = 5.0
LOG_ODDS_MIN = -5.0

# --- 自主导航安全设置 ---
# 【重要】将安全距离从像素单位改为米
ROBOT_RADIUS_M = 0.2 # 机器人物理半径（米）
ROBOT_SAFETY_DISTANCE_M = 0.5 # 触发避障的最小安全距离（米）