# map_processor.py
import numpy as np
from scipy.ndimage import distance_transform_edt


def create_costmap(slam_map, safety_radius_grid):
    """
    根据SLAM地图创建一个成本地图。
    :param slam_map: 原始的log-odds SLAM地图。
    :param safety_radius_grid: 机器人安全半径（单位：栅格）。低于此距离成本会急剧上升。
    :return: 一个与slam_map同样大小的成本地图数组。
    """
    # 1. 创建一个二值化的障碍物地图（墙=True, 其他=False）
    obstacle_map = slam_map > 0.1  # 任何log-odds大于0.1的都视为确定障碍物

    # 2. 计算每个非障碍物格子到最近障碍物的距离
    # distance_transform_edt会为每个False的格子计算其到最近True格子的欧几里得距离
    dist_transform = distance_transform_edt(np.logical_not(obstacle_map))

    # 3. 根据距离创建成本
    # 成本与到墙的距离成反比：离墙越近，成本越高
    costmap = np.full(slam_map.shape, 1000.0)  # 障碍物和未知区域成本很高

    # 只在已知是通路的地方计算成本
    safe_area = dist_transform > 0

    # 核心公式：成本 = (安全半径 / (到墙距离))^2
    # 这使得在安全半径内的成本急剧增加
    costmap[safe_area] = 1.0 + 50.0 * np.power(safety_radius_grid / (dist_transform[safe_area] + 1e-6), 2)

    # 确保成本不会无限大
    np.clip(costmap, 1, 1000, out=costmap)

    return costmap