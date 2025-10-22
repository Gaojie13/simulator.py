# simulator.py
import pygame
import math
import numpy as np
import config
# 【新增】导入新的硬件接口
from hardware_interface import Lidar, Chassis

# ... (其他导入保持不变) ...
from map_processor import create_costmap
from slam import SLAM
from exploration import Explorer
from path_planning import find_path_astar


class Simulator:
    def __init__(self):
        pygame.init()
        self.screen = pygame.display.set_mode((config.SCREEN_WIDTH, config.SCREEN_HEIGHT))
        pygame.display.set_caption("Real Robot SLAM")
        self.clock = pygame.time.Clock()

        # --- 【核心改造】初始化真实硬件 ---
        print("正在初始化硬件...")
        self.lidar = Lidar()
        self.chassis = Chassis()
        if not self.lidar.connect():
            self.running = False
            return

        # 机器人初始位姿(0,0,0)，SLAM将以此为世界坐标系原点
        initial_pose = {'x': 0, 'y': 0, 'theta': 0}
        self.slam = SLAM(initial_pose_px=initial_pose, is_real_robot=True)  # 传入标志

        self.running = True
        self.explorer = Explorer()
        self.exploration_mode = False
        self.frontier_stack = []
        self.current_path_to_frontier = []
        # (返航逻辑暂时移除，因为没有预设的出口和起点)

    def _process_lidar_data(self, angles, distances_m):
        """将真实雷达数据(角度, 距离<米>)转换为SLAM系统需要的格式(角度, 距离<像素>)"""
        if angles is None or distances_m is None or len(angles) == 0:
            return []

        # 距离单位从米转换为像素
        distances_px = distances_m * config.PIXELS_PER_METER

        # 打包成 [(angle, dist), ...] 的格式
        # 注意：真实雷达的角度是相对于雷达自身的，这正好符合我们SLAM代码中“angle_offset”的定义
        scan_data = list(zip(angles, distances_px))
        return scan_data

    def _update_autonomous_movement(self):
        """根据规划的路径，向真实底盘发送移动指令。"""
        if not self.current_path_to_frontier:
            self.chassis.stop()  # 路径走完，停止
            return

        # 1. 路径点管理 (与之前相同)
        robot_pos_grid = (int(self.slam.robot_pose['x']), int(self.slam.robot_pose['y']))
        target_pos_grid = self.current_path_to_frontier[0]

        dist_to_target = math.sqrt(
            (robot_pos_grid[0] - target_pos_grid[0]) ** 2 + (robot_pos_grid[1] - target_pos_grid[1]) ** 2)
        if dist_to_target < 2:  # 到达路径点
            self.current_path_to_frontier.pop(0)
            if not self.current_path_to_frontier:
                self.chassis.stop()
                return
            target_pos_grid = self.current_path_to_frontier[0]

        # 2. “停-转-走”逻辑，但现在是发送硬件指令
        target_angle = math.degrees(math.atan2(
            -(target_pos_grid[1] - self.slam.robot_pose['y']),
            target_pos_grid[0] - self.slam.robot_pose['x']
        ))
        angle_diff = (target_angle - self.slam.robot_pose['theta'] + 180) % 360 - 180

        if abs(angle_diff) > 5:
            self.chassis.stop()  # 先停下再转
            # 根据角度差异决定旋转方向
            turn_speed = config.ROBOT_ROTATION_SPEED_DEG_PER_S if angle_diff > 0 else -config.ROBOT_ROTATION_SPEED_DEG_PER_S
            self.chassis.rotate(turn_speed)
        else:
            # 角度对准，前进
            self.chassis.move_forward(config.ROBOT_SPEED_M_PER_S)

    def _handle_manual_input(self):
        """处理手动控制的键盘输入，发送到底盘。"""
        keys = pygame.key.get_pressed()
        if keys[pygame.K_w] or keys[pygame.K_UP]:
            self.chassis.move_forward(config.ROBOT_SPEED_M_PER_S)
        elif keys[pygame.K_s] or keys[pygame.K_DOWN]:
            self.chassis.move_forward(-config.ROBOT_SPEED_M_PER_S)
        elif keys[pygame.K_a] or keys[pygame.K_LEFT]:
            self.chassis.rotate(config.ROBOT_ROTATION_SPEED_DEG_PER_S)
        elif keys[pygame.K_d] or keys[pygame.K_RIGHT]:
            self.chassis.rotate(-config.ROBOT_ROTATION_SPEED_DEG_PER_S)
        else:
            self.chassis.stop()

    def run(self):
        """主循环，现在驱动真实机器人。"""
        while self.running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    self.running = False
                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_e:
                        self.exploration_mode = not self.exploration_mode
                        self.current_path_to_frontier = []
                        print(f"自主探索模式: {'开启' if self.exploration_mode else '关闭'}")
                        if not self.exploration_mode:
                            self.chassis.stop()  # 关闭时确保机器人停止

            # --- 1. 高层决策 (与之前类似) ---
            if self.exploration_mode and not self.current_path_to_frontier:
                safety_radius_grid = (config.ROBOT_RADIUS_M * config.PIXELS_PER_METER) / config.SLAM_CELL_RESOLUTION
                costmap = create_costmap(self.slam.slam_map, safety_radius_grid)
                current_frontiers = self.explorer.find_frontiers(self.slam.slam_map)

                if current_frontiers:
                    robot_pos = self.slam.robot_pose
                    current_frontiers.sort(
                        key=lambda p: math.sqrt((p[0] - robot_pos['x']) ** 2 + (p[1] - robot_pos['y']) ** 2))
                    target_frontier = current_frontiers[0]  # 选择最近的

                    robot_pose_grid = (int(robot_pos['x']), int(robot_pos['y']))
                    path = find_path_astar(self.slam.slam_map, costmap, self.slam.visit_map, robot_pose_grid,
                                           target_frontier)
                    if path:
                        self.current_path_to_frontier = path
                else:
                    print("没有发现新的边界，探索完成！")
                    self.exploration_mode = False
                    self.chassis.stop()

            # --- 2. 底层执行 ---
            if self.exploration_mode:
                self._update_autonomous_movement()
            else:
                self._handle_manual_input()

            # --- 3. 感知与建图 ---
            # 从真实硬件获取里程计和雷达数据
            odometry = self.chassis.get_odometry()
            angles, distances_m = self.lidar.get_scan()

            # 处理数据并更新SLAM
            scan_data = self._process_lidar_data(angles, distances_m)
            self.slam.update(odometry, scan_data)

            # --- 4. 渲染 ---
            self._render_view(scan_data)
            pygame.display.flip()
            self.clock.tick(10)  # 真实世界中，循环频率可以降低

        # --- 5. 清理 ---
        self.lidar.disconnect()
        self.chassis.stop()
        pygame.quit()

    # _render_view 方法基本保持不变，因为我们依然是在屏幕上画出SLAM地图
    def _render_view(self, scan_data):
        # ... (此函数代码无需修改，直接从您原来的simulator.py复制过来即可)
        self.screen.fill(config.BACKGROUND_COLOR)
        pose = self.slam.robot_pose
        view_w_grid = int(self.screen.get_width() / config.SLAM_CELL_RESOLUTION)
        view_h_grid = int(self.screen.get_height() / config.SLAM_CELL_RESOLUTION)
        view_start_x = max(0, int(pose['x']) - view_w_grid // 2)
        view_end_x = min(self.slam.map_grid_size, view_start_x + view_w_grid)
        view_start_y = max(0, int(pose['y']) - view_h_grid // 2)
        view_end_y = min(self.slam.map_grid_size, view_start_y + view_h_grid)
        view_start_x = max(0, view_end_x - view_w_grid)
        view_start_y = max(0, view_end_y - view_h_grid)
        map_viewport = self.slam.slam_map[view_start_y:view_end_y, view_start_x:view_end_x]
        if map_viewport.size == 0: return
        prob_map = 1 / (1 + np.exp(-map_viewport))
        color_map = np.full((*map_viewport.shape, 3), config.SLAM_UNKNOWN_COLOR, dtype=np.uint8)
        color_map[prob_map > 0.8] = config.SLAM_WALL_COLOR
        color_map[prob_map < 0.2] = config.SLAM_PATH_COLOR
        transposed_map = color_map.transpose((1, 0, 2))
        viewport_surface = pygame.surfarray.make_surface(transposed_map)
        scaled_surface = pygame.transform.scale(viewport_surface, (self.screen.get_width(), self.screen.get_height()))
        self.screen.blit(scaled_surface, (0, 0))
        robot_float_x_grid = pose['x']
        robot_float_y_grid = pose['y']
        robot_x_in_viewport_grid = robot_float_x_grid - view_start_x
        robot_y_in_viewport_grid = robot_float_y_grid - view_start_y
        pixels_per_grid = self.screen.get_width() / view_w_grid
        draw_x = int(robot_x_in_viewport_grid * pixels_per_grid)
        draw_y = int(robot_y_in_viewport_grid * pixels_per_grid)
        lidar_color = (0, 255, 0, 100)
        # 限制渲染的光束数量，避免卡顿
        for i in range(0, len(scan_data), 5):
            angle_offset, distance_pixel = scan_data[i]
            if distance_pixel < config.LIDAR_RANGE_PIXELS:
                world_angle = pose['theta'] + angle_offset
                rad = math.radians(world_angle)
                dist_on_screen = (distance_pixel / config.SLAM_CELL_RESOLUTION) * pixels_per_grid
                end_x = draw_x + dist_on_screen * math.cos(rad)
                end_y = draw_y - dist_on_screen * math.sin(rad)
                pygame.draw.line(self.screen, lidar_color, (draw_x, draw_y), (end_x, end_y), 1)
        pygame.draw.circle(self.screen, config.ROBOT_VIEW_COLOR, (draw_x, draw_y), 8)
        rad = math.radians(pose['theta'])
        end_x_line = draw_x + 20 * math.cos(rad)
        end_y_line = draw_y - 20 * math.sin(rad)
        pygame.draw.line(self.screen, config.RED, (draw_x, draw_y), (int(end_x_line), int(end_y_line)), 3)