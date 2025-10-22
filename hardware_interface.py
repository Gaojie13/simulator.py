# hardware_interface.py
import serial
import time
import numpy as np
import config


# =================================================================================
#  真实雷达接口 (Lidar Interface)
#  - 这部分代码基本是从您的 real_lidar.py 迁移和封装而来
# =================================================================================

class Lidar:
    """
    封装RPLIDAR C1雷达的硬件接口。
    """

    def __init__(self, port=config.LIDAR_SERIAL_PORT, baudrate=config.LIDAR_BAUDRATE, timeout=1):
        self.ser = None
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.FRAME_HEADER = b"\x54\x2C"

    def connect(self):
        """打开串口并初始化雷达。"""
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS
            )
            print(f"成功打开雷达串口：{self.port} (波特率: {self.baudrate})")
            self._init_lidar()
            return True
        except serial.SerialException as e:
            print(f"雷达串口打开失败：{e}")
            print("排查建议：1. 确认串口名称正确；2. 检查雷达硬件连接；3. 关闭占用串口的软件。")
            return False

    def _init_lidar(self):
        """发送启动扫描指令。"""
        start_cmd = b"\xA5\x20"
        self.ser.write(start_cmd)
        time.sleep(0.1)
        # 清除初始的应答数据
        self.ser.read_until(b"\xA5\x5A")  # 等待响应头
        print("雷达初始化成功，开始扫描...")

    def get_scan(self):
        """
        读取并解析一帧雷达数据。
        :return: (angles, distances) 的元组，angles单位为度，distances单位为米。
                 如果数据无效或未读取到，则返回 (None, None)。
        """
        while self.ser and self.ser.is_open:
            header = self.ser.read(2)
            if header == self.FRAME_HEADER:
                len_bytes = self.ser.read(2)
                if len(len_bytes) < 2: continue

                frame_len = len_bytes[0] + (len_bytes[1] << 8)
                frame_data = self.ser.read(frame_len)
                if len(frame_data) != frame_len: continue

                full_frame = header + len_bytes + frame_data
                return self._parse_lidar_frame(full_frame)
        return None, None

    def _parse_lidar_frame(self, frame):
        """解析雷达单帧数据（提取角度、距离）。"""
        angles = []
        distances = []
        data_len = frame[2] + (frame[3] << 8)
        point_count = data_len // 2
        if point_count == 0:
            return np.array([]), np.array([])

        for i in range(point_count):
            point_data = frame[4 + 2 * i: 6 + 2 * i]
            if len(point_data) < 2: continue

            # 此处解析逻辑与您的real_lidar.py完全一致
            angle_raw = ((point_data[1] & 0x1F) << 8) | point_data[0]
            angle_deg = angle_raw * 0.01
            distance_raw = (point_data[1] >> 5)  # 距离在第二个字节的高3位
            if angle_deg > 360:  # 过滤异常角度值
                continue

            distance_m = distance_raw * 0.004  # 距离分辨率为4mm

            if 0.05 <= distance_m <= 12.0:
                angles.append(angle_deg)
                distances.append(distance_m)

        return np.array(angles), np.array(distances)

    def disconnect(self):
        """停止扫描并关闭串口。"""
        if self.ser and self.ser.is_open:
            self.ser.write(b"\xA5\x25")  # 发送停止指令
            time.sleep(0.1)
            self.ser.close()
            print("雷达串口已关闭。")


# =================================================================================
#  真实底盘接口 (Chassis Interface) - 【【【重要占位符】】】
#  - 您需要根据您的机器人底盘的具体情况（例如ROS、串口通信、SDK等）来实现这部分
# =================================================================================

class Chassis:
    """
    封装机器人底盘的控制和里程计读取接口。
    这是一个【占位符】类，您需要根据实际硬件填写具体实现。
    """

    def __init__(self):
        self._last_x = 0.0
        self._last_y = 0.0
        self._last_theta = 0.0
        print("底盘接口已初始化 (注意：当前为占位符实现)。")

    def move_forward(self, speed):
        """
        【待实现】发送指令让机器人以指定速度前进。
        例如：ser.write(f"MOVE:{speed}".encode())
        """
        print(f"[硬件指令] 前进，速度: {speed}")
        # 在真实代码中，这里会通过串口、网络等方式给下位机发指令

    def rotate(self, angular_speed):
        """
        【待实现】发送指令让机器人以指定角速度旋转。
        正值为左转(逆时针)，负值为右转(顺时针)。
        例如：ser.write(f"ROTATE:{angular_speed}".encode())
        """
        print(f"[硬件指令] 旋转，角速度: {angular_speed}")
        # 在真实代码中，这里会通过串口、网络等方式给下位机发指令

    def stop(self):
        """【待实现】发送指令让机器人停止。"""
        print(f"[硬件指令] 停止")

    def get_odometry(self):
        """
        【待实现】从底盘的编码器或IMU获取自上次调用以来的运动增量。
        这是SLAM定位准确性的关键！
        :return: 一个字典 {'dx': x方向移动距离(米), 'dy': y方向移动距离(米), 'dtheta': 旋转角度(度)}
        """
        # --- 模拟里程计数据 ---
        # 在您的真实实现中，您需要从硬件读取真实的编码器数据并计算增量。
        # 例如，查询下位机返回 "ODOM:dx,dy,dtheta" 格式的数据。
        # 这里我们暂时返回一个固定的小值来让程序跑通。
        dx_m, dy_m, dtheta_deg = 0.0, 0.0, 0.0

        # 这是一个非常简化的模拟，实际应从硬件获取
        # dx_m = (current_x_from_hardware - self._last_x)
        # dy_m = (current_y_from_hardware - self._last_y)
        # dtheta_deg = (current_theta_from_hardware - self._last_theta)
        # self._last_x, self._last_y, self._last_theta = ... 更新 ...

        return {'dx': dx_m, 'dy': dy_m, 'dtheta': dtheta_deg}