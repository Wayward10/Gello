
import numpy as np

import time
from typing import Optional, Callable, Tuple, List

import dashboard_client
import rtde_control
import rtde_receive
import rtde_io

class UR5eController:
    """UR5e机器人控制器类"""

    def __init__(self, host: str):
        """
        初始化UR5e控制器

        Args:
            host: 机器人IP地址
            port: 连接端口，默认30002 (125Hz)
            timeout: 连接超时时间
        """
        self.host = host

        self.dashboard = None
        self.rtde_receive = None # 都是非阻塞的 直接读取最近的一次值
        self.rtde_control = None
        self.rtde_io = None

    def connect(self) -> bool:
        """连接到UR5e机器人"""
        try:
            self.dashboard = dashboard_client.DashboardClient(self.host)
            self.rtde_receive = rtde_receive.RTDEReceiveInterface(self.host)
            self.rtde_control = rtde_control.RTDEControlInterface(self.host)
            self.rtde_io = rtde_io.RTDEIOInterface(self.host)

            self.dashboard.connect()

            return True

        except Exception as e:
            print(f"连接失败: {e}")
            return False


    def disconnect(self):
        """断开连接"""
        if self.dashboard:
            try:
                self.dashboard.close()
            except:
                pass
            self.dashboard = None
        if self.rtde_receive:
            try:
                self.rtde_receive.disconnect()
            except:
                pass
            self.rtde_receive = None
        if self.rtde_control:
            try:
                self.rtde_control.disconnect()
            except:
                pass
            self.rtde_control = None
        if self.rtde_io:
            try:
                self.rtde_io.disconnect()
            except:
                pass
            self.rtde_io = None
        self.connected = False
        print(f"已断开与UR5e机器人的连接: {self.host}")


    def read(self)->dict:
        # 读取末端笛卡尔数据
        actual_tcp_pose = self.rtde_receive.getActualTCPPose()
        actual_tcp_speed = self.rtde_receive.getActualTCPSpeed()
        actual_tcp_force = self.rtde_receive.getActualTCPForce()

        target_tcp_pose = self.rtde_receive.getTargetTCPPose()
        target_tcp_speed = self.rtde_receive.getTargetTCPSpeed()

        # 读取关节数据
        actual_q = self.rtde_receive.getActualQ()
        actual_qd = self.rtde_receive.getActualQd()
        actual_current = self.rtde_receive.getActualCurrent()
        target_q = self.rtde_receive.getTargetQ()
        target_qd = self.rtde_receive.getTargetQd()
        target_torque = self.rtde_receive.getTargetMoment()

        return {
            "actual_tcp_pose": actual_tcp_pose,
            "actual_tcp_speed": actual_tcp_speed,
            "actual_tcp_force": actual_tcp_force,
            "target_tcp_pose": target_tcp_pose,
            "target_tcp_speed": target_tcp_speed,
            "actual_q": actual_q,
            "actual_qd": actual_qd,
            "actual_current": actual_current,
            "target_q": target_q,
            "target_qd": target_qd,
            "target_torque": target_torque
        }
