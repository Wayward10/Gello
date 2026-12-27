#!/usr/bin/env python3

import os
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
import numpy as np
import sys
import argparse
import time
from typing import Optional
from collections import deque
from rclpy.duration import Duration
import functools

# ROS2 消息类型
from std_msgs.msg import Header, Bool, Float64MultiArray
from sensor_msgs.msg import JointState, CompressedImage
from geometry_msgs.msg import PoseStamped
from device_interfaces.msg import UrStates, Joints, EEFPos, GelloStates
from dh_gripper_driver.msg import GripperCtrl, GripperState  # 添加 GripperState
# 自定义UR5e控制器
from .websocket_client import WebsocketClient
import cv2

# 可选导入pyrealsense2（仅在需要硬件相机时使用）
try:
    import pyrealsense2 as rs
    REALSENSE_AVAILABLE = True
except ImportError:
    REALSENSE_AVAILABLE = False
    rs = None

class RealSenseCameras:
    """使用 pyrealsense2 管理多个 RealSense 相机"""
    def __init__(self, width=640, height=480, fps=30):
        if not REALSENSE_AVAILABLE:
            raise ImportError("pyrealsense2 not available. Install it with: pip install pyrealsense2")

        self.pipelines = {}
        self.serial_map = {
            "camera_h": os.getenv("GELLO_CAMERA_H", ""),  # 顶部
            "camera_l": os.getenv("GELLO_CAMERA_L", ""),  # 左手
            "camera_r": os.getenv("GELLO_CAMERA_R", "")   # 右手
        }
        if not all(self.serial_map.values()) or len(set(self.serial_map.values())) != 3:
            raise ValueError("Set three distinct GELLO_CAMERA_H, GELLO_CAMERA_L and GELLO_CAMERA_R serials")
        self.width = width
        self.height = height
        self.fps = fps

        ctx = rs.context()
        devices = ctx.query_devices()
        available_serials = [dev.get_info(rs.camera_info.serial_number) for dev in devices]

        for name, serial in self.serial_map.items():
            if serial in available_serials:
                try:
                    pipeline = rs.pipeline()
                    config = rs.config()
                    config.enable_device(serial)
                    config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)

                    pipeline.start(config)
                    self.pipelines[name] = pipeline

                    for _ in range(5):
                        try:
                            pipeline.wait_for_frames(timeout_ms=1000)
                        except:
                            pass
                except Exception as e:
                    print(f"Failed to start camera {name} ({serial}): {e}")
            else:
                print(f"Warning: Camera {name} ({serial}) not found!")

    def get_frames(self):
        frames = {}
        for name, pipeline in self.pipelines.items():
            try:
                frames_set = pipeline.wait_for_frames(timeout_ms=2000)
                color_frame = frames_set.get_color_frame()
                if color_frame:
                    #frames[name] = np.asanyarray(color_frame.get_data())
                    frame_data = np.asanyarray(color_frame.get_data())
                    frames[name] = cv2.cvtColor(frame_data, cv2.COLOR_BGR2RGB)

            except Exception as e:
                print(f"Error capturing from {name}: {e}")
        return frames


    def stop(self):
        for name, pipeline in self.pipelines.items():
            try:
                pipeline.stop()
            except Exception:
                pass

class WebSocketNode(Node):

    def __init__(self):
        super().__init__("websocket_client_node")
        self.declare_parameter('url', 'ws://policy.invalid:8000')
        self.declare_parameter('publish_rate', 125.0)
        self.declare_parameter('connection_timeout', 5.0)
        self.declare_parameter('mode', 'joint')
        self.declare_parameter('use_hardware_camera', False)  # 默认使用ROS2话题订阅图像（支持bag包）


        # 获取参数
        self.url = self.get_parameter('url').get_parameter_value().string_value
        self.publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value
        self.connection_timeout = self.get_parameter('connection_timeout').get_parameter_value().double_value
        self.mode = self.get_parameter('mode').get_parameter_value().string_value
        self.use_hardware_camera = self.get_parameter('use_hardware_camera').get_parameter_value().bool_value


        self.left_ur_joint = None
        self.right_ur_joint = None
        self.left_ur_eef = None
        self.right_ur_eef = None
        self.left_gripper_state = None # 添加夹爪状态变量
        self.right_gripper_state = None

        # 图像缓存（用于ROS2话题订阅）
        self.image_frames = {
            'camera_h': None,
            'camera_l': None,
            'camera_r': None
        }

        # 连接到机器人
        self.websocket = WebsocketClient(self.url)
        self.action_queue = deque()

        # 尝试初始连接（如果失败，会在定时器中重试）
        self.get_logger().info(f"初始化WebSocket客户端，服务器地址: {self.url}")
        if not self.websocket.connect():
            self.get_logger().warning("初始WebSocket连接失败，将在定时器中自动重试")

        # 根据参数选择相机源
        if self.use_hardware_camera:
            try:
                self.cameras = RealSenseCameras()
                self.get_logger().info("✓ 成功初始化硬件RealSense相机")
            except Exception as e:
                self.get_logger().error(f"✗ 硬件相机初始化失败: {e}")
                self.get_logger().warn("自动回退到ROS2话题订阅图像")
                self.cameras = None
                self.use_hardware_camera = False  # 强制设置为False，避免后续错误
        else:
            self.cameras = None
            self.get_logger().info("使用ROS2话题订阅图像（支持bag包播放）")

        # 发布器（使用标准 JointState topic）
        # 注意：话题名称必须与 ur5e_node.py 中订阅的话题一致
        # ur5e_node.py 订阅: {namespace}/websocket/action
        self.left_websocket_state_publisher = self.create_publisher(
            JointState,
            'left/websocket/action',  # 修改为 action 以匹配 ur5e_node 订阅
            10
        )
        self.right_websocket_state_publisher = self.create_publisher(
            JointState,
            'right/websocket/action',  # 修改为 action 以匹配 ur5e_node 订阅
            10
        )

        self.left_gripper_publisher = self.create_publisher(GripperCtrl, "left/gripper/ctrl", 10)
        self.right_gripper_publisher = self.create_publisher(GripperCtrl, "right/gripper/ctrl", 10)

        # 订阅关节、TCP 与图像话题（统一）
        self.get_logger().info("订阅 UR5e 关节、TCP 位姿以及（必要时的）图像话题")

        # 订阅左侧关节状态（JointState 包含7个位置：前6个关节 + 第7个夹爪）
        self.create_subscription(
            JointState,
            '/left/ur5e/actual_joints',
            functools.partial(self.left_joints_callback),
            10
        )

        # 订阅左侧TCP位姿
        self.create_subscription(
            PoseStamped,
            '/left/ur5e/actual_tcp_pose',
            functools.partial(self.left_tcp_callback),
            10
        )

        # 订阅右侧关节状态
        self.create_subscription(
            JointState,
            '/right/ur5e/actual_joints',
            functools.partial(self.right_joints_callback),
            10
        )

        # 订阅右侧TCP位姿
        self.create_subscription(
            PoseStamped,
            '/right/ur5e/actual_tcp_pose',
            functools.partial(self.right_tcp_callback),
            10
        )

        # 当不使用硬件相机时，从 ROS 话题订阅图像（包括播放bag包的情况）
        if not self.use_hardware_camera:
            self.get_logger().info("不使用硬件相机，订阅 ROS2 图像话题（支持bag包播放）")
            self.create_subscription(
                CompressedImage,
                '/head/color/image_raw/compressed',
                functools.partial(self.image_callback, cam_name='camera_h'),
                10
            )
            self.create_subscription(
                CompressedImage,
                '/left/color/image_raw/compressed',
                functools.partial(self.image_callback, cam_name='camera_l'),
                10
            )
            self.create_subscription(
                CompressedImage,
                '/right/color/image_raw/compressed',
                functools.partial(self.image_callback, cam_name='camera_r'),
                10
            )

        # 定时器
        self.state_timer = self.create_timer(
            1.0 / self.publish_rate,
            self.publish_state
        )

        # 状态变量
        self.connected = False
        self.last_position = np.zeros(6)
        self.last_joint_angles = np.zeros(6)

        # 连接到机器人
        self.publish_num = 0

        # 日志打印控制
        self.step_count = 0
        self.log_freq = 10  # 每10步打印一次



    def pose_to_6d(self, pose: PoseStamped) -> np.ndarray:
        """将PoseStamped转换为6维向量 [x, y, z, roll, pitch, yaw]与 easy_inference_ur5e_0112.py 保持一致：使用欧拉角而不是旋转向量
        """
        pos = np.array([
            float(pose.pose.position.x),
            float(pose.pose.position.y),
            float(pose.pose.position.z),
        ], dtype=np.float32)

        # 四元数转欧拉角（与训练时的 UREEFPoseProcessor._quaternion_to_euler 保持一致）
        # 四元数顺序：(qx, qy, qz, qw)
        qx = float(pose.pose.orientation.x)
        qy = float(pose.pose.orientation.y)
        qz = float(pose.pose.orientation.z)
        qw = float(pose.pose.orientation.w)

        # Roll (x-axis rotation)
        sinr_cosp = 2 * (qw * qx + qy * qz)
        cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
        roll = np.arctan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2 * (qw * qy - qz * qx)
        if abs(sinp) >= 1:
            pitch = np.copysign(np.pi / 2, sinp)
        else:
            pitch = np.arcsin(sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        yaw = np.arctan2(siny_cosp, cosy_cosp)

        euler = np.array([roll, pitch, yaw], dtype=np.float32)

        return np.concatenate([pos, euler], axis=0)

    def left_joints_callback(self, msg: JointState):
        """左侧关节状态回调（Rosbag模式）前6个关节为UR5e关节角度，第7个关节（索引6）为夹爪状态"""
        if len(msg.position) >= 6:
            # 前6个关节角度
            self.left_ur_joint = list(msg.position[:6])
            # 第7个关节为夹爪（如果存在），否则使用默认值 0.0
            if len(msg.position) >= 7:
                self.left_gripper_state = float(msg.position[6])
            else:
                # 如果没有第7个元素，设置默认值
                self.left_gripper_state = 0.0
            # 调试日志（仅在首次接收时打印）
            if not hasattr(self, '_left_joints_received'):
                self.get_logger().info(f"✓ 收到左侧关节数据: {len(msg.position)}个关节")
                self._left_joints_received = True

    def left_tcp_callback(self, msg: PoseStamped):
        """左侧TCP位姿回调（Rosbag模式）"""
        self.left_ur_eef = self.pose_to_6d(msg).tolist()
        # 调试日志（仅在首次接收时打印）
        if not hasattr(self, '_left_tcp_received'):
            self.get_logger().info("✓ 收到左侧TCP位姿数据")
            self._left_tcp_received = True

    def right_joints_callback(self, msg: JointState):
        """右侧关节状态回调（Rosbag模式）
        前6个关节为UR5e关节角度，第7个关节（索引6）为夹爪状态
        """
        if len(msg.position) >= 6:
            # 前6个关节角度
            self.right_ur_joint = list(msg.position[:6])
            # 第7个关节为夹爪（如果存在），否则使用默认值 0.0
            if len(msg.position) >= 7:
                self.right_gripper_state = float(msg.position[6])
            else:
                # 如果没有第7个元素，设置默认值
                self.right_gripper_state = 0.0
            # 调试日志（仅在首次接收时打印）
            if not hasattr(self, '_right_joints_received'):
                self.get_logger().info(f"✓ 收到右侧关节数据: {len(msg.position)}个关节")
                self._right_joints_received = True

    def right_tcp_callback(self, msg: PoseStamped):
        """右侧TCP位姿回调（Rosbag模式）"""
        self.right_ur_eef = self.pose_to_6d(msg).tolist()
        # 调试日志（仅在首次接收时打印）
        if not hasattr(self, '_right_tcp_received'):
            self.get_logger().info("✓ 收到右侧TCP位姿数据")
            self._right_tcp_received = True

    def image_callback(self, msg: CompressedImage, cam_name: str):
        """图像回调（Rosbag模式）"""
        try:
            np_arr = np.frombuffer(msg.data, dtype=np.uint8)
            img_bgr = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if img_bgr is not None:
                img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
                # 调整大小到(640, 480)，与 easy_inference_ur5e_0112.py 一致
                if img_rgb.shape[:2] != (480, 640):
                    img_rgb = cv2.resize(img_rgb, (640, 480))
                # 确保是uint8类型（与easy_inference_ur5e_0112.py一致）
                if img_rgb.dtype != np.uint8:
                    img_rgb = img_rgb.astype(np.uint8)
                self.image_frames[cam_name] = img_rgb
        except Exception as e:
            self.get_logger().warn(f"解码图像 {cam_name} 失败: {e}")


    def publish_state(self):
        """发布状态到WebSocket"""
        if self.left_ur_joint is None or self.right_ur_joint is None:
            self.get_logger().warning("等待UR5e状态数据...")
            return

        if self.left_ur_eef is None or self.right_ur_eef is None:
            self.get_logger().warning("等待UR5e TCP位姿数据...")
            return

        if self.left_gripper_state is None or self.right_gripper_state is None:
            self.get_logger().warning("等待夹爪状态数据...")
            return

        # 检查WebSocket连接状态
        if self.websocket.connection is None:
            # 尝试重连（每5秒尝试一次）
            if not hasattr(self, '_last_reconnect_time'):
                self._last_reconnect_time = 0.0
            current_time = time.time()
            if current_time - self._last_reconnect_time > 5.0:
                self.get_logger().info(f"尝试重新连接到WebSocket服务器: {self.url}")
                if self.websocket.connect():
                    self.get_logger().info("✓ WebSocket连接成功")
                else:
                    self.get_logger().warning("✗ WebSocket连接失败，5秒后重试")
                self._last_reconnect_time = current_time
            return

        # 构建26维状态向量：[左6关节, 左1夹爪, 右6关节, 右1夹爪, 左6EEF, 右6EEF]
        self.state = np.concatenate((
            np.array(self.left_ur_joint),      # 6维：左臂关节角度 [0:6]
            np.array([self.left_gripper_state]),   # 1维：左夹爪位置 [6:7]
            np.array(self.right_ur_joint),     # 6维：右臂关节角度 [7:13]
            np.array([self.right_gripper_state]),  # 1维：右夹爪位置 [13:14]
            np.array(self.left_ur_eef),        # 6维：左臂末端位姿 [14:20] (x, y, z, roll, pitch, yaw)
            np.array(self.right_ur_eef)        # 6维：右臂末端位姿 [20:26] (x, y, z, roll, pitch, yaw)
        ), axis=0)

        # 验证状态维度
        if len(self.state) != 26:
            self.get_logger().error(f"状态维度错误：期望26维，实际{len(self.state)}维")
            return

        action = None
        action_source = "server"
        chunk_size = 1

        if len(getattr(self, "action_queue", [])) == 0:
            # 获取图像
            if self.use_hardware_camera and self.cameras is not None:
                try:
                    frames = self.cameras.get_frames()
                except Exception as e:
                    self.get_logger().warn(f"硬件相机获取图像失败: {e}，回退到ROS2话题")
                    self.use_hardware_camera = False
                    frames = {}
                    for cam_name in ['camera_h', 'camera_l', 'camera_r']:
                        if self.image_frames[cam_name] is not None:
                            frames[cam_name] = self.image_frames[cam_name]
                        else:
                            frames[cam_name] = np.zeros((480, 640, 3), dtype=np.uint8)
            else:
                # 从ROS2话题获取图像
                frames = {}
                for cam_name in ['camera_h', 'camera_l', 'camera_r']:
                    if self.image_frames[cam_name] is not None:
                        frames[cam_name] = self.image_frames[cam_name]
                    else:
                        # 如果没有图像，使用零图像
                        frames[cam_name] = np.zeros((480, 640, 3), dtype=np.uint8)

            # 打印发送的状态（每 log_freq 步打印一次）
            if self.step_count % self.log_freq == 0:
                self.get_logger().info(f"\n{'='*80}")
                self.get_logger().info(f"[步骤 {self.step_count:6d}]")
                self.get_logger().info(f"{'='*80}")
                self.get_logger().info(f"📤 发送的状态 (26维):")
                # 状态格式：[左6关节, 左1夹爪, 右6关节, 右1夹爪, 左6EEF, 右6EEF]
                self.get_logger().info(f"  左臂关节(6): {[f'{x:.6f}' for x in self.state[0:6]]}")
                self.get_logger().info(f"  左夹爪(1): {self.state[6]:.6f}")
                self.get_logger().info(f"  右臂关节(6): {[f'{x:.6f}' for x in self.state[7:13]]}")
                self.get_logger().info(f"  右夹爪(1): {self.state[13]:.6f}")
                self.get_logger().info(f"  左EEF(6): {[f'{x:.6f}' for x in self.state[14:20]]}")
                self.get_logger().info(f"  右EEF(6): {[f'{x:.6f}' for x in self.state[20:26]]}")

            # 发送观测数据，检查是否成功
            if not self.websocket.send_observation(frames, self.state):
                self.get_logger().warning("发送观测数据失败，连接可能已断开")
                return

            # 接收动作数据
            result = self.websocket.receive_action()
            if result is None:
                if self.step_count % self.log_freq == 0:
                    self.get_logger().warning("未接收到动作数据（可能服务器正在处理或连接问题）")
                return

            # 兼容旧版返回仅包含动作数组的情况
            if isinstance(result, np.ndarray):
                action = result
                chunk_size = 1
            else:
                try:
                    action, chunk_size = result
                except Exception as e:
                    self.get_logger().error(f"解析动作返回值失败: {e}, result 类型: {type(result)}")
                    return
            if isinstance(action, np.ndarray) and action.ndim == 2:
                if action.shape[0] == 0:
                    self.get_logger().error("动作chunk为空")
                    return
                if action.shape[1] != 26:
                    self.get_logger().error(f"动作维度错误：期望26维，实际{action.shape[1]}维")
                    return
                if action.shape[0] > 1:
                    for extra_action in action[1:]:
                        self.action_queue.append(extra_action)
                action = action[0]
            elif isinstance(action, np.ndarray) and action.ndim == 1:
                chunk_size = 1
                if len(action) != 26:
                    self.get_logger().error(f"动作维度错误：期望26维，实际{len(action)}维")
                    return
            else:
                self.get_logger().error(f"动作数据格式不支持: ndim={action.ndim if isinstance(action, np.ndarray) else 'unknown'}")
                return
        else:
            action = self.action_queue.popleft()
            action_source = "buffer"
            if len(action) != 26:
                self.get_logger().error(f"缓存动作维度错误：期望26维，实际{len(action)}维")
                return

        # 检查动作是否包含NaN（双重保险）
        if np.any(np.isnan(action)) or np.any(np.isinf(action)):
            self.get_logger().error(f"接收到的动作包含NaN或Inf值，跳过此次控制")
            self.get_logger().error(f"  NaN位置: {np.where(np.isnan(action))[0]}")
            self.get_logger().error(f"  Inf位置: {np.where(np.isinf(action))[0]}")
            return

        # 打印接收的动作（每 log_freq 步打印一次）
        if self.step_count % self.log_freq == 0:
            self.get_logger().info(f"\n📥 接收的动作 (26维):")
            if chunk_size > 1:
                self.get_logger().info(f"  本次收到 {chunk_size} 个动作chunk，正在执行第一个{('（缓冲中）' if len(self.action_queue)>0 else '')}")
            if action_source == "buffer":
                self.get_logger().info("  动作来源: 缓存chunk")
            # 动作格式：[左6关节, 左1夹爪, 右6关节, 右1夹爪, 左6EEF, 右6EEF]
            self.get_logger().info(f"  左臂关节(6): {[f'{x:.6f}' for x in action[0:6]]}")
            self.get_logger().info(f"  左夹爪(1): {action[6]:.6f}")
            self.get_logger().info(f"  右臂关节(6): {[f'{x:.6f}' for x in action[7:13]]}")
            self.get_logger().info(f"  右夹爪(1): {action[13]:.6f}")
            self.get_logger().info(f"  左EEF(6): {[f'{x:.6f}' for x in action[14:20]]}")
            self.get_logger().info(f"  右EEF(6): {[f'{x:.6f}' for x in action[20:26]]}")
            self.get_logger().info(f"{'='*80}\n")

        self.step_count += 1

        # 解析动作：格式为 [左6关节, 左1夹爪, 右6关节, 右1夹爪, 左6EEF, 右6EEF]
        left_joints = action[0:6]
        left_gripper = action[6]
        right_joints = action[7:13]
        right_gripper = action[13]
        # EEF 动作被忽略（仅用于状态，不用于控制）

        # 限制夹爪值范围（UR5e 夹爪通常在 0-100 之间）
        left_gripper = np.clip(left_gripper, 0.0, 100.0)
        right_gripper = np.clip(right_gripper, 0.0, 100.0)
        # if left_gripper < 30.0:
        #     left_gripper = 0.0  # 完全闭合
        # if right_gripper < 30.0:
        #     right_gripper = 0.0  # 完全闭合

        # 限制关节角度在合理范围内（-π 到 π）
        left_joints = np.clip(left_joints, -np.pi, np.pi)
        right_joints = np.clip(right_joints, -np.pi, np.pi)

        # 使用标准 JointState 发布关节和夹爪（保留 GripperCtrl 控制消息）
        left_js = JointState()
        left_js.header.stamp = self.get_clock().now().to_msg()
        left_js.name = [f'left_joint_{i+1}' for i in range(6)] + ['left_gripper']
        left_js.position = left_joints.tolist() + [float(left_gripper)]

        right_js = JointState()
        right_js.header.stamp = self.get_clock().now().to_msg()
        right_js.name = [f'right_joint_{i+1}' for i in range(6)] + ['right_gripper']
        right_js.position = right_joints.tolist() + [float(right_gripper)]

        # 设置夹爪命令（保留现有控制逻辑）
        left_gripper_cmd = GripperCtrl()
        left_gripper_cmd.position = float(left_gripper)
        left_gripper_cmd.force = 100.0
        left_gripper_cmd.speed = 100.0

        right_gripper_cmd = GripperCtrl()
        right_gripper_cmd.position = float(right_gripper)
        right_gripper_cmd.force = 100.0
        right_gripper_cmd.speed = 100.0

        # 发布关节控制命令
        self.left_websocket_state_publisher.publish(left_js)
        self.right_websocket_state_publisher.publish(right_js)

        # 每次推理都发布夹爪命令，确保控制频率一致
        self.left_gripper_publisher.publish(left_gripper_cmd)
        self.right_gripper_publisher.publish(right_gripper_cmd)

        # 调试：确认发布成功（每 log_freq 步打印一次）
        if self.step_count % self.log_freq == 0:
            self.get_logger().info(f"✓ 已发布控制命令:")
            self.get_logger().info(f"  左臂关节: {left_js.position[:6]}")
            self.get_logger().info(f"  左夹爪: {left_gripper_cmd.position:.2f}")
            self.get_logger().info(f"  右臂关节: {right_js.position[:6]}")
            self.get_logger().info(f"  右夹爪: {right_gripper_cmd.position:.2f}")
            self.get_logger().info(f"  话题: left/websocket/action, right/websocket/action")
            self.get_logger().info(f"  夹爪话题: left/gripper/ctrl, right/gripper/ctrl")

    def destroy_node(self):
        """节点销毁"""
        if getattr(self, 'cameras', None) is not None:
            self.cameras.stop()
        if getattr(self, 'websocket', None) is not None:
            self.websocket.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    websocket_publisher = WebSocketNode()
    rclpy.spin(websocket_publisher)
    websocket_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
