#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
FR3 ROS2 Bag 转 H5 数据处理工具

此程序将 FR3 机器人的 ROS2 bag 数据转换为标准 H5 格式，支持不同话题的独立帧率处理。
使用 rosbag2_py 官方库处理 ROS2 bag 数据。

使用方法:
    python fr3_rosbag_to_h5_gello.py --bag_path <路径到ROS2 bag文件夹> --output_dir <输出目录>

输出格式:
  output_dir/
    ├── camera/
    │   ├── 0/
    │   │   └── camera_color.jpg
    │   ├── 1/...
    └── record/
        └── aligned_joints.h5
"""

import os
import glob
import shutil
import pandas as pd
import numpy as np
import h5py
import csv
import cv2
import argparse
import sys
import pickle
from typing import List, Dict, Tuple, Any
import tempfile
from tqdm import tqdm
import yaml
import json
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from sensor_msgs.msg import CompressedImage, JointState
from trajectory_msgs.msg import JointTrajectory
from std_msgs.msg import Bool, Float32  # 添加Float32导入

# =========================================================
# 常量定义
# =========================================================

# 话题及对应帧率设置
TOPIC_FRAME_RATES = {
    # 相机1图像话题 - 30帧
    '/camera/hand/color/image_raw/compressed': 30,
    '/camera/hand/depth/image_rect_raw/compressed': 30,
    '/camera/hand/color/camera_info': 30,
    '/camera/hand/depth/camera_info': 30,

    # 相机2图像话题 - 30帧
    '/camera/head/color/image_raw/compressed': 30,
    '/camera/head/depth/image_rect_raw/compressed': 30,
    '/camera/head/color/camera_info': 30,
    '/camera/head/depth/camera_info': 30,

    # 以下话题使用30帧
    '/joint_states': 30,  # 机械臂关节状态
    # '/fr3_gripper/joint_states': 30   # 机械臂关节状态
    '/gello/joint_states': 30,  # 机械臂控制命令
    '/gripper_client/target_gripper_width_percent': 30,  # 夹爪控制命令（百分比值）
}

# 分组话题列表
DEFAULT_TOPICS = list(TOPIC_FRAME_RATES.keys())

# =========================================================
# 工具函数
# =========================================================

def ensure_dir(directory):
    """确保目录存在，如果不存在则创建"""
    if not os.path.exists(directory):
        os.makedirs(directory)

def safe_convert_to_float_list(value_list, expected_length=None, default_value=0.0):
    """安全地将值列表转换为浮点数列表"""
    result = []

    # 如果输入为None或空，返回指定长度的零列表
    if value_list is None or len(value_list) == 0:
        return [default_value] * (expected_length or 0)

    # 尝试转换列表中的每个元素
    try:
        for value in value_list:
            try:
                result.append(float(value))
            except (ValueError, TypeError):
                result.append(default_value)
    except TypeError:
        # 如果value_list不可迭代，尝试直接转换
        try:
            result = [float(value_list)]
        except (ValueError, TypeError):
            result = [default_value]

    # 如果指定了期望长度，确保结果列表长度符合要求
    if expected_length is not None:
        # 如果列表太短，用默认值填充
        while len(result) < expected_length:
            result.append(default_value)
        # 如果列表太长，截断
        if len(result) > expected_length:
            result = result[:expected_length]

    return result

# =========================================================
# ROS Bag处理类
# =========================================================

class FR3Rosbag2Processor:
    def __init__(self, bag_path: str, output_base: str, bag_name: str, bag_topics: List[str] = None):
        """
        初始化 FR3 ROS Bag 处理器

        参数:
            bag_path: ROS bag文件路径
            output_base: 输出基础目录
            bag_name: bag文件名
            bag_topics: 要处理的话题列表，如果为None则使用默认列表
        """
        self.bag_path = bag_path
        self.bag_name = bag_name
        self.temp_dir = tempfile.mkdtemp(prefix="gello-", dir=output_base)
        self.csv_dir = os.path.join(self.temp_dir, 'csv')
        self.images_dir = os.path.join(self.temp_dir, 'images')

        # 创建输出目录结构
        self.sync_dir = os.path.join(self.temp_dir, 'sync')
        self.final_output_dir = os.path.join(output_base, "final_output")

        # 创建所需的目录
        ensure_dir(self.csv_dir)
        ensure_dir(self.images_dir)
        ensure_dir(self.sync_dir)

        # 创建最终输出目录结构
        self.bag_output_dir = os.path.join(self.final_output_dir, bag_name)
        ensure_dir(os.path.join(self.bag_output_dir, 'camera'))
        ensure_dir(os.path.join(self.bag_output_dir, 'record'))

        # 为两个相机创建图像目录
        ensure_dir(os.path.join(self.images_dir, 'hand'))
        ensure_dir(os.path.join(self.images_dir, 'head'))

        # 设置要处理的话题和帧率
        self.topics = bag_topics if bag_topics is not None else DEFAULT_TOPICS
        self.topic_frame_rates = TOPIC_FRAME_RATES

        # 存储找到的话题映射
        self.found_topics = {
            'hand': None,  # 改为hand和head
            'head': None,
            'joint_states': None,
            'arm_action': None,
            'gripper_action': None,
        }

        # 初始化数据缓存
        self.data_cache = {
            'arm_states_data': {},       # 机械臂关节状态
            'gripper_states_data': {},   # 夹爪状态
            'arm_actions_data': {},      # 机械臂控制命令
            'gripper_actions_data': {},  # 夹爪控制命令
            'hand_timestamps': [],       # 相机1图像时间戳
            'head_timestamps': []        # 相机2图像时间戳
        }

    def process_bag(self) -> bool:
        """处理ROS2 bag，提取数据"""
        try:
            print(f"\n开始处理FR3 ROS2 bag文件夹: {self.bag_path}")

            # 检查bag路径是否存在
            if not os.path.exists(self.bag_path):
                print(f"错误: bag路径不存在: {self.bag_path}")
                return False

            # 设置rosbag2读取器
            storage_options = StorageOptions(
                uri=self.bag_path,
                storage_id='sqlite3'
            )
            converter_options = ConverterOptions(
                input_serialization_format='cdr',
                output_serialization_format='cdr'
            )

            reader = SequentialReader()
            reader.open(storage_options, converter_options)

            # 获取话题信息
            topic_types = reader.get_all_topics_and_types()
            type_map = {topic_info.name: topic_info.type for topic_info in topic_types}

            # 打印话题信息
            print("\nROS2 bag中的话题信息:")
            print("=" * 80)
            for topic, msg_type in type_map.items():
                print(f"话题: {topic}")
                print(f"类型: {msg_type}")
                print("-" * 80)

            # 将可用话题映射到我们需要的话题类型
            self._map_topics(type_map)

            # 提取数据
            self._extract_data(reader, type_map)

            # 保存提取的数据到CSV文件
            self._save_data_to_csv()

            # 打印提取的数据统计
            self._print_extraction_stats()

            return True

        except Exception as e:
            print(f"处理ROS2 bag时出错: {str(e)}")
            import traceback
            traceback.print_exc()
            return False

    def _map_topics(self, type_map: Dict[str, str]):
        """将bag中的可用话题映射到我们需要处理的话题类型"""
        print("\n可用话题列表:")
        for topic, msg_type in type_map.items():
            print(f"  {topic} -> {msg_type}")

        print("\n开始映射话题...")

        # 首先收集所有可用的话题
        available_topics = {
            'hand_color': None,
            'hand_depth': None,
            'head_color': None,
            'head_depth': None,
            'joint_states': None,
            'arm_action': None,
            'gripper_action': None
        }

        # 遍历所有话题并收集
        for topic, msg_type in type_map.items():
            topic_lower = topic.lower()

            # 收集相机1话题
            if '/hand' in topic and 'compressed' in topic_lower:
                if 'color' in topic_lower:
                    available_topics['hand_color'] = topic
                    print(f"找到相机1彩色图像话题: {topic}")
                elif 'depth' in topic_lower:
                    available_topics['hand_depth'] = topic
                    print(f"找到相机1深度图像话题: {topic}")

            # 收集相机2话题
            elif '/head' in topic and 'compressed' in topic_lower:
                if 'color' in topic_lower:
                    available_topics['head_color'] = topic
                    print(f"找到相机2彩色图像话题: {topic}")
                elif 'depth' in topic_lower:
                    available_topics['head_depth'] = topic
                    print(f"找到相机2深度图像话题: {topic}")

            # 收集机械臂关节状态话题
            elif topic == '/joint_states':  # 精确匹配
                available_topics['joint_states'] = topic
                print(f"找到关节状态话题: {topic}")

            # 收集机械臂控制命令话题 (来自gello)
            elif topic == '/gello/joint_states':  # 精确匹配
                available_topics['arm_action'] = topic
                print(f"找到机械臂控制话题: {topic}")

            # 收集夹爪控制话题
            elif topic == '/gripper_client/target_gripper_width_percent':  # 精确匹配
                available_topics['gripper_action'] = topic
                print(f"找到夹爪控制话题: {topic}")

        # 进行最终映射，优先选择彩色图像
        self.found_topics = {
            'hand': available_topics['hand_color'] or available_topics['hand_depth'],
            'head': available_topics['head_color'] or available_topics['head_depth'],
            'joint_states': available_topics['joint_states'],
            'arm_action': available_topics['arm_action'],
            'gripper_action': available_topics['gripper_action']
        }

        print("\n话题映射结果:")
        for key, value in self.found_topics.items():
            if value:
                print(f"  {key}: {value} (目标帧率: {self.topic_frame_rates.get(value, 30)}fps)")
            else:
                print(f"  {key}: None")

        # 检查必要的话题是否都找到了
        missing_critical = []
        for key in ['joint_states', 'arm_action']:
            if self.found_topics[key] is None:
                missing_critical.append(key)

        if missing_critical:
            print(f"警告: 以下关键话题未找到: {missing_critical}")
            print("将尝试继续处理，但这些数据将缺失...")

        # 检查相机话题
        if self.found_topics['hand'] is None:
            print("警告: 未找到相机1话题！")
        if self.found_topics['head'] is None:
            print("警告: 未找到相机2话题！")

    def _extract_data(self, reader: SequentialReader, type_map: Dict[str, str]):
        """从ROS2 bag中提取所有数据"""
        try:
            # 初始化消息类型
            msg_types = {}
            for topic, msg_type in type_map.items():
                try:
                    msg_types[topic] = get_message(msg_type)
                    print(f"成功加载消息类型: {topic} -> {msg_type}")
                except Exception as e:
                    print(f"警告: 无法加载消息类型 {topic}: {str(e)}")

            # 初始化时间戳控制
            last_timestamps = {}
            message_count = 0

            print("\n开始读取消息...")
            while reader.has_next():
                try:
                    topic_name, data, timestamp = reader.read_next()
                    message_count += 1

                    if message_count % 1000 == 0:  # 改为每1000条消息打印一次
                        print(f"已处理 {message_count} 条消息")

                    # 获取目标帧率
                    target_fps = self.topic_frame_rates.get(topic_name, 30)
                    time_step = 1.0 / target_fps

                    # 控制采样频率
                    if topic_name in last_timestamps:
                        if timestamp - last_timestamps[topic_name] < time_step * 1e9:  # 转换为纳秒
                            continue

                    last_timestamps[topic_name] = timestamp

                    # 检查消息类型是否存在
                    if topic_name not in msg_types:
                        print(f"警告: 未知的消息类型 {topic_name}")
                        continue

                    # 反序列化消息
                    try:
                        msg = deserialize_message(data, msg_types[topic_name])
                    except Exception as e:
                        print(f"警告: 反序列化消息失败 {topic_name}: {str(e)}")
                        continue

                    # 根据话题类型处理消息
                    try:
                        if topic_name == self.found_topics['hand'] or topic_name == self.found_topics['head']:
                            self._process_camera_image(msg, topic_name, timestamp)
                        elif topic_name == self.found_topics['joint_states']:
                            self._process_joint_states(msg, timestamp)
                        elif topic_name == self.found_topics['arm_action']:
                            self._process_arm_action(msg, timestamp)
                        elif topic_name == self.found_topics['gripper_action']:
                            self._process_gripper_action(msg, timestamp)
                    except Exception as e:
                        print(f"警告: 处理消息失败 {topic_name}: {str(e)}")
                        import traceback
                        traceback.print_exc()

                except Exception as e:
                    print(f"警告: 读取消息时出错: {str(e)}")
                    import traceback
                    traceback.print_exc()

            print(f"\n消息处理完成，共处理 {message_count} 条消息")

        except Exception as e:
            print(f"提取数据时出错: {str(e)}")
            import traceback
            traceback.print_exc()

    def _process_camera_image(self, msg: CompressedImage, topic_name: str, timestamp: int):
        """处理相机图像消息"""
        try:
            # 确定相机ID
            camera_id = 'hand' if '/hand' in topic_name else 'head'

            # 检查图像数据
            if not msg.data:
                print(f"警告: 时间戳 {timestamp} 的 {camera_id} 图像数据为空")
                return

            # 检查数据格式
            if 'jpeg' not in msg.format.lower() and 'png' not in msg.format.lower():
                print(f"警告: 不支持的图像格式: {msg.format}")
                return

            # 将图像数据转换为numpy数组
            try:
                np_arr = np.frombuffer(msg.data, np.uint8)
            except Exception as e:
                print(f"警告: 转换为numpy数组失败: {str(e)}")
                return

            # 检查numpy数组
            if np_arr.size == 0:
                print(f"警告: 时间戳 {timestamp} 的 {camera_id} numpy数组为空")
                return

            # 尝试解码图像
            try:
                cv_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
                if cv_img is None:
                    print(f"警告: 时间戳 {timestamp} 的 {camera_id} 图像解码失败")
                    return
            except Exception as e:
                print(f"警告: 解码图像失败: {str(e)}")
                return

            # 检查图像尺寸
            if cv_img.size == 0:
                print(f"警告: 时间戳 {timestamp} 的 {camera_id} 图像尺寸为0")
                return

            # 保存图像
            image_filename = f"{timestamp}.jpg"
            image_path = os.path.join(self.images_dir, camera_id, image_filename)

            # 尝试保存图像
            try:
                success = cv2.imwrite(image_path, cv_img)
                if not success:
                    print(f"警告: 保存图像失败: {image_path}")
                    return
            except Exception as e:
                print(f"警告: 保存图像时出错: {str(e)}")
                return

            # 记录时间戳
            timestamp_sec = timestamp / 1e9
            self.data_cache[f'{camera_id}_timestamps'].append((timestamp_sec, timestamp, image_path))

        except Exception as e:
            print(f"处理相机图像时出错: {str(e)}")
            import traceback
            traceback.print_exc()

    def _process_joint_states(self, msg: JointState, timestamp: int):
        """处理关节状态消息 - 来自/joint_states"""
        try:
            timestamp_sec = timestamp / 1e9

            # 提取机械臂关节位置（前7个）
            arm_positions = safe_convert_to_float_list(msg.position[:7], 7)

            # 存储机械臂数据
            self.data_cache['arm_states_data'][timestamp_sec] = [timestamp_sec] + arm_positions

            # 注意：/joint_states可能不包含夹爪数据
            # 如果包含夹爪数据（第8个关节），则提取
            if len(msg.position) > 7:
                gripper_position = float(msg.position[7])
                self.data_cache['gripper_states_data'][timestamp_sec] = [timestamp_sec, gripper_position]
        except Exception as e:
            print(f"处理关节状态时出错: {str(e)}")

    def _process_arm_action(self, msg: JointState, timestamp: int):
        """处理机械臂控制命令消息 - 来自/gello/joint_states"""
        try:
            timestamp_sec = timestamp / 1e9

            # 从JointState消息中提取前7个关节的位置作为控制命令
            if msg.position and len(msg.position) >= 7:
                positions = safe_convert_to_float_list(msg.position[:7], 7)
                self.data_cache['arm_actions_data'][timestamp_sec] = [timestamp_sec] + positions
            else:
                print(f"警告: 时间戳 {timestamp} 的gello关节数据不足7个")
        except Exception as e:
            print(f"处理机械臂控制命令时出错: {str(e)}")

    def _process_gripper_action(self, msg: Float32, timestamp: int):
        """处理夹爪控制命令消息 - 来自/gripper_client/target_gripper_width_percent"""
        try:
            timestamp_sec = timestamp / 1e9

            # Float32消息包含夹爪宽度百分比 (0.0-1.0)
            # 直接使用原始百分比值，不进行转换
            gripper_width_percent = msg.data

            # 确保值在0.0到1.0之间
            gripper_width_percent = max(0.0, min(1.0, gripper_width_percent))

            # 直接保存百分比值
            self.data_cache['gripper_actions_data'][timestamp_sec] = [timestamp_sec, gripper_width_percent]
        except Exception as e:
            print(f"处理夹爪控制命令时出错: {str(e)}")

    def _save_data_to_csv(self):
        """将数据保存到CSV文件"""
        print("\n保存数据到CSV文件...")

        # 定义CSV文件名和表头
        csv_files = {
            'arm_states_data': ('arm_states.csv', ['timestamp', 'arm_pos_1', 'arm_pos_2', 'arm_pos_3', 'arm_pos_4', 'arm_pos_5', 'arm_pos_6', 'arm_pos_7']),
            'arm_actions_data': ('arm_actions.csv', ['timestamp', 'arm_exp_1', 'arm_exp_2', 'arm_exp_3', 'arm_exp_4', 'arm_exp_5', 'arm_exp_6', 'arm_exp_7']),
            'gripper_states_data': ('gripper_states.csv', ['timestamp', 'gripper_pos']),
            'gripper_actions_data': ('gripper_actions.csv', ['timestamp', 'gripper_exp']),
        }

        # 保存每类数据到对应的CSV文件
        for data_key, (filename, header) in csv_files.items():
            filepath = os.path.join(self.csv_dir, filename)

            with open(filepath, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(header)  # 写入表头

                # 将数据按时间戳排序并写入
                sorted_data = sorted(self.data_cache[data_key].items(), key=lambda x: x[0])
                for _, row in sorted_data:
                    writer.writerow(row)

        # 保存图像时间戳信息
        image_csv = os.path.join(self.csv_dir, 'image_timestamps.csv')
        with open(image_csv, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['timestamp_sec', 'timestamp_ns', 'image_path'])
            sorted_images = sorted(self.data_cache['hand_timestamps'] + self.data_cache['head_timestamps'], key=lambda x: x[0])
            for row in sorted_images:
                writer.writerow(row)

    def _print_extraction_stats(self):
        """打印数据提取统计信息"""
        print("\n数据提取完成! 统计信息:")
        print(f"相机图像数量(30fps): {len(self.data_cache['hand_timestamps']) + len(self.data_cache['head_timestamps'])}")

        data_counts = {
            '机械臂状态(30fps)': len(self.data_cache['arm_states_data']),
            '机械臂控制(30fps)': len(self.data_cache['arm_actions_data']),
            '夹爪状态(30fps)': len(self.data_cache['gripper_states_data']),
            '夹爪控制(30fps)': len(self.data_cache['gripper_actions_data'])
        }

        for name, count in data_counts.items():
            print(f"{name}数据数量: {count}")

# =========================================================
# 数据同步与转换类
# =========================================================

class FR3DataSynchronizer:
    def __init__(self, data_dir: str, sync_dir: str, output_dir: str, bag_name: str, camera_topics: dict = None, hand_timestamps: list = None, head_timestamps: list = None):
        """
        初始化数据同步处理器

        参数:
            data_dir: 包含提取数据的目录
            sync_dir: 同步数据的输出目录
            output_dir: 最终输出目录
            bag_name: bag文件名
            camera_topics: 相机话题信息字典
            hand_timestamps: 相机1的图像时间戳列表，格式为 [(timestamp_sec, timestamp_ns, image_path), ...]
            head_timestamps: 相机2的图像时间戳列表，格式为 [(timestamp_sec, timestamp_ns, image_path), ...]
        """
        self.data_dir = data_dir
        self.sync_dir = sync_dir
        self.final_output_dir = output_dir
        self.bag_name = bag_name
        self.camera_topics = camera_topics or {}

        # 直接存储时间戳信息
        self.hand_timestamps = hand_timestamps or []
        self.head_timestamps = head_timestamps or []

        # 确保相机目录存在
        ensure_dir(os.path.join(self.sync_dir, 'camera'))
        ensure_dir(os.path.join(self.sync_dir, 'camera_30fps'))

    def synchronize(self) -> bool:
        """同步所有数据，对齐时间戳，处理不同帧率"""
        try:
            print(f"\n步骤1: 同步数据源 {self.data_dir}")

            # 读取CSV数据
            csv_files = {
                'arm_state': os.path.join(self.data_dir, 'arm_states.csv'),
                'arm_action': os.path.join(self.data_dir, 'arm_actions.csv'),
                'gripper_state': os.path.join(self.data_dir, 'gripper_states.csv'),
                'gripper_action': os.path.join(self.data_dir, 'gripper_actions.csv'),
            }

            dataframes = {}
            for name, filepath in csv_files.items():
                if os.path.exists(filepath) and os.path.getsize(filepath) > 0:
                    try:
                        df = pd.read_csv(filepath)
                        if 'timestamp' not in df.columns:
                            print(f"警告: {filepath} 没有timestamp列，跳过")
                            continue

                        # 确保timestamp列是数值型
                        df['timestamp'] = pd.to_numeric(df['timestamp'], errors='coerce')
                        df = df.dropna(subset=['timestamp'])

                        # 确保所有数据列都是数值型
                        for col in df.columns:
                            if col not in ['timestamp'] and not col.startswith('Unnamed'):
                                df[col] = pd.to_numeric(df[col], errors='coerce')

                        # 删除含有NaN的行
                        df_orig_len = len(df)
                        df = df.dropna()
                        if len(df) < df_orig_len:
                            print(f"警告: 从 {filepath} 中删除了 {df_orig_len - len(df)} 行含有NaN的数据")

                        # 排序并去重
                        df = df.sort_values('timestamp')
                        df = df.drop_duplicates(subset=['timestamp'], keep='last')

                        dataframes[name] = df
                        print(f"读取 {name} 数据: {len(df)} 行")
                    except Exception as e:
                        print(f"读取 {filepath} 时出错: {str(e)}")
                else:
                    print(f"警告: 找不到 {filepath} 或文件为空")

            # 检查必要的数据帧是否存在
            essential_frames = ['arm_state', 'arm_action']
            missing_essential = [name for name in essential_frames if name not in dataframes or dataframes[name].empty]

            if missing_essential:
                print(f"错误: 缺少必要的数据: {missing_essential}")
                return False

            # 获取图像数据
            camera_files = []

            # 添加相机1的图像
            if hasattr(self, 'hand_timestamps') and self.hand_timestamps:
                for timestamp_sec, timestamp_ns, path in self.hand_timestamps:
                    camera_files.append((path, 'hand'))

            # 添加相机2的图像
            if hasattr(self, 'head_timestamps') and self.head_timestamps:
                for timestamp_sec, timestamp_ns, path in self.head_timestamps:
                    camera_files.append((path, 'head'))

            if not camera_files:
                print("警告: 没有找到任何相机图像，将只同步机器人数据")
                # 只同步机器人数据
                return self._sync_robot_data(dataframes)

            camera_files.sort(key=lambda x: x[1])  # 按相机ID排序
            print(f"找到 {len(camera_files)} 张相机图像")

            # 处理30fps的数据同步
            # 找出共同的时间范围
            if 'arm_state' in dataframes and not dataframes['arm_state'].empty and camera_files:
                # 获取机器人时间戳
                robot_timestamps = sorted(dataframes['arm_state']['timestamp'].values)
                robot_start_time = robot_timestamps[0]
                robot_end_time = robot_timestamps[-1]

                # 获取相机时间戳
                camera_timestamps = [float(path.split('/')[-1].replace('.jpg', '')) / 1e9 for path, _ in camera_files]
                camera_start_time = min(camera_timestamps)
                camera_end_time = max(camera_timestamps)

                # 使用共同的开始和结束时间
                common_start_time = max(robot_start_time, camera_start_time)
                common_end_time = min(robot_end_time, camera_end_time)
                common_duration = common_end_time - common_start_time

                # 计算共同的参考时间点
                target_fps = 30
                common_num_frames = int(common_duration * target_fps) + 1

                # 使用相同的参考时间点对两种数据进行同步
                common_ref_times = np.linspace(common_start_time, common_end_time, common_num_frames)

                # 将共同参考时间应用于机器人和相机
                robot_ref_times = common_ref_times
                camera_ref_times = common_ref_times

                print(f"创建了 {len(common_ref_times)} 个共同参考时间点 (30fps)")
                print(f"共同时间范围: {common_start_time:.4f}s - {common_end_time:.4f}s, 持续: {common_duration:.4f}s")
            else:
                # 如果没有完整数据，使用原来的逻辑
                # 首先处理30fps的数据
                robot_ref_times = []
                if 'arm_state' in dataframes and not dataframes['arm_state'].empty:
                    # 限制帧数以避免处理太多数据
                    robot_timestamps = sorted(dataframes['arm_state']['timestamp'].values)

                    # 获取开始和结束时间
                    start_time = robot_timestamps[0]
                    end_time = robot_timestamps[-1]
                    duration = end_time - start_time

                    # 计算30fps的采样点
                    target_fps = 30
                    num_frames = int(duration * target_fps) + 1

                    # 创建均匀采样的时间戳
                    robot_ref_times = np.linspace(start_time, end_time, num_frames)
                    print(f"创建了 {len(robot_ref_times)} 个机器人数据参考时间点 (30fps)")

                # 然后处理30fps的相机数据
                camera_ref_times = []
                if camera_files:
                    # 获取相机时间戳的开始和结束时间
                    camera_timestamps = [float(path.split('/')[-1].replace('.jpg', '')) / 1e9 for path, _ in camera_files]
                    start_time = min(camera_timestamps)
                    end_time = max(camera_timestamps)
                    duration = end_time - start_time

                    # 计算30fps的采样点
                    target_fps = 30
                    num_frames = int(duration * target_fps) + 1

                    # 创建均匀采样的时间戳
                    camera_ref_times = np.linspace(start_time, end_time, num_frames)
                    print(f"创建了 {len(camera_ref_times)} 个相机数据参考时间点 (30fps)")

            # 同步30fps的相机图像
            print("\n同步30fps相机图像...")
            camera_30fps_dir = os.path.join(self.sync_dir, 'camera_30fps')
            ensure_dir(camera_30fps_dir)

            if self.hand_timestamps or self.head_timestamps:
                # 创建相机时间戳到图像的映射
                hand_timestamp_map = {}
                head_timestamp_map = {}

                # 添加相机1的时间戳映射
                for timestamp_sec, timestamp_ns, path in self.hand_timestamps:
                    hand_timestamp_map[timestamp_sec] = path

                # 添加相机2的时间戳映射
                for timestamp_sec, timestamp_ns, path in self.head_timestamps:
                    head_timestamp_map[timestamp_sec] = path

                # 为每个参考时间点找到最近的图像并直接复制到最终位置
                bag_output_dir = os.path.join(self.final_output_dir, self.bag_name)
                camera_dir = os.path.join(bag_output_dir, 'camera')
                ensure_dir(camera_dir)

                print(f"处理 {len(camera_ref_times)} 个相机参考时间点...")
                for i, ref_time in enumerate(tqdm(camera_ref_times)):
                    frame_dir = os.path.join(camera_dir, str(i))
                    ensure_dir(frame_dir)

                    # 处理相机1的图像
                    if hand_timestamp_map:
                        closest_time1 = min(hand_timestamp_map.keys(), key=lambda x: abs(x - ref_time))
                        source_path1 = hand_timestamp_map[closest_time1]
                        target_path1 = os.path.join(frame_dir, 'hand_color.jpg')
                        shutil.copy2(source_path1, target_path1)

                    # 处理相机2的图像
                    if head_timestamp_map:
                        closest_time2 = min(head_timestamp_map.keys(), key=lambda x: abs(x - ref_time))
                        source_path2 = head_timestamp_map[closest_time2]
                        target_path2 = os.path.join(frame_dir, 'head_color.jpg')
                        shutil.copy2(source_path2, target_path2)

            # 创建同步数据结构
            print("\n同步30fps机器人数据...")
            synced_data = {
                'timestamp': [],
                'frame_indices': [],
                'arm_state': [],
                'arm_action': [],
                'gripper_state': [],
                'gripper_action': [],
                'camera_indices': []  # 添加对应的30fps相机索引
            }

            # 定义查找最近数据点的函数
            def find_nearest_data(df, timestamp, columns):
                """查找最接近给定时间戳的数据行"""
                if df.empty:
                    return [0.0] * len(columns)

                # 找到最接近的索引
                closest_idx = (df['timestamp'] - timestamp).abs().argmin()
                return df.iloc[closest_idx][columns].tolist()

            # 同步30fps的机器人数据和30fps的相机索引
            for i, ref_time in enumerate(tqdm(robot_ref_times)):
                synced_data['timestamp'].append(ref_time)
                synced_data['frame_indices'].append(i)

                # 为每类数据找到最近的点
                # 机械臂状态
                if 'arm_state' in dataframes and not dataframes['arm_state'].empty:
                    columns = [col for col in dataframes['arm_state'].columns if col != 'timestamp' and not col.startswith('Unnamed')]
                    values = find_nearest_data(dataframes['arm_state'], ref_time, columns)
                    synced_data['arm_state'].append(values)
                else:
                    synced_data['arm_state'].append([0.0] * 7)  # 7个关节

                # 机械臂控制命令
                if 'arm_action' in dataframes and not dataframes['arm_action'].empty:
                    columns = [col for col in dataframes['arm_action'].columns if col != 'timestamp' and not col.startswith('Unnamed')]
                    values = find_nearest_data(dataframes['arm_action'], ref_time, columns)
                    synced_data['arm_action'].append(values)
                else:
                    synced_data['arm_action'].append([0.0] * 7)  # 7个关节

                # 夹爪状态
                if 'gripper_state' in dataframes and not dataframes['gripper_state'].empty:
                    columns = [col for col in dataframes['gripper_state'].columns if col != 'timestamp' and not col.startswith('Unnamed')]
                    values = find_nearest_data(dataframes['gripper_state'], ref_time, columns)
                    synced_data['gripper_state'].append(values)
                else:
                    synced_data['gripper_state'].append([0.0])  # 1个夹爪值

                # 夹爪控制命令
                if 'gripper_action' in dataframes and not dataframes['gripper_action'].empty:
                    columns = [col for col in dataframes['gripper_action'].columns if col != 'timestamp' and not col.startswith('Unnamed')]
                    values = find_nearest_data(dataframes['gripper_action'], ref_time, columns)
                    synced_data['gripper_action'].append(values)
                else:
                    synced_data['gripper_action'].append([0.0])  # 1个夹爪值

                # 对相机索引使用1:1映射，而不是2:1
                if len(camera_ref_times) > 0:
                    # 找到最接近的相机帧
                    camera_idx = min(range(len(camera_ref_times)),
                                    key=lambda j: abs(camera_ref_times[j] - ref_time))

                    # 添加相机索引（单个索引而不是两个）
                    synced_data['camera_indices'].append(camera_idx)

            # 保存同步数据
            print("\n保存同步数据...")
            pickle_path = os.path.join(self.sync_dir, 'synced_data.pickle')
            with open(pickle_path, 'wb') as f:
                pickle.dump(synced_data, f)

            print(f"同步完成，处理了 {len(robot_ref_times)} 个30fps时间点")
            print(f"处理了 {len(camera_ref_times)} 个30fps相机帧")
            return True

        except Exception as e:
            print(f"同步数据时出错: {str(e)}")
            import traceback
            traceback.print_exc()
            return False

    def _sync_robot_data(self, dataframes):
        """同步机器人数据（当没有相机数据时使用）"""
        try:
            print("\n同步机器人数据...")

            # 创建同步数据结构
            synced_data = {
                'timestamp': [],
                'frame_indices': [],
                'arm_state': [],
                'arm_action': [],
                'gripper_state': [],
                'gripper_action': [],
            }

            # 定义查找最近数据点的函数
            def find_nearest_data(df, timestamp, columns):
                """查找最接近给定时间戳的数据行"""
                if df.empty:
                    return [0.0] * len(columns)

                # 找到最接近的索引
                closest_idx = (df['timestamp'] - timestamp).abs().argmin()
                return df.iloc[closest_idx][columns].tolist()

            # 获取机器人时间戳
            robot_timestamps = sorted(dataframes['arm_state']['timestamp'].values)
            robot_start_time = robot_timestamps[0]
            robot_end_time = robot_timestamps[-1]
            duration = robot_end_time - robot_start_time

            # 计算30fps的采样点
            target_fps = 30
            num_frames = int(duration * target_fps) + 1

            # 创建均匀采样的时间戳
            robot_ref_times = np.linspace(robot_start_time, robot_end_time, num_frames)
            print(f"创建了 {len(robot_ref_times)} 个机器人数据参考时间点 (30fps)")

            # 同步30fps的机器人数据
            for i, ref_time in enumerate(tqdm(robot_ref_times)):
                synced_data['timestamp'].append(ref_time)
                synced_data['frame_indices'].append(i)

                # 为每类数据找到最近的点
                # 机械臂状态
                if 'arm_state' in dataframes and not dataframes['arm_state'].empty:
                    columns = [col for col in dataframes['arm_state'].columns if col != 'timestamp' and not col.startswith('Unnamed')]
                    values = find_nearest_data(dataframes['arm_state'], ref_time, columns)
                    synced_data['arm_state'].append(values)
                else:
                    synced_data['arm_state'].append([0.0] * 7)  # 7个关节

                # 机械臂控制命令
                if 'arm_action' in dataframes and not dataframes['arm_action'].empty:
                    columns = [col for col in dataframes['arm_action'].columns if col != 'timestamp' and not col.startswith('Unnamed')]
                    values = find_nearest_data(dataframes['arm_action'], ref_time, columns)
                    synced_data['arm_action'].append(values)
                else:
                    synced_data['arm_action'].append([0.0] * 7)  # 7个关节

                # 夹爪状态
                if 'gripper_state' in dataframes and not dataframes['gripper_state'].empty:
                    columns = [col for col in dataframes['gripper_state'].columns if col != 'timestamp' and not col.startswith('Unnamed')]
                    values = find_nearest_data(dataframes['gripper_state'], ref_time, columns)
                    synced_data['gripper_state'].append(values)
                else:
                    synced_data['gripper_state'].append([0.0])  # 1个夹爪值

                # 夹爪控制命令
                if 'gripper_action' in dataframes and not dataframes['gripper_action'].empty:
                    columns = [col for col in dataframes['gripper_action'].columns if col != 'timestamp' and not col.startswith('Unnamed')]
                    values = find_nearest_data(dataframes['gripper_action'], ref_time, columns)
                    synced_data['gripper_action'].append(values)
                else:
                    synced_data['gripper_action'].append([0.0])  # 1个夹爪值

            # 保存同步数据
            print("\n保存同步数据...")
            pickle_path = os.path.join(self.sync_dir, 'synced_data.pickle')
            with open(pickle_path, 'wb') as f:
                pickle.dump(synced_data, f)

            print(f"同步完成，处理了 {len(robot_ref_times)} 个30fps时间点")
            return True

        except Exception as e:
            print(f"同步机器人数据时出错: {str(e)}")
            import traceback
            traceback.print_exc()
            return False

    def convert_to_h5(self) -> bool:
        """将同步数据转换为H5格式"""
        try:
            print(f"\n步骤2: 转换数据为H5格式")

            # 加载同步数据
            synced_data_path = os.path.join(self.sync_dir, 'synced_data.pickle')
            if not os.path.exists(synced_data_path):
                print(f"错误: 无法找到同步数据文件 {synced_data_path}")
                return False

            with open(synced_data_path, 'rb') as f:
                synced_data = pickle.load(f)

            # 创建输出目录
            h5_dir = os.path.join(self.sync_dir, 'h5')
            ensure_dir(h5_dir)

            # 创建H5文件
            h5_path = os.path.join(h5_dir, 'fr3_data.h5')
            with h5py.File(h5_path, 'w') as f:
                # 创建数据组
                grp = f.create_group('fr3_robot')

                # 保存时间戳
                timestamps = np.array(synced_data['timestamp'])
                grp.create_dataset('timestamp', data=timestamps)

                # 保存帧索引
                frame_indices = np.array(synced_data['frame_indices'])
                grp.create_dataset('frame_indices', data=frame_indices)

                # 保存机械臂状态
                arm_states = np.array(synced_data['arm_state'])
                grp.create_dataset('arm_state', data=arm_states)

                # 保存机械臂控制命令
                arm_actions = np.array(synced_data['arm_action'])
                grp.create_dataset('arm_action', data=arm_actions)

                # 保存夹爪状态
                gripper_states = np.array(synced_data['gripper_state'])
                grp.create_dataset('gripper_state', data=gripper_states)

                # 保存夹爪控制命令
                gripper_actions = np.array(synced_data['gripper_action'])
                grp.create_dataset('gripper_action', data=gripper_actions)

                # 保存相机索引
                if 'camera_indices' in synced_data and synced_data['camera_indices']:
                    camera_indices = np.array(synced_data['camera_indices'])
                    grp.create_dataset('camera_indices', data=camera_indices)

            print(f"成功保存H5数据到 {h5_path}")

            return True

        except Exception as e:
            print(f"转换数据为H5格式时出错: {str(e)}")
            import traceback
            traceback.print_exc()
            return False

    def reorganize(self) -> bool:
        """重组数据为最终输出格式"""
        try:
            print(f"\n步骤3: 重组数据为最终输出格式")

            # 检查H5数据文件
            h5_path = os.path.join(self.sync_dir, 'h5', 'fr3_data.h5')
            if not os.path.exists(h5_path):
                print(f"错误: 无法找到H5数据文件 {h5_path}")
                return False

            # 创建输出目录结构 - 明确使用bag_name
            bag_output_dir = os.path.join(self.final_output_dir, self.bag_name)
            camera_dir = os.path.join(bag_output_dir, 'camera')
            record_dir = os.path.join(bag_output_dir, 'record')

            # 确保目录存在
            ensure_dir(camera_dir)
            ensure_dir(record_dir)

            # 从H5文件读取数据
            with h5py.File(h5_path, 'r') as f:
                grp = f['fr3_robot']

                # 读取数据
                timestamps = grp['timestamp'][:]
                arm_states = grp['arm_state'][:]
                arm_actions = grp['arm_action'][:]

                # 读取夹爪数据（如果存在）
                gripper_states = grp['gripper_state'][:] if 'gripper_state' in grp else None
                gripper_actions = grp['gripper_action'][:] if 'gripper_action' in grp else None

                # 读取相机索引（如果存在）
                camera_indices = grp['camera_indices'][:] if 'camera_indices' in grp else None

            # 创建对齐的关节数据H5文件
            aligned_joints_path = os.path.join(record_dir, 'aligned_joints.h5')
            with h5py.File(aligned_joints_path, 'w') as f:
                # 创建时间戳数据集
                f.create_dataset('timestamps', data=timestamps)

                # 创建关节组
                joints_grp = f.create_group('joints')

                # 保存机械臂状态
                for i in range(arm_states.shape[1]):
                    joints_grp.create_dataset(f'arm_joint{i+1}_pos', data=arm_states[:, i])

                # 保存机械臂控制命令
                for i in range(arm_actions.shape[1]):
                    joints_grp.create_dataset(f'arm_joint{i+1}_cmd', data=arm_actions[:, i])

                # 保存夹爪状态和命令
                if gripper_states is not None and gripper_states.size > 0:
                    joints_grp.create_dataset('gripper_pos', data=gripper_states[:, 0])

                if gripper_actions is not None and gripper_actions.size > 0:
                    joints_grp.create_dataset('gripper_cmd', data=gripper_actions[:, 0])

                # 添加元数据
                f.attrs['num_frames'] = len(timestamps)
                f.attrs['fps'] = 30
                f.attrs['description'] = 'FR3 Robot aligned joint data at 30fps'

            print(f"数据重组完成! 最终输出目录: {self.final_output_dir}")
            return True

        except Exception as e:
            print(f"重组数据时出错: {str(e)}")
            import traceback
            traceback.print_exc()
            return False

# =========================================================
# 主处理函数
# =========================================================

def process_ros2_bag(bag_path: str, output_dir: str, bag_name: str) -> bool:
    """
    处理ROS2 bag文件夹并输出到指定目录

    参数:
        bag_path: ROS2 bag文件夹路径
        output_dir: 输出目录
        bag_name: bag文件名
    """
    try:
        # 检查输入参数
        if not os.path.exists(bag_path):
            print(f"错误: ROS2 bag文件夹不存在: {bag_path}")
            return False

        # 确保输出目录存在
        ensure_dir(output_dir)

        # 步骤1: 处理ROS2 bag数据
        print(f"开始处理 ROS2 bag: {bag_path}")
        processor = FR3Rosbag2Processor(bag_path, output_dir, bag_name)
        if not processor.process_bag():
            print("处理ROS2 bag失败，退出")
            return False

        # 步骤2: 同步数据
        print("\n开始同步数据...")
        synchronizer = FR3DataSynchronizer(
            processor.csv_dir,
            processor.sync_dir,
            processor.final_output_dir,
            bag_name,  # 传递bag_name参数
            processor.found_topics,  # 传递相机话题信息
            processor.data_cache['hand_timestamps'], # 传递相机1图像时间戳列表
            processor.data_cache['head_timestamps']  # 传递相机2图像时间戳列表
        )
        if not synchronizer.synchronize():
            print("同步数据失败，退出")
            return False

        # 步骤3: 转换为H5格式
        print("\n开始转换为H5格式...")
        if not synchronizer.convert_to_h5():
            print("转换为H5格式失败，退出")
            return False

        # 步骤4: 重组为最终格式
        print("\n开始重组为最终格式...")
        if not synchronizer.reorganize():
            print("重组为最终格式失败，退出")
            return False

        # 修改这里的打印输出
        bag_output_dir = os.path.join(processor.final_output_dir, bag_name)
        print("\n处理完成! 输出目录:")
        print(f"  相机数据: {os.path.join(bag_output_dir, 'camera')}")
        print(f"  关节数据: {os.path.join(bag_output_dir, 'record')}")

        # 删除临时目录
        temp_extraction_dir = processor.temp_dir
        if os.path.exists(temp_extraction_dir):
            try:
                shutil.rmtree(temp_extraction_dir)
                print(f"已删除临时目录: {temp_extraction_dir}")
            except Exception as e:
                print(f"删除临时目录时出错: {str(e)}，但处理已完成")

        return True

    except Exception as e:
        print(f"处理ROS2 bag时出错: {str(e)}")
        import traceback
        traceback.print_exc()
        return False

def main():
    """主函数，处理命令行参数并执行主流程"""
    # 解析命令行参数
    parser = argparse.ArgumentParser(description='FR3 ROS2 Bag 转 H5 数据处理工具')
    parser.add_argument('--bag_path', type=str, required=True,help='ROS2 bag文件夹路径')
    parser.add_argument('--output_dir', type=str, default='./franka_outputs', help='输出目录')

    args = parser.parse_args()

    # 检查输入路径是否是ROS2 bag文件夹
    if os.path.isdir(args.bag_path):
        # 使用os.path.basename获取目录名，确保跨平台兼容性
        bag_name = os.path.basename(os.path.normpath(args.bag_path))
        print(f"bag_name: {bag_name}")
        metadata_file = os.path.join(args.bag_path, 'metadata.yaml')
        db_files = glob.glob(os.path.join(args.bag_path, '*.db3'))

        if os.path.exists(metadata_file) and db_files:
            print(f"检测到有效的ROS2 bag文件夹: {args.bag_path}")
            # 使用新的process_ros2_bag函数
            if process_ros2_bag(args.bag_path, args.output_dir, bag_name):
                return 0
            else:
                return 1
        else:
            print(f"错误: 提供的文件夹不是有效的ROS2 bag文件夹: {args.bag_path}")
            print("有效的ROS2 bag文件夹应包含metadata.yaml和.db3文件")
            return 1
    else:
        print(f"错误: 输入路径不是目录: {args.bag_path}")
        print("请提供ROS2 bag文件夹路径")
        return 1

if __name__ == '__main__':
    sys.exit(main())
