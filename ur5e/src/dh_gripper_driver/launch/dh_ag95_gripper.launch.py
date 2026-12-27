#!/usr/bin/env python3
import yaml
import os
from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

def load_yaml(file_path):
    if not os.path.exists(file_path):
        raise FileNotFoundError(f"File not found: {file_path}")
    with open(file_path, "r") as file:
        return yaml.safe_load(file)

def generate_driver_nodes(context):
    config_file_name = LaunchConfiguration("config_file").perform(context)
    pkg_share = FindPackageShare("dh_gripper_driver").perform(context)
    config_file = os.path.join(pkg_share, "config", config_file_name)
    configs = load_yaml(config_file)
    nodes = []
    for item_name, cfg in configs.items():
        # namespace 优先使用 config 中的 namespace 字段，否则使用 key (left/right)
        namespace = cfg.get("namespace", item_name)
        # 构造参数字典（直接传入 cfg）
        params = {
            "device_port": cfg.get("device_port"),
            "baudrate": cfg.get("baudrate"),
            "gripper_id": cfg.get("gripper_id"),
            "max_position": cfg.get("max_position"),
            "max_force": cfg.get("max_force"),
        }
        nodes.append(
            Node(
                package="dh_gripper_driver",
                executable="dh_ag95_driver",
                name="dh_ag95_gripper_driver",
                namespace=namespace,
                output="screen",
                parameters=[params],
            )
        )
    return nodes

def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="config.yaml",
                description="gripper configuration filename in package config/",
            ),
            OpaqueFunction(function=generate_driver_nodes),
        ]
    )
