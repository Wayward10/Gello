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


def generate_robot_nodes(context):
    config_file_name = LaunchConfiguration("config_file").perform(context)
    package_config_dir = FindPackageShare("websocket_client").perform(context)
    config_file = os.path.join(package_config_dir, "config", config_file_name)
    configs = load_yaml(config_file)
    nodes = []
    for item_name, config in configs.items():
        nodes.append(
            Node(
                package="websocket_client",
                executable="websocket_client_node",
                name="websocket_client_node",
                output="screen",
                parameters=[
                    {"url": config["url"]},
                    {"publish_rate": config["publish_rate"]},
                    {"mode": config["mode"]},
                    {"use_hardware_camera": config.get("use_hardware_camera", False)},
                    {"connection_timeout": config["connection_timeout"]},
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="config.yaml",
                description="Name of the WebSocket configuration file to load",
            ),
            OpaqueFunction(function=generate_robot_nodes),
        ]
    )
