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
    package_config_dir = FindPackageShare("ur5e").perform(context)
    config_file = os.path.join(package_config_dir, "config", config_file_name)
    configs = load_yaml(config_file)
    nodes = []
    for item_name, config in configs.items():
        namespace = config["namespace"]
        nodes.append(
            Node(
                package="ur5e",
                executable="ur5e_node",
                name="ur5e_node",
                namespace=namespace,
                output="screen",
                emulate_tty=True,
                parameters=[
                    {"robot_ip": config["robot_ip"]},
                    {"publish_rate": config["publish_rate"]},
                    {"model_control": config["model_control"]},
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="ur5e_config.yaml",
                description="Name of the gello configuration file to load",
            ),
            OpaqueFunction(function=generate_robot_nodes),
        ]
    )
