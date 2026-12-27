import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def load_yaml(file_path):
    if not os.path.exists(file_path):
        raise FileNotFoundError(f"File not found: {file_path}")
    with open(file_path, "r") as file:
        return yaml.safe_load(file)


def generate_robot_nodes(context):
    config_file_name = LaunchConfiguration("config_file").perform(context)
    package_config_dir = FindPackageShare("gello_device").perform(context)
    config_file = os.path.join(package_config_dir, "config", config_file_name)
    configs = load_yaml(config_file)
    nodes = []
    for item_name, config in configs.items():
        if len(config["best_offsets"]) != config["num_joints"]:
            raise ValueError(f"{item_name}: set measured best_offsets in your local configuration")
        if config["gripper"] and len(config["gripper_range_rad"]) != 2:
            raise ValueError(f"{item_name}: set measured gripper_range_rad")
        namespace = config["namespace"]
        nodes.append(
            Node(
                package="gello_device",
                executable="gello_node",
                name="gello_node",
                namespace=namespace,
                output="screen",
                parameters=[
                    {"com_port": "/dev/" + config["com_port"]},
                    {"num_joints": config["num_joints"]},
                    {"joint_signs": config["joint_signs"]},
                    {"gripper": config["gripper"]},
                    {"gripper_range_rad": config["gripper_range_rad"]},
                    {"best_offsets": config["best_offsets"]},
                    {"publish_rate": config["publish_rate"]},
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="gello_config.yaml",
                description="Name of the gello configuration file to load",
            ),
            OpaqueFunction(function=generate_robot_nodes),
        ]
    )
