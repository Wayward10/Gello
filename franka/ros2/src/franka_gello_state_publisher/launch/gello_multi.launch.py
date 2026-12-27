import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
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
    package_config_dir = FindPackageShare("franka_gello_state_publisher").perform(context)
    config_file = os.path.join(package_config_dir, "config", config_file_name)

    log_messages = [
        LogInfo(msg=f"Loading configuration file: {config_file}"),
    ]

    if not os.path.exists(config_file):
        raise FileNotFoundError(f"Configuration file not found: {config_file}")

    log_messages.append(LogInfo(msg=f"Configuration file found, loading YAML..."))
    configs = load_yaml(config_file)
    log_messages.append(LogInfo(msg=f"Found {len(configs)} configuration entries in file"))

    nodes = []

    for item_name, config in configs.items():
        if not isinstance(config, dict):
            log_messages.append(LogInfo(msg=f"Skipping invalid config entry: {item_name}"))
            continue
        if "namespace" not in config or "com_port" not in config:
            log_messages.append(LogInfo(msg=f"Skipping config '{item_name}': missing 'namespace' or 'com_port'"))
            continue

        namespace = config["namespace"]
        com_port = config["com_port"]

        log_messages.append(LogInfo(
            msg=f"Launching Gello publisher: namespace='{namespace}', com_port='{com_port}'"
        ))

        nodes.append(
            Node(
                package="franka_gello_state_publisher",
                executable="gello_publisher",
                name="gello_publisher",
                namespace=namespace,
                output="screen",
                parameters=[
                    {"com_port": com_port},
                ],
            )
        )

    if not nodes:
        raise ValueError(f"No valid robot configurations found in {config_file}")

    return log_messages + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value="gello_config.yaml",
            description="Name of the gello configuration file to load",
        ),
        OpaqueFunction(function=generate_robot_nodes),
    ])
