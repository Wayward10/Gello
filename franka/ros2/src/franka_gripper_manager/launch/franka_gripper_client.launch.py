# from launch import LaunchDescription
# from launch_ros.actions import Node


# def generate_launch_description():
#     return LaunchDescription(
#         [
#             Node(
#                 package="franka_gripper_manager",
#                 executable="franka_gripper_client",
#                 parameters=[{
#                     'gripper_state_publish_rate': 60.0,  # 设置为 60 Hz
#                     # 'namespaces': ['left', 'right'],     # 默认命名空间
#                     'namespaces': ['right'],     # 默认命名空间
#                 }],
#                 output="screen",
#             ),
#         ]
#     )
import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def load_yaml(file_path):
    """加载YAML配置文件"""
    if not os.path.exists(file_path):
        raise FileNotFoundError(f"File not found: {file_path}")
    with open(file_path, "r") as file:
        return yaml.safe_load(file)


def generate_gripper_client_node(context):
    """根据配置文件生成gripper client节点"""
    config_file_name = LaunchConfiguration("config_file").perform(context)
    package_config_dir = FindPackageShare("franka_fr3_arm_controllers").perform(context)
    config_file = os.path.join(package_config_dir, "config", config_file_name)

    log_messages = [
        LogInfo(msg=f"Loading Franka configuration file: {config_file}"),
    ]

    if not os.path.exists(config_file):
        raise FileNotFoundError(f"Configuration file not found: {config_file}")

    configs = load_yaml(config_file)

    # 从配置文件中提取所有命名空间
    namespaces = []
    for item_name, config in configs.items():
        if isinstance(config, dict) and "namespace" in config:
            namespace = config.get("namespace")
            if namespace and namespace not in namespaces:
                namespaces.append(namespace)

    if not namespaces:
        # 如果没有找到命名空间，使用默认值
        log_messages.append(LogInfo(msg="No namespaces found in config, using default: ['right']"))
        namespaces = ['right']
    else:
        log_messages.append(LogInfo(msg=f"Found namespaces in config: {namespaces}"))

    return log_messages + [
        Node(
            package="franka_gripper_manager",
            executable="franka_gripper_client",
            parameters=[{
                'gripper_state_publish_rate': 60.0,  # 设置为 60 Hz
                'namespaces': namespaces,  # 从配置文件读取的命名空间
            }],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value="franka.yaml",
            description="Name of the Franka configuration file to load",
        ),
        OpaqueFunction(function=generate_gripper_client_node),
    ])
