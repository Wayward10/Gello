#!/usr/bin/env python3
import yaml
import os
from launch_ros.actions import Node, PushRosNamespace
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, GroupAction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution


def load_yaml(file_path):
    if not os.path.exists(file_path):
        raise FileNotFoundError(f"File not found: {file_path}")
    with open(file_path, "r") as file:
        return yaml.safe_load(file)


def generate_robot_nodes(context):
    config_file_name = LaunchConfiguration("config_file").perform(context)
    # 从 launch 的上下文中获取名为 "config_file" 的参数值（这是一个 LaunchConfiguration）
    package_config_dir = FindPackageShare("franka_fr3_arm_controllers").perform(context)
    config_file = os.path.join(package_config_dir, "config", config_file_name)
    configs = load_yaml(config_file)
    nodes = []
    for item_name, config in configs.items():  # 遍历配置文件中的每个机器人配置
        namespace = config.get("namespace")  # 获取机器人命名空间
        robot_ip = config.get("robot_ip")  # 获取机器人IP地址
        if not namespace or not robot_ip:
            continue

        robot_ip_str = str(robot_ip).strip()
        arm_id_str = str(config.get('arm_id', 'fr3')).strip()
        load_gripper_str = str(config.get('load_gripper', True)).lower().strip()
        use_fake_hardware_str = str(config.get('use_fake_hardware', False)).lower().strip()
        fake_sensor_commands_str = str(config.get('fake_sensor_commands', False)).lower().strip()

        robot_nodes = [
            PushRosNamespace(namespace),  # 设置命名空间
            IncludeLaunchDescription(  # 包含 Franka 启动文件
                PythonLaunchDescriptionSource([PathJoinSubstitution(
                    [FindPackageShare('franka_fr3_arm_controllers'), 'launch', 'franka.launch.py'])]),
                launch_arguments={
                    'robot_ip': robot_ip_str,  # 设置机器人IP地址
                    'arm_id': arm_id_str,  # 设置机械臂ID
                    'load_gripper': load_gripper_str,  # 设置是否加载夹爪
                    'use_fake_hardware': use_fake_hardware_str,  # 设置是否使用模拟硬件
                    'fake_sensor_commands': fake_sensor_commands_str,  # 设置是否模拟传感器命令
                    'use_rviz': 'false',  # 禁用RViz
                }.items(),
            ),
            # 启动 joint_state_broadcaster 控制器（在 ros2_control_node 启动后）
            TimerAction(
                period=5.0,
                actions=[
                    Node(
                        package='controller_manager',
                        executable='spawner',
                        name=f'spawner_joint_state_broadcaster_{namespace}',
                        namespace=namespace,
                        arguments=['--controller-manager-timeout', '120', 'joint_state_broadcaster'],
                        output='screen',
                    ),
                ],
            ),
            # 启动 joint_incremental_controller 控制器（在 joint_state_broadcaster 完全启动后，增加延迟确保稳定）
            TimerAction(
                period=10.0,  # 增加延迟到10秒，确保 joint_state_broadcaster 完全配置和激活，以及 controller_manager 就绪
                actions=[
                    Node(
                        package='controller_manager',
                        executable='spawner',
                        name=f'spawner_joint_incremental_controller_{namespace}',
                        namespace=namespace,
                        arguments=['--controller-manager-timeout', '120', 'joint_incremental_controller'],
                        output='screen',
                    ),
                ],
            ),
            # 启动 franka_robot_state_broadcaster（在命名空间内发布 current_pose 话题）# 注意：如果系统使用非实时内核，可能需要调整或禁用
            TimerAction(
                period=15.0,
                actions=[
                    Node(
                        package='controller_manager',
                        executable='spawner',
                        name=f'spawner_franka_robot_state_broadcaster_{namespace}',
                        namespace=namespace,
                        arguments=['--controller-manager-timeout', '120', 'franka_robot_state_broadcaster'],
                        parameters=[{'arm_id': arm_id_str}],
                        output='screen',
                    ),
                ],
            ),
        ]

        nodes.append(GroupAction(robot_nodes))  # 将机器人节点组合在一起

    return nodes


def generate_launch_description():
    return LaunchDescription([  # 创建启动描述
        DeclareLaunchArgument(  # 声明启动参数
            "config_file",
            default_value="franka.yaml",
            description="Name of the Franka configuration file to load",  # 配置文件名称
        ),
        OpaqueFunction(function=generate_robot_nodes),  # 创建机器人节点
    ])  # 返回启动描述
