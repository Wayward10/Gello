#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """生成单个UR5e机器人的启动描述"""

    # 声明启动参数
    robot_name_arg = DeclareLaunchArgument(
        'robot_name',
        default_value='ur5e',
        description='机器人名称'
    )

    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        default_value='left.invalid',
        description='机器人IP地址'
    )

    robot_port_arg = DeclareLaunchArgument(
        'robot_port',
        default_value='30003',
        description='机器人连接端口'
    )

    publish_rate_arg = DeclareLaunchArgument(
        'publish_rate',
        default_value='125.0',
        description='状态发布频率(Hz)'
    )

    # UR5e节点
    ur5e_node = Node(
        package='ur5e',
        executable='ur5e_node',
        name=[LaunchConfiguration('robot_name'), '_node'],
        namespace=LaunchConfiguration('robot_name'),
        parameters=[{
            'robot_ip': LaunchConfiguration('robot_ip'),
            'robot_port': LaunchConfiguration('robot_port'),
            'publish_rate': LaunchConfiguration('publish_rate'),
            'connection_timeout': 5.0
        }],
        output='screen',
        emulate_tty=True,
        arguments=[
            '--robot_name', LaunchConfiguration('robot_name'),
            '--robot_ip', LaunchConfiguration('robot_ip')
        ]
    )

    return LaunchDescription([
        robot_name_arg,
        robot_ip_arg,
        robot_port_arg,
        publish_rate_arg,
        ur5e_node
    ])
