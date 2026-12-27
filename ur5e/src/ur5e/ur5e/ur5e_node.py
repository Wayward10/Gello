#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
import numpy as np
from scipy.spatial.transform import Rotation as R
import sys
import argparse
from typing import Optional
from rclpy.duration import Duration

# ROS2 消息类型
from std_msgs.msg import Header, Bool, Float64MultiArray
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, TwistStamped
# 自定义UR5e控制器
from .ur5e import UR5eController
from dh_gripper_driver.msg import GripperState
from rclpy.executors import ExternalShutdownException


class UR5eNode(Node):
    """UR5e机器人ROS2节点"""


    def __init__(self):
        super().__init__("ur5e_publisher")
        # 声明参数
        self.declare_parameter('robot_ip', 'left.invalid')
        self.declare_parameter('publish_rate', 500.0)
        self.declare_parameter('model_control', False)

        # 获取参数
        self.robot_ip = self.get_parameter('robot_ip').get_parameter_value().string_value
        self.publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value
        self.model_control = self.get_parameter('model_control').get_parameter_value().bool_value

        self.robot_name = None
        self.home_angles = None
        self.is_connected = False


        self.back_to_home = True
        self.gripper_is_closed = False
        self.closure_count = 0
        self.last_closure_time = self.get_clock().now()
        self.double_tap_timeout = Duration(seconds=0.5) # 定义“快速”闭合的时间窗口

        self.get_init_joints = True
        self.init_joints = np.zeros(6)

        self.__set_publisher()
        self.__set_subscriber()

        # 定时器
        self.state_timer = self.create_timer(
            1.0 / self.publish_rate,
            self.timer_callback
        )

        self.acutal_gripper_position = 0.0



        # 连接到机器人
        self.connect_to_robot()
        self.ur5e_controller.rtde_control.servoJ(self.home_angles.tolist(), 0.0, 0.0, 0.002, 0.1, 100.0)

    def connect_to_robot(self):
        """连接到机器人"""
        self.get_logger().info(f'尝试连接到UR5e机器人: {self.robot_ip}')

        if self.ur5e_controller.connect():
            self.get_logger().info(f'成功连接到机器人 {self.robot_ip}')
            self.is_connected = True

        else:
            self.get_logger().error(f'连接失败: {self.robot_ip}')
            self.is_connected = False

    def timer_callback(self):
        """发布机器人状态"""

        data_dict = self.ur5e_controller.read()

        current_time = self.get_clock().now().to_msg()

        # actual_tcp
        # pose
        actual_tcp_pose = data_dict["actual_tcp_pose"]
        actual_tcp_msg = PoseStamped()
        actual_tcp_msg.header = Header(stamp=current_time, frame_id=f'{self.robot_name}_base_link')

        # 显式转换为 float，避免 numpy 类型导致的 Assertion 错误
        actual_tcp_msg.pose.position.x = float(actual_tcp_pose[0])
        actual_tcp_msg.pose.position.y = float(actual_tcp_pose[1])
        actual_tcp_msg.pose.position.z = float(actual_tcp_pose[2])

        rot_vec = np.array([actual_tcp_pose[3], actual_tcp_pose[4], actual_tcp_pose[5]])
        r = R.from_rotvec(rot_vec)
        quat = r.as_quat()

        actual_tcp_msg.pose.orientation.x = float(quat[0])
        actual_tcp_msg.pose.orientation.y = float(quat[1])
        actual_tcp_msg.pose.orientation.z = float(quat[2])
        actual_tcp_msg.pose.orientation.w = float(quat[3])  # 假设w

        # speed
        actual_tcp_speed = data_dict["actual_tcp_speed"]
        actual_twist_msg = TwistStamped()
        actual_twist_msg.header = Header(stamp=current_time, frame_id=f'{self.robot_name}_base_link')
        actual_twist_msg.twist.linear.x = float(actual_tcp_speed[0])
        actual_twist_msg.twist.linear.y = float(actual_tcp_speed[1])
        actual_twist_msg.twist.linear.z = float(actual_tcp_speed[2])
        actual_twist_msg.twist.angular.x = float(actual_tcp_speed[3])
        actual_twist_msg.twist.angular.y = float(actual_tcp_speed[4])
        actual_twist_msg.twist.angular.z = float(actual_tcp_speed[5])

        # force
        actual_tcp_force = data_dict["actual_tcp_force"]
        actual_force_msg = TwistStamped()
        actual_force_msg.header = Header(stamp=current_time, frame_id=f'{self.robot_name}_base_link')
        actual_force_msg.twist.linear.x = float(actual_tcp_force[0])
        actual_force_msg.twist.linear.y = float(actual_tcp_force[1])
        actual_force_msg.twist.linear.z = float(actual_tcp_force[2])
        actual_force_msg.twist.angular.x = float(actual_tcp_force[3])
        actual_force_msg.twist.angular.y = float(actual_tcp_force[4])
        actual_force_msg.twist.angular.z = float(actual_tcp_force[5])

        # target_tcp
        # pose
        target_tcp_pose = data_dict["target_tcp_pose"]
        target_tcp_msg = PoseStamped()
        target_tcp_msg.header = Header(stamp=current_time, frame_id=f'{self.robot_name}_base_link')

        target_tcp_msg.pose.position.x = float(target_tcp_pose[0])
        target_tcp_msg.pose.position.y = float(target_tcp_pose[1])
        target_tcp_msg.pose.position.z = float(target_tcp_pose[2])


        rot_vec = np.array([target_tcp_pose[3], target_tcp_pose[4], target_tcp_pose[5]])
        r = R.from_rotvec(rot_vec)
        quat = r.as_quat()

        target_tcp_msg.pose.orientation.x = float(quat[0])
        target_tcp_msg.pose.orientation.y = float(quat[1])
        target_tcp_msg.pose.orientation.z = float(quat[2])
        target_tcp_msg.pose.orientation.w = float(quat[3])

        # speed
        target_tcp_speed = data_dict["target_tcp_speed"]
        target_twist_msg = TwistStamped()
        target_twist_msg.header = Header(stamp=current_time, frame_id=f'{self.robot_name}_base_link')
        target_twist_msg.twist.linear.x = float(target_tcp_speed[0])
        target_twist_msg.twist.linear.y = float(target_tcp_speed[1])
        target_twist_msg.twist.linear.z = float(target_tcp_speed[2])
        target_twist_msg.twist.angular.x = float(target_tcp_speed[3])
        target_twist_msg.twist.angular.y = float(target_tcp_speed[4])
        target_twist_msg.twist.angular.z = float(target_tcp_speed[5])


        # actual joints
        actual_joints_msg = JointState()
        actual_joints_msg.header = Header(stamp=current_time, frame_id=f'{self.robot_name}_base_link')
        # 关节状态
        actual_joints_msg.name = [
            f'shoulder_pan_joint',
            f'shoulder_lift_joint',
            f'elbow_joint',
            f'wrist_1_joint',
            f'wrist_2_joint',
            f'wrist_3_joint',
            f'gripper'
        ]
        actual_joints_msg.position = data_dict["actual_q"] + [self.acutal_gripper_position]
        actual_joints_msg.velocity = data_dict["actual_qd"] + [0.0]
        actual_joints_msg.effort = data_dict["actual_current"] + [0.0]

        # target joints
        target_joints_msg = JointState()
        target_joints_msg.header = Header(stamp=current_time, frame_id=f'{self.robot_name}_base_link')
        # 关节状态
        target_joints_msg.name = [
            f'shoulder_pan_joint',
            f'shoulder_lift_joint',
            f'elbow_joint',
            f'wrist_1_joint',
            f'wrist_2_joint',
            f'wrist_3_joint',
            f'gripper'
        ]
        target_joints_msg.position = data_dict["target_q"]
        target_joints_msg.velocity = data_dict["target_qd"]
        target_joints_msg.effort = data_dict["target_torque"]



        self.actual_tcp_publisher.publish(actual_tcp_msg)
        self.target_tcp_publisher.publish(target_tcp_msg)
        self.actual_joint_publisher.publish(actual_joints_msg)
        self.target_joint_publisher.publish(target_joints_msg)


    def websocket_joint_callback(self, msg: JointState):
        if not self.is_connected:
            self.get_logger().warn('UR5e未连接，忽略websocket')
            return

        # msg.position 为关节角
        target_joints = np.array(msg.position)

        # 确保维度匹配 (UR5e有6个关节)
        # if len(target_joints) == 6:
        #     target_joints = target_joints[:6]
        #     success = self.ur5e_controller.servoj(joint_angles=target_joints,t=0.1, lookahead_time=0.1, gain= 100)
        # else:
        #     self.get_logger().warn(f'Websocket接收到的关节数据长度不匹配，应该为6，实际为: {len(target_joints)}')
        if len(target_joints) >= 6:
            target_joint = target_joints[:6]
            self.get_logger().warn(f'Websocket接收到的关节数据长度取前6，实际为: {len(target_joints)}')
            self.get_logger().warn(f'Websocket接收到的关节: {target_joints}')
            # servoJ(q, speed, acceleration, time, lookahead_time, gain)
            success = self.ur5e_controller.rtde_control.servoJ(target_joint.tolist(), 0.0, 0.0, 0.1, 0.1, 100)
        else:
            self.get_logger().warn(f'Websocket接收到的关节数据长度不匹配，应该为6，实际为: {len(target_joints)}')

    def gello_state_callback(self, msg: JointState):
        """
        接收JointState并移动UR5e到对应关节位置

        """
        if not self.is_connected:
            self.get_logger().warn('UR5e未连接，忽略GelloState')
            return

        # 获取关节角度
        current_joints = np.array(msg.position)
        if len(current_joints) != 7:
             self.get_logger().warn(f'Gello关节数据长度不匹配，应该为7，实际为: {len(current_joints)}')
             return

        joint_angles = current_joints[:6] - self.init_joints  + self.home_angles

        # --- 夹爪双击检测逻辑 ---
        current_time = self.get_clock().now()

        # 尝试获取夹爪状态
        # 夹爪作为第7个关节存在，或者名为 'gripper'
        gripper_val = 10.0 # 默认打开

        if 'gripper' in msg.name:
            try:
                idx = msg.name.index('gripper')
                gripper_val = msg.position[idx]
            except:
                pass
        elif len(msg.position) > 6:
            # 如果没有名字，假设第7个是夹爪
            gripper_val = msg.position[6]

        is_currently_closed = gripper_val < 5.0

                # 检测从“开”到“关”的下降沿事件
        if is_currently_closed and not self.gripper_is_closed:
            # 检查与上次闭合的时间差
            if current_time - self.last_closure_time < self.double_tap_timeout:
                self.closure_count += 1
            else:
                # 超时，重置计数
                self.closure_count = 1

            self.last_closure_time = current_time
                    # 如果检测到两次快速闭合
            if self.closure_count >= 2:
                self.back_to_home = not self.back_to_home # 切换状态


                if self.back_to_home:
                    self.ur5e_controller.rtde_control.servoStop()
                    self.ur5e_controller.rtde_control.moveJ(self.home_angles.tolist(), 1.0, 1.0, True)

                self.closure_count = 0 # 重置计数器

        self.gripper_is_closed = is_currently_closed


        if not self.back_to_home:
            # servoJ 参数顺序: q, speed, acceleration, time, lookahead_time, gain
            self.ur5e_controller.rtde_control.servoJ(joint_angles.tolist(), 0.0, 0.0, 0.002, 0.1, 100.0)

        else:
            self.init_joints = np.array(current_joints[:6])

    def gripper_state_callback(self, msg: GripperState):
        """更新夹爪位置"""
        self.acutal_gripper_position = msg.position



    def destroy_node(self):
        """节点销毁"""
        if self.ur5e_controller:
            self.ur5e_controller.disconnect()
        super().destroy_node()


    def __set_publisher(self):
        # 创建UR5e控制器
        self.ur5e_controller = UR5eController(
            host=self.robot_ip,
        )

        # 发布器
        self.actual_joint_publisher = self.create_publisher(
            JointState,
            'ur5e/actual_joints',
            10
        )

        self.target_joint_publisher = self.create_publisher(
            JointState,
            'ur5e/target_joints',
            10
        )

        self.actual_tcp_publisher = self.create_publisher(
            PoseStamped,
            'ur5e/actual_tcp_pose',
            10
        )

        self.target_tcp_publisher = self.create_publisher(
            PoseStamped,
            'ur5e/target_tcp_pose',
            10
        )


    def __set_subscriber(self):

        namespace = self.get_namespace()

        if "left" in namespace:
            self.robot_name = "ur5e_left"
            self.home_angles = np.array([0, -np.pi/2, np.pi/2, -np.pi/2,  -np.pi/2,  -np.pi/2])
        elif "right" in namespace:
            self.robot_name = "ur5e_right"
            self.home_angles = np.array([0, -np.pi/2, -np.pi/2, -np.pi/2,  np.pi/2,  np.pi/2])
        else:
            raise ValueError("命名空间必须包含 'left' 或 'right' 来区分机器人")

        gripper_topic = f'{namespace}/gripper/state'
        self.get_logger().info(f'订阅gripper状态，主题: {gripper_topic}')
        self.gello_state_subscription = self.create_subscription(
            GripperState,
            gripper_topic,
            self.gripper_state_callback,
            10
        )

        if self.model_control:
            websocket_topic = f'{namespace}/websocket/action'
            self.get_logger().info(f'启用模型控制，订阅WebSocket动作，主题: {websocket_topic}')
            self.websocket_state_subscription = self.create_subscription(
                JointState,
                websocket_topic,
                self.websocket_joint_callback,
                10
            )

            return

        else :
            gello_topic = f'{namespace}/gello/states'
            self.get_logger().info(f'启用遥操控制，订阅Gello状态，主题: {gello_topic}')
            self.gello_state_subscription = self.create_subscription(
                JointState,
                gello_topic,
                self.gello_state_callback,
                10
            )





def main():
    # 初始化ROS2
    rclpy.init(args=sys.argv)

    try:
        # 创建节点
        node = UR5eNode()

        # 运行节点
        rclpy.spin(node)

    except KeyboardInterrupt:
        # 捕获 Ctrl+C (当直接运行 python 脚本时)
        print('\n用户中断')
    except ExternalShutdownException:
            # 捕获 ros2 launch 发送的关闭信号 (这是针对 ROS2 的优雅退出方式)
            sys.exit(0)
    finally:
        if 'node' in locals():
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
