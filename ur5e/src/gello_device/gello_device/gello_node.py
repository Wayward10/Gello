import os
import sys
import glob
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from ament_index_python.packages import get_package_prefix
from dh_gripper_driver.msg import GripperCtrl
from sensor_msgs.msg import JointState
from rclpy.executors import ExternalShutdownException

class GelloPublisher(Node):
    def __init__(self):
        super().__init__("gello_publisher")

        default_com_port = self.determine_default_com_port()
        self.declare_parameter("com_port", default_com_port)
        self.declare_parameter("num_joints", 7)
        self.declare_parameter("joint_signs", [1] * 7)
        self.declare_parameter("gripper", True)
        self.declare_parameter("gripper_range_rad", (0.0, 0.0))
        self.declare_parameter("best_offsets", [0.0] * 7)
        self.declare_parameter("publish_rate", 500.0)
        self.com_port = self.get_parameter("com_port").get_parameter_value().string_value
        self.num_robot_joints = (
            self.get_parameter("num_joints").get_parameter_value().integer_value
        )
        self.joint_signs = (
            self.get_parameter("joint_signs").get_parameter_value().integer_array_value
        )
        self.gripper = self.get_parameter("gripper").get_parameter_value().bool_value
        self.gripper_range_rad = (
            self.get_parameter("gripper_range_rad").get_parameter_value().double_array_value
        )
        self.best_offsets = (
            self.get_parameter("best_offsets").get_parameter_value().double_array_value
        )
        self.publish_rate = self.get_parameter("publish_rate").get_parameter_value().double_value

        if len(self.best_offsets) != self.num_robot_joints or len(self.joint_signs) != self.num_robot_joints:
            raise ValueError("Configure measured joint offsets and signs before starting GELLO")
        if self.gripper and (len(self.gripper_range_rad) != 2 or self.gripper_range_rad[0] == self.gripper_range_rad[1]):
            raise ValueError("Configure measured gripper endpoints")
        self.initialize_gello_driver()

        self.robot_joint_publisher = self.create_publisher(JointState, "gello/states", 10)
        self.robot_gripper_publisher = self.create_publisher(GripperCtrl, "gripper/ctrl", 10)

        self.timer = self.create_timer(1 / self.publish_rate, self.publish_joint_jog)

        self.timer_loop = 0

        self.joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
            "gripper_percent",
        ]

    def determine_default_com_port(self) -> str:
        matches = glob.glob("/dev/gello*")
        if matches:
            self.get_logger().info(f"Auto-detected com_ports: {matches}")
            return matches[0]
        else:
            self.get_logger().warn("No com_ports detected. Please specify the com_port manually.")
            return "INVALID_COM_PORT"

    def initialize_gello_driver(self: str):
        joint_ids = list(range(1, self.num_joints + 1))
        from gello_device.gello.dynamixel.driver import DynamixelDriver

        self.driver = DynamixelDriver(joint_ids, port=self.com_port, baudrate=57600)
        """The driver for the Dynamixel motors."""

    def __post_init__(self):
        assert len(self.joint_signs) == self.num_robot_joints
        for idx, j in enumerate(self.joint_signs):
            assert j == -1 or j == 1, f"Joint idx: {idx} should be -1 or 1, but got {j}."

    @property
    def num_joints(self) -> int:
        extra_joints = 1 if self.gripper else 0
        return self.num_robot_joints + extra_joints

    def publish_joint_jog(self):
        current_joints = self.driver.get_joints()
        current_robot_joints = current_joints[: self.num_robot_joints]
        current_joints_corrected = (current_robot_joints - self.best_offsets) * self.joint_signs

        robot_joint_states = JointState()
        robot_joint_states.header.stamp = self.get_clock().now().to_msg()
        robot_joint_states.name = self.joint_names
        robot_joint_states.header.frame_id = "gello_link0"
        robot_joint_states.position = [float(joint) for joint in current_joints_corrected]


        gripper_position = current_joints[-1]
        robot_joint_states.position.append(self.gripper_readout_to_percent(gripper_position)*100.0)


        gripper_ctrl_msg = GripperCtrl()
        gripper_ctrl_msg.position = self.gripper_readout_to_percent(gripper_position)*100.0
        gripper_ctrl_msg.speed = 100.0
        gripper_ctrl_msg.force = 100.0



        self.robot_joint_publisher.publish(robot_joint_states)

        self.timer_loop += 1
        if self.timer_loop >5 :
            self.robot_gripper_publisher.publish(gripper_ctrl_msg)
            self.timer_loop = 0


    def gripper_readout_to_percent(self, gripper_position: float) -> float:
        gripper_percent = (gripper_position - self.gripper_range_rad[0]) / (
            self.gripper_range_rad[1] - self.gripper_range_rad[0]
        )
        return max(0.0, min(1.0, gripper_percent))



def main(args=None):
    rclpy.init(args=args)

    try:
        # 创建节点
        gello_publisher = GelloPublisher()

        # 运行节点
        rclpy.spin(gello_publisher)

    except KeyboardInterrupt:
        # 捕获 Ctrl+C (当直接运行 python 脚本时)
        print('\n用户中断')
    except ExternalShutdownException:
            # 捕获 ros2 launch 发送的关闭信号 (这是针对 ROS2 的优雅退出方式)
            sys.exit(0)
    finally:
        if 'gello_publisher' in locals():
            gello_publisher.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()



if __name__ == "__main__":
    main()
