import os
import sys
from typing import Tuple
import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
import yaml
import time
from ament_index_python.packages import get_package_share_directory, get_package_prefix


class GelloPublisher(Node):
    def __init__(self):
        super().__init__("gello_publisher")

        # 必须通过参数指定串口，不执行自动检测
        self.declare_parameter("com_port", "")
        self.com_port = self.get_parameter("com_port").get_parameter_value().string_value

        # 检查是否指定了串口
        if not self.com_port or self.com_port == "":
            raise RuntimeError("com_port parameter is required. Please specify the serial port in the launch file or configuration.")

        # 验证串口路径是否存在
        if not os.path.exists(self.com_port):
            self.get_logger().error(f"Serial port does not exist: {self.com_port}")
            raise RuntimeError(f"Serial port not found: {self.com_port}. Please check the device connection.")

        self.get_logger().info(f"Using com_port: {self.com_port}")

        self.port = self.com_port.split("/")[-1]
        """The port that GELLO is connected to."""

        config_path = os.path.join(
            get_package_share_directory("franka_gello_state_publisher"),
            "config",
            "gello_config.yaml",
        )
        self.get_values_from_config(config_path)
        self.robot_joint_publisher = self.create_publisher(JointState, "gello/joint_states", 10)
        self.gripper_joint_publisher = self.create_publisher(
            Float32, "gripper_client/target_gripper_width_percent", 10
        )

        self.timer = self.create_timer(1 / 60, self.publish_joint_jog)
        self._error_count = 0
        self._max_errors = 10  # 连续错误次数阈值
        self._reduced_frequency = False  # 标记是否已降低频率

        self.joint_names = [
            "fr3_joint1",
            "fr3_joint2",
            "fr3_joint3",
            "fr3_joint4",
            "fr3_joint5",
            "fr3_joint6",
            "fr3_joint7",
        ]
        if self.gripper:
            self.joint_names.append("gripper_joint")


    def get_values_from_config(self, config_file: str):
        with open(config_file, "r") as file:
            config = yaml.safe_load(file)

        # 再次验证串口路径（在创建driver之前）
        if not os.path.exists(self.com_port):
            self.get_logger().error(f"Serial port does not exist: {self.com_port}")
            raise RuntimeError(
                f"Serial port not found: {self.com_port}. "
                "Please check the device connection."
            )

        self.num_robot_joints: int = config[self.port]["num_joints"]
        """The number of joints in the robot."""

        self.joint_signs: Tuple[float, ...] = config[self.port]["joint_signs"]
        """Depending on how the motor is mounted on the Gello, its rotation direction can be reversed."""

        self.gripper: bool = config[self.port]["gripper"]
        """Whether or not the gripper is attached."""

        self.best_offsets = np.array(config[self.port]["best_offsets"])
        """The best offsets for the joints."""

        self.gripper_range_rad: Tuple[float, float] = config[self.port]["gripper_range_rad"]
        """The range of the gripper in radians."""

        if len(self.best_offsets) != self.num_robot_joints:
            raise ValueError("Configure measured joint offsets before starting GELLO")
        if self.gripper and (len(self.gripper_range_rad) != 2 or self.gripper_range_rad[0] == self.gripper_range_rad[1]):
            raise ValueError("Configure measured gripper endpoints")

        joint_ids = list(range(1, self.num_joints + 1))
        self.add_dynamixel_driver_path()
        from gello.dynamixel.driver import DynamixelDriver

        self.get_logger().info(f"Connecting to Dynamixel driver on port: {self.com_port}")
        self.driver = DynamixelDriver(joint_ids, port=self.com_port, baudrate=57600) #57600
        """The driver for the Dynamixel motors."""

        self.__post_init__()

    def __post_init__(self):
        assert len(self.joint_signs) == self.num_robot_joints
        for idx, j in enumerate(self.joint_signs):
            assert j == -1 or j == 1, f"Joint idx: {idx} should be -1 or 1, but got {j}."

    @property
    def num_joints(self) -> int:
        extra_joints = 1 if self.gripper else 0
        return self.num_robot_joints + extra_joints

    def publish_joint_jog(self):
        try:
            # 先检查 driver 的错误状态，避免不必要的调用
            error_count = 0
            if hasattr(self.driver, '_read_error_count'):
                error_count = self.driver._read_error_count

            # 如果错误过多，降低发布频率并直接返回
            if error_count > 100:  # 使用更低的阈值，更早降低频率
                if not self._reduced_frequency:
                    self.get_logger().warn(
                        f"Too many read errors ({error_count}), "
                        "reducing publish frequency to 0.1Hz to save CPU"
                    )
                    self.timer.cancel()
                    self.timer = self.create_timer(10.0, self.publish_joint_jog)  # 降低到 0.1Hz (每10秒一次)
                    self._reduced_frequency = True
                # 错误过多时，直接返回，不执行任何处理
                return

            # ts = time.time()
            current_joints = self.driver.get_joints()

            # 检查读取的数据是否有效（如果全为零可能是读取失败）
            if len(current_joints) == 0 or np.all(np.abs(current_joints) < 1e-6):
                self._error_count += 1
                if self._error_count >= 5:  # 连续5次读取为零，降低频率
                    if not self._reduced_frequency:
                        self.get_logger().warn(
                            f"Read zero values {self._error_count} times, "
                            "reducing publish frequency to 0.1Hz to save CPU"
                        )
                        self.timer.cancel()
                        self.timer = self.create_timer(10.0, self.publish_joint_jog)
                        self._reduced_frequency = True
                    return
            else:
                # 读取成功，重置错误计数
                if self._error_count > 0:
                    self._error_count = 0
                # 如果之前降低了频率，恢复原频率
                if self._reduced_frequency and error_count <= 50:  # 错误减少到50以下才恢复
                    self.get_logger().info("Communication recovered, restoring normal publish frequency")
                    self.timer.cancel()
                    self.timer = self.create_timer(1 / 60, self.publish_joint_jog)
                    self._reduced_frequency = False

            current_robot_joints = current_joints[: self.num_robot_joints]
            current_joints_corrected = (current_robot_joints - self.best_offsets) * self.joint_signs

            robot_joint_states = JointState()
            robot_joint_states.header.stamp = self.get_clock().now().to_msg()
            robot_joint_states.name = self.joint_names
            robot_joint_states.header.frame_id = "fr3_link0"
            robot_joint_states.position = [float(joint) for joint in current_joints_corrected]

            gripper_joint_states = Float32()
            if self.gripper:
                gripper_position = current_joints[-1]
                gripper_percent = self.gripper_readout_to_percent(gripper_position)
                # 注意：JointState 不包含单独的 gripper 字段，夹爪信息通过单独的话题发布
                gripper_joint_states.data = gripper_percent
            else:
                gripper_joint_states.data = 0.0

            self.robot_joint_publisher.publish(robot_joint_states)
            self.gripper_joint_publisher.publish(gripper_joint_states)
        except Exception as e:
            self._error_count += 1
            if self._error_count % 10 == 0:  # 每 10 次错误打印一次，避免日志刷屏
                self.get_logger().error(f"Error in publish_joint_jog (error count: {self._error_count}): {e}")
            if self._error_count >= 5 and not self._reduced_frequency:  # 降低阈值，更早降频
                # 错误过多时降低频率
                self.get_logger().error(
                    f"Too many errors ({self._error_count}), "
                    "reducing publish frequency to 0.1Hz"
                )
                self.timer.cancel()
                self.timer = self.create_timer(10.0, self.publish_joint_jog)  # 降低到 0.1Hz
                self._reduced_frequency = True

    def gripper_readout_to_percent(self, gripper_position: float) -> float:
        gripper_percent = (gripper_position - self.gripper_range_rad[0]) / (
            self.gripper_range_rad[1] - self.gripper_range_rad[0]
        )
        return max(0.0, min(1.0, gripper_percent))

    def add_dynamixel_driver_path(self):
        gello_path = os.path.abspath(
            os.path.join(get_package_prefix("franka_gello_state_publisher"), "../../../")
        )
        sys.path.insert(0, gello_path)


def main(args=None):
    rclpy.init(args=args)
    gello_publisher = GelloPublisher()
    rclpy.spin(gello_publisher)
    gello_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
