#!/usr/bin/env python3
import os
import time
import sys
import subprocess
import signal
import threading
import argparse
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class RosbagRecorder(Node):
    def __init__(self, output_dir=None):
        super().__init__('rosbag_recorder')

        # 创建临时目录名
        timestamp = time.strftime("%Y%m%d%H%M%S")
        self.folder_name = f'rosbag_{timestamp}'

        # 如果指定了输出目录，则使用指定的目录
        if output_dir:
            # 确保输出目录存在
            os.makedirs(output_dir, exist_ok=True)
            self.full_path = os.path.join(os.path.abspath(output_dir), self.folder_name)
            # 设置folder_name为相对于output_dir的路径
            self.folder_name = os.path.join(output_dir, self.folder_name)
        else:
            # 使用默认的gello_datasets目录
            default_dir = os.path.expanduser('~/gello_datasets/recordings')
            os.makedirs(default_dir, exist_ok=True)
            self.full_path = os.path.join(default_dir, self.folder_name)
            self.folder_name = os.path.join(default_dir, self.folder_name)

        # 状态变量
        self.recording_active = True
        self.joint_positions = {}
        self.last_joint_update = time.time()
        self.start_time = time.time()

        # 相机序列号配置
        self.camera_serials = ['1', '2']  # 使用实际的相机序列号

        # 订阅关节状态
        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        # 根据相机配置设置话题列表
        self.topics = self.get_topic_list()

        # 初始化录制进程为None
        self.recording_process = None

        # 验证话题并启动录制
        self.verify_topics_and_record()

        # 设置信号处理器
        signal.signal(signal.SIGINT, self.signal_handler)

        print("录制已开始。按 Ctrl+C 停止录制...")

    def get_topic_list(self):
        """根据相机配置获取话题列表"""
        # 基础话题（机器人相关）
        base_topics = [
            '/joint_states',     #  state joints+gripper; sensor_msgs/msg/JointState fr3_joint1-7 fr3_finger_joint1-2
            '/franka_robot_state_broadcaster/current_pose', # state end pose; geometry_msgs/msg/PoseStamped
            '/gello/joint_states',       # action joints; sensor_msgs/msg/JointState fr3_joint1-7
            '/gripper_client/target_gripper_width_percent', # action gripper; std_msgs/msg/Float32 0.0 ~ 1.0
        ]

        # 相机话题配置
        camera_topics = []

        if len(self.camera_serials) == 1:
            # 单相机配置
            serial = self.camera_serials[0]
            camera_topics = [
                f'/cam{serial}/color/image_raw/compressed',
                f'/cam{serial}/depth/image_rect_raw/compressed',
                f'/cam{serial}/color/camera_info',
                f'/cam{serial}/depth/camera_info',
            ]
        else:
            # 双相机配置
            serial1, serial2 = self.camera_serials[:2]
            camera_topics = [
                # 第一个相机
                f'/camera/hand/color/image_raw/compressed',
                f'/camera/hand/depth/image_rect_raw/compressed',
                f'/camera/hand/color/camera_info',
                f'/camera/hand/depth/camera_info',

                # 第二个相机
                f'/camera/head/color/image_raw/compressed',
                f'/camera/head/depth/image_rect_raw/compressed',
                f'/camera/head/color/camera_info',
                f'/camera/head/depth/camera_info',
            ]

        return base_topics + camera_topics

    def joint_state_callback(self, msg):
        """处理关节状态"""
        self.last_joint_update = time.time()

        # 更新关节位置字典
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self.joint_positions[name] = msg.position[i]

    def verify_topics_and_record(self):
        """验证话题并开始录制"""
        print("验证话题是否存在...")
        try:
            result = subprocess.run(['ros2', 'topic', 'list'],
                                    stdout=subprocess.PIPE,
                                    text=True,
                                    timeout=10)
            if result.returncode == 0:
                available_topics = set(result.stdout.strip().split('\n'))

                # 分离存在和不存在的话题
                existing_topics = []
                missing_topics = []

                for topic in self.topics:
                    if topic in available_topics:
                        existing_topics.append(topic)
                    else:
                        missing_topics.append(topic)

                # 显示话题状态
                print(f"\n=== 话题状态检查 ===")
                if existing_topics:
                    print(f"✓ 找到的话题 ({len(existing_topics)}):")
                    for topic in existing_topics:
                        print(f"  - {topic}")

                if missing_topics:
                    print(f"\n⚠ 未找到的话题 ({len(missing_topics)}):")
                    for topic in missing_topics:
                        print(f"  - {topic}")

                    # 只录制存在的话题
                    self.topics = existing_topics

                if not self.topics:
                    print("\n❌ 错误: 没有有效的话题可以录制!")
                    self.recording_active = False
                    return

                # 显示最终将录制的话题
                print(f"\n=== 最终录制话题列表 ({len(self.topics)}) ===")
                camera_topics = [t for t in self.topics if 'camera' in t or 'realsense' in t]
                other_topics = [t for t in self.topics if t not in camera_topics]

                if other_topics:
                    print("🤖 机器人话题:")
                    for topic in other_topics:
                        print(f"  - {topic}")

                if camera_topics:
                    print("📷 相机话题:")
                    for topic in camera_topics:
                        print(f"  - {topic}")

                print(f"\n📊 相机话题统计: 找到 {len(camera_topics)} 个相机相关话题")

            else:
                print("警告: 无法获取话题列表，将尝试录制所有指定话题")

        except subprocess.TimeoutExpired:
            print("警告: 获取话题列表超时，ROS2可能未正常运行")
            print("请确保:")
            print("1. ROS2守护进程正在运行")
            print("2. 相机节点已启动")
            print("3. 机器人控制器已启动")

        except Exception as e:
            print(f"验证话题时出错: {e}")
            print("将尝试录制所有指定话题")

        # 开始录制
        self.start_recording()

    def start_recording(self):
        """启动rosbag录制进程"""
        # 构建命令
        cmd = ['ros2', 'bag', 'record']
        cmd.extend(['-o', self.folder_name])
        cmd.extend(self.topics)

        print(f"开始录制 rosbag 到文件夹: {self.folder_name}")
        print(f"执行命令: {' '.join(cmd)}")

        # 使用子进程运行命令
        try:
            self.recording_process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True
            )

            # 启动线程读取输出
            self.stdout_thread = threading.Thread(target=self.read_process_output)
            self.stdout_thread.daemon = True
            self.stdout_thread.start()

            print("录制进程已启动")

        except Exception as e:
            print(f"启动录制进程时出错: {e}")
            self.recording_active = False

    def read_process_output(self):
        """读取录制进程的输出"""
        try:
            for line in self.recording_process.stdout:
                if line.strip():
                    print(f"📹 录制: {line.strip()}")
        except Exception as e:
            print(f"读取录制输出时出错: {e}")

    def signal_handler(self, sig, frame):
        """处理中断信号"""
        print('\n接收到中断信号，停止录制...')
        self.stop_recording()

        self.recording_active = False
        rclpy.shutdown()

    def stop_recording(self):
        """停止录制进程"""
        if hasattr(self, 'recording_process') and self.recording_process and self.recording_process.poll() is None:
            # 发送SIGINT信号
            self.recording_process.send_signal(signal.SIGINT)

            # 等待进程结束
            try:
                self.recording_process.wait(timeout=5.0)
                print('录制进程已正常停止')
            except subprocess.TimeoutExpired:
                print('录制进程未响应，强制终止')
                self.recording_process.terminate()
                try:
                    self.recording_process.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self.recording_process.kill()
                    self.recording_process.wait()

            # 计算录制时间
            elapsed_time = time.time() - self.start_time
            minutes, seconds = divmod(int(elapsed_time), 60)
            hours, minutes = divmod(minutes, 60)

            print(f'录制完成，总时长: {hours:02d}:{minutes:02d}:{seconds:02d}')

def main():
    # 创建命令行参数解析器
    parser = argparse.ArgumentParser(
        description='ROS2 Rosbag录制工具 - 录制FR3机器人和相机数据',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
使用示例:
  %(prog)s                              # 使用默认目录录制
  %(prog)s -o /path/to/directory        # 指定输出目录
  %(prog)s --output_dir ~/my_recordings # 指定输出目录（完整参数）

默认输出目录: ~/gello_datasets/recordings/
        """
    )

    # 添加输出目录参数
    parser.add_argument(
        '--output_dir', '-o',
        type=str,
        default=None,
        help='指定rosbag输出目录（默认: ~/gello_datasets/recordings/）'
    )

    # 添加其他可能有用的参数
    parser.add_argument(
        '--version', '-v',
        action='version',
        version='%(prog)s 1.0.0'
    )

    # 解析命令行参数
    args = parser.parse_args()

    # 如果指定了输出目录，展开用户路径（处理~符号）
    if args.output_dir:
        args.output_dir = os.path.expanduser(args.output_dir)
        print(f"将录制数据保存到: {args.output_dir}")

    # 初始化ROS
    rclpy.init()
    recorder = None

    try:
        # 创建录制器节点，传入输出目录参数
        recorder = RosbagRecorder(output_dir=args.output_dir)
        rclpy.spin(recorder)
    except KeyboardInterrupt:
        print("\n录制已由用户中断")
    except Exception as e:
        print(f"\n发生错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        if recorder:
            # 确保录制已停止
            recorder.stop_recording()

            # 显示保存路径
            print(f"\n数据已保存到目录:\n{recorder.full_path}\n")

            # 清理节点
            recorder.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return 0

if __name__ == '__main__':
    sys.exit(main())
