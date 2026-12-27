# 环境与构建

按 Ubuntu 22.04、ROS 2 Humble 和系统 Python 3.10 组织。准备 colcon、rosdep 和 ROS 2 开发环境，使用同一个 Python 环境安装各工作空间所需的包。

| 用途 | 依赖 |
| --- | --- |
| 离线测试 | numpy、opencv-python、PyYAML |
| GELLO | dynamixel-sdk，UR5e 端还需要系统命令 lsof |
| UR5e 通信 | ur-rtde、scipy、websocket-client，直连相机另需 pyrealsense2 |
| Franka 控制 | ros2_control、ros2_controllers、MoveIt 2、Eigen3，以及与设备匹配的 libfranka 和 franka_ros2 |
| 数据工具 | matplotlib、mcap-ros2-support、rosbag2_py，FR3 转换另需 pandas、tqdm、h5py，偏移量工具使用 tyro |

## 生成配置

```bash
source /opt/ros/humble/setup.bash
python3 tools/configure.py
```

从仓库根目录执行。按[设备说明](teleoperation.md)编辑生成的文件。普通 colcon 安装会复制配置，修改后需要重新构建并重新加载工作空间。

## UR5e

```bash
cd ur5e
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 pkg executables ur5e
```

## Franka

在新终端加载 Humble，再加载本机 franka_ros2 的安装环境。先用下列命令确认控制器依赖可见。

```bash
ros2 pkg prefix controller_interface
ros2 pkg prefix franka_msgs
ros2 pkg prefix franka_semantic_components
ros2 pkg prefix moveit_core
cd franka/ros2
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

仅调试 Python 包时，可将构建命令改为 `colcon build --packages-select franka_gello_state_publisher franka_gripper_manager`。这一步不会编译 FR3 C++ 控制器，也不验证运行期的消息依赖。保留默认的独立安装布局，状态发布器会从工作空间相对路径加载 `franka/gello`。

## 数据工具

```bash
python3 tools/read_ur5e_actual_joints.py --bag /path/to/record.mcap --topic /right/ur5e/actual_joints
python3 tools/read_ur5e_actual_joints.py --bag /path/to/record.mcap --topic /right/franka/joint_states_desired
python3 tools/plot_gripper_from_joints.py --file joints.json
```

前两条是不同平台的示例，任选其一。导出文件名固定为 `joints.json` 和 `joints.yaml`，请在不同目录中运行以免覆盖。绘图脚本要求消息同时包含实际值与期望值两组关节，适用于上面的 Franka 话题。SQLite 格式请指定与 metadata.yaml 同目录的 .db3 文件。仅处理来自可信来源的记录。
