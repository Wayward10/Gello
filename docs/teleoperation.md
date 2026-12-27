# 本地标定与控制模式

从根目录运行 `python3 tools/configure.py` 后，编辑各包 config 下与模板同名、去掉 `.example` 的文件。Git 会忽略这些本机配置。以下说明用于检查输入与控制链路，不会自动启动硬件。

## 双 UR5e

- 在 `ur5e/src/ur5e/config/ur5e_config.yaml` 设置两台设备的地址。每台机械臂的 `model_control` 设为 false 时订阅 GELLO，设为 true 时接收模型动作。模板沿用推理模式。
- 在 `ur5e/src/gello_device/config/gello_config.yaml` 填写串口文件名，启动文件自动加上 `/dev/`。每侧需要 6 个方向符号、6 个实测偏移量和 2 个夹爪端点，角度单位为弧度。
- DH 夹爪在 `ur5e/src/dh_gripper_driver/config/config.yaml` 使用完整串口路径。Dynamixel 驱动检查串口占用，默认连接失败时报错，不修改设备权限或结束其他进程。

## Franka FR3

- `franka/ros2/src/franka_gello_state_publisher/config/gello_config.yaml` 的顶层键须与串口路径最后一段一致。每侧需要 7 个方向符号、7 个实测偏移量和 2 个夹爪端点。
- `franka/ros2/src/franka_fr3_arm_controllers/config/franka.yaml` 默认启用模拟硬件，真实设备地址已移除。
- 在同目录的 `controllers.yaml` 核对通用、left 和 right 三处控制器配置。`control_mode` 支持 `teleop` 和 `inference`，模板为后者。控制器含回初始姿态的阶段，请先复核 home_angles、控制增益和输入话题。

| 输入 | UR5e | Franka |
| --- | --- | --- |
| GELLO | /left/gello/states | /left/gello/joint_states |
| 策略 | /left/websocket/action | /left/websocket/action |

右臂将 left 换为 right。两个平台的策略话题同名但关节含义不同，请分开 ROS 域或显式重映射。UR5e 消息中的第七个位置是夹爪值，FR3 将其当作第七个关节角。
