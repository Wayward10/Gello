# GELLO · 双臂遥操作与策略执行

这份 ROS 2 工程支持两类机器人。双 UR5e 工作空间包含 GELLO 遥操作、DH AG95 夹爪和 WebSocket 策略客户端。Franka FR3 工作空间提供七轴关节控制器、GELLO 状态发布和夹爪管理。两套工作空间可以独立构建。

| 模块 | 从哪里开始 |
| --- | --- |
| 双 UR5e | [机器人节点](ur5e/src/ur5e/ur5e/ur5e_node.py) · [策略客户端](ur5e/src/websocket_client/websocket_client/websocket_client_node.py) |
| Franka FR3 | [增量控制器](franka/ros2/src/franka_fr3_arm_controllers/src/joint_incremental_controller.cpp) · [GELLO 状态发布](franka/ros2/src/franka_gello_state_publisher/franka_gello_state_publisher/gello_publisher.py) |
| 数据工具 | [关节导出](tools/read_ur5e_actual_joints.py) · [轨迹绘图](tools/plot_gripper_from_joints.py) · [FR3 数据处理](franka/scripts/) |

## 先在离线环境检查

以下命令从仓库根目录执行。离线测试只依赖 Python 3.10、NumPy、OpenCV 与 PyYAML，不连接机器人或策略服务器。

```bash
python3 tools/test_offline.py -v
python3 tools/configure.py
```

配置脚本从 7 份 `*.example.yaml` 模板创建本机 YAML。重复执行会保留已有设置。设备地址使用占位域名，标定数组留空，Franka 模板默认使用模拟硬件。请在本机配置里填写参数，保留公共模板中的占位值。

## 使用文档

1. [环境依赖与构建](docs/installation.md)
2. [设备配置与遥操作](docs/teleoperation.md)
3. [推理接口与动作格式](docs/inference.md)
4. [上游源码及许可说明](third_party/README.md)

仓库不包含模型权重、推理服务器、原始轨迹、编译产物或第三方仓库副本。发布前做了离线测试，未进行真机联调。请先在隔离环境检查话题、标定、关节顺序与控制模式。

## 提交修改

```bash
git status --short
git add -p
git diff --cached
git commit -m "Update GELLO integration"
git push
```

新文件需单独使用 `git add <路径>`。提交前请确认暂存区没有设备序列号、部署地址和采集数据。
