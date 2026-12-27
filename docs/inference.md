# UR5e WebSocket 协议

客户端在 `ur5e/src/websocket_client/config/config.yaml` 读取服务 URL、连接超时和发布频率。默认从 ROS 2 订阅压缩图像，三个话题分别为 `/head/color/image_raw/compressed`、`/left/color/image_raw/compressed`、`/right/color/image_raw/compressed`。如启用 `use_hardware_camera`，通过本机环境变量 `GELLO_CAMERA_H`、`GELLO_CAMERA_L`、`GELLO_CAMERA_R` 指定三个不同的 RealSense 序列号。

请求 JSON 含 `type="observation"`、`state` 和 `images`。图像键为 camera_h、camera_l 和 camera_r，值为 Base64 编码的 JPEG。缺帧时客户端可能补零，调试时请检查相机日志。

响应 JSON 含 `type="action"` 和 `action`，支持单个 26 维向量或 N×26 的动作序列。序列首帧立即处理，剩余帧进入队列。解码器拒绝空数组、维度错误及非有限值。

| Python 切片 | 状态与动作布局 |
| --- | --- |
| 0:6、6 | 左臂六关节、左夹爪 |
| 7:13、13 | 右臂六关节、右夹爪 |
| 14:20、20:26 | 左、右末端位姿 |

当前 UR5e 节点使用关节和夹爪字段执行动作，不使用返回向量最后 12 维控制末端。客户端发布每侧六个关节角和一个夹爪值。FR3 需要独立的七关节策略接口，不能直接复用此消息布局。
