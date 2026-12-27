#!/usr/bin/env python3
import rclpy
import time
from typing import Dict, Optional
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from std_msgs.msg import Float32, Header
from sensor_msgs.msg import JointState
from franka_msgs.action import Move, Homing, Grasp

# 常量定义
GRASP_THRESHOLD = 0.01  # 米，小于此值使用 grasp
POSITION_ERROR_THRESHOLD = 0.001  # 米，位置误差阈值
GRASP_POST_DELAY = 0.2  # 秒，grasp 完成后的延迟
GRIPPER_SPEED = 1.0  # 夹爪速度（参考 old.py，使用最大速度提高响应速度）
GRASP_FORCE = 80.0  # grasp 时的力
MIN_INTERVAL_OPENING = 0.01  # 秒，打开时的最小命令间隔
MIN_INTERVAL_CLOSING = 0.02  # 秒，关闭时的最小命令间隔
RETRY_DELAY = 0.1  # 秒，失败后重试延迟
PERCENT_THRESHOLD = 0.999  # 百分比阈值，接近1.0时舍入

# 滞回判定阈值（参考 old.py）
HYSTERESIS_CLOSE_THRESHOLD = 0.30  # 百分比，小于此值视为关闭
HYSTERESIS_OPEN_THRESHOLD = 0.70  # 百分比，大于此值视为打开
RISING_EDGE_THRESHOLD = 0.60  # 百分比，上升沿检测阈值（避免重复打开命令）


class MultiArmGripperClient(Node):
    def __init__(self) -> None:
        super().__init__("gripper_client_multi")

        # 可配置命名空间（默认 left/right）
        self.declare_parameter("namespaces", ["left", "right"])
        namespaces_param = self.get_parameter("namespaces").get_parameter_value()
        namespaces = [str(x) for x in getattr(namespaces_param, "string_array_value", ["left", "right"])]
        if not namespaces:
            namespaces = ["left", "right"]

        # 可配置的夹爪状态发布频率（默认 100 Hz）
        self.declare_parameter("gripper_state_publish_rate", 100.0)
        publish_rate = self.get_parameter("gripper_state_publish_rate").get_parameter_value().double_value

        # 每臂状态容器
        self._arm_state: Dict[str, Dict[str, Optional[object]]] = {}

        for ns in namespaces:
            move_action_topic = f"/{ns}/franka_gripper/move"
            homing_action_topic = f"/{ns}/franka_gripper/homing"
            grasp_action_topic = f"/{ns}/franka_gripper/grasp"
            joint_states_topic = f"/{ns}/franka_gripper/joint_states"
            cmd_topic = f"/{ns}/gripper_client/target_gripper_width_percent"
            state_topic = f"/{ns}/franka/gripper_state"

            # 初始化每臂状态
            self._arm_state[ns] = {
                "move_client": ActionClient(self, Move, move_action_topic),
                "grasp_client": ActionClient(self, Grasp, grasp_action_topic),
                "max_width": 0.0,
                "prev_p": None,
                "have_baseline": False,
                "last_state": None,           # 'open' | 'close' | None (用于连续控制)
                "grasp_locked": False,
                "pending_action": None,
                "pending_goal_handle": None,    # 当前正在执行的 goal handle
                "startup_guard_until": self.get_clock().now() + Duration(seconds=int(1.0)),
                "last_gripper_percent": 0.0,   # 最新的夹爪百分比（当前位置）
                "last_joint_state": None,       # 最新的 joint_state 消息
                "last_command_time": None,      # 上次发送命令的时间（用于节流）
                "last_gello_gripper_state": 0.0,  # 最新的 gello 夹爪状态（百分比）
                "last_grasp_completion_time": None,  # grasp 完成的时间戳（避免立即 move 失败）
                "post_grasp_move_attempted": False,  # 标记是否已尝试 grasp 后的第一次 move
                "last_desired_state": None,  # 上次期望状态（'open' | 'close' | None），用于边沿触发
            }

            # homing 与最大开度读取（各臂独立）
            try:
                self._home_gripper(homing_action_topic)
            except RuntimeError as e:
                self.get_logger().error(f"[{ns}] Homing failed: {e}, continuing with other arms...")

            self._read_max_width(ns, joint_states_topic)

            # 创建每臂的状态发布者（使用 JointState 格式）
            self.get_logger().info(f"[{ns}] Creating gripper state publisher on {state_topic}...")
            self._arm_state[ns]["state_publisher"] = self.create_publisher(
                JointState, state_topic, 10
            )

            # 订阅各自命名空间的命令
            self.create_subscription(Float32, cmd_topic, lambda msg, arm=ns: self._on_cmd(arm, msg), 10)

            # 订阅joint_states以获取实时夹爪状态并发布
            self.create_subscription(
                JointState, joint_states_topic,
                lambda msg, arm=ns: self._joint_states_callback(arm, msg), 10
            )

            # 订阅 gello 夹爪状态话题
            gello_gripper_topic = f"/{ns}/gripper_client/target_gripper_width_percent"
            self.get_logger().info(f"[{ns}] Subscribing to gello gripper state: {gello_gripper_topic}")
            self.create_subscription(
                Float32, gello_gripper_topic,
                lambda msg, arm=ns: self._gello_gripper_state_callback(arm, msg), 10
            )

            # 等待 Move 服务器
            self.get_logger().info(f"[{ns}] Waiting for Move action server {move_action_topic}...")
            if not self._arm_state[ns]["move_client"].wait_for_server(timeout_sec=10.0):
                raise RuntimeError(f"[{ns}] Move action server not available in 10s: {move_action_topic}")

        self.get_logger().info("Multi-arm gripper client initialized for: " + ", ".join(namespaces))

        # 为每个命名空间创建定时器，定期发布夹爪状态
        timer_period = 1.0 / publish_rate  # 计算定时器周期
        for ns in namespaces:
            self.create_timer(
                timer_period,
                lambda ns=ns: self._publish_gripper_state_periodic(ns)
            )
            self.get_logger().info(f"[{ns}] Created periodic publisher for franka/gripper_state at {publish_rate} Hz")

    def _normalize_percent(self, value: float) -> float:
        """将百分比值归一化到 0.0-1.0 范围"""
        value = max(0.0, min(1.0, value))
        if value >= PERCENT_THRESHOLD:
            value = 1.0
        return value

    def _calculate_gripper_percent(self, width: float, max_width: float) -> float:
        """计算夹爪百分比"""
        if max_width > 0:
            return self._normalize_percent(width / max_width)
        return 0.0

    def _clear_pending_state(self, ns: str) -> None:
        """清理待处理状态"""
        st = self._arm_state[ns]
        st["pending_action"] = None
        st["pending_goal_handle"] = None

    def _home_gripper(self, homing_action_topic: str) -> None:
        self.get_logger().info("Starting gripper homing...")
        homing_client = ActionClient(self, Homing, homing_action_topic)

        self.get_logger().info(f"Waiting for homing action server {homing_action_topic}...")
        if not homing_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(
                f"Homing action server not available after 10.0 seconds!"
            )

        self.get_logger().info("Homing action server found!")
        goal_msg = Homing.Goal()
        future = homing_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if goal_handle is None:
            raise RuntimeError("Failed to get goal handle!")
        if not goal_handle.accepted:
            raise RuntimeError("Homing action rejected!")

        self.get_logger().info("Homing goal accepted, waiting for result...")
        result_future = goal_handle.get_result_async()

        # 设置超时并等待结果
        timeout_sec = 30.0  # homing可能需要更长时间
        start_time = time.time()
        while not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - start_time > timeout_sec:
                raise RuntimeError(f"Homing action timed out after {timeout_sec} seconds!")

        result_response = result_future.result()
        if result_response is None:
            raise RuntimeError("Failed to get homing result!")

        # 记录详细的结果信息用于调试
        self.get_logger().info(f"Homing result received. Status: {result_response.status}")
        if hasattr(result_response, 'result'):
            result = result_response.result
            self.get_logger().info(f"Homing result success: {getattr(result, 'success', 'N/A')}")
            if hasattr(result, 'error'):
                self.get_logger().info(f"Homing error message: {result.error}")
        else:
            self.get_logger().warn("Result response does not have 'result' attribute")
            self.get_logger().info(f"Result response attributes: {dir(result_response)}")

        time.sleep(2)

        # 检查结果
        if hasattr(result_response, 'result') and hasattr(result_response.result, 'success'):
            if result_response.result.success:
                self.get_logger().info("Gripper homing successful!")
            else:
                error_msg = getattr(result_response.result, 'error', 'Unknown error')
                raise RuntimeError(f"Gripper homing failed! Error: {error_msg}")
        else:
            # 如果没有success字段，检查状态码
            # ROS2 action status codes: 1=ACCEPTED, 2=EXECUTING, 3=CANCELING, 4=SUCCEEDED, 5=CANCELED, 6=ABORTED
            STATUS_SUCCEEDED = 4
            if result_response.status == STATUS_SUCCEEDED:
                self.get_logger().info("Gripper homing successful (by status)!")
            else:
                status_names = {1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING", 4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
                status_name = status_names.get(result_response.status, f"UNKNOWN({result_response.status})")
                raise RuntimeError(f"Gripper homing failed! Status: {status_name}")

    def _read_max_width(self, ns: str, joint_states_topic: str) -> None:
        self.get_logger().info(f"[{ns}] Reading max width from {joint_states_topic}...")
        future = rclpy.task.Future()

        def cb(msg):
            idx = 0
            self._arm_state[ns]["max_width"] = 2 * float(msg.position[idx])
            future.set_result(True)

        sub = self.create_subscription(JointState, joint_states_topic, cb, 10)
        rclpy.spin_until_future_complete(self, future)
        self.destroy_subscription(sub)
        self.get_logger().info(f"[{ns}] max_width = {self._arm_state[ns]['max_width']:.4f} m")

    def _on_cmd(self, ns: str, msg: Float32) -> None:
        """接收目标百分比命令并直接执行（连续控制）"""
        st = self._arm_state[ns]
        now = self.get_clock().now()
        p = float(msg.data)

        # 限制在有效范围内
        p = max(0.0, min(1.0, p))

        # if now < st["startup_guard_until"] and p <= 0.3:

        # 启动后 1 秒内，忽略所有命令（确保初始化完成）
        if now < st["startup_guard_until"]:
            return

        if not st["have_baseline"]:
            st["prev_p"] = p
            st["have_baseline"] = True
            self.get_logger().info(f"[{ns}] [baseline] first percent={p:.3f}, not acting")
            return

        # 滞回判定（参考 old.py）：使用阈值区间避免抖动
        desired_state = None
        if p <= HYSTERESIS_CLOSE_THRESHOLD:
            desired_state = 'close'
        elif p >= HYSTERESIS_OPEN_THRESHOLD:
            desired_state = 'open'
        else:
            # 中间区（30-70%）不切换，防抖
            st["prev_p"] = p
            return

        # 如果 grasp_locked，检查是否可以解锁
        if st.get("grasp_locked", False):
            if desired_state != "open":
                # 锁定状态下忽略非打开命令
                st["prev_p"] = p
                self.get_logger().debug(f"[{ns}] Grasp locked: ignoring {desired_state} command")
                return
            else:
                # 打开命令解锁
                st["grasp_locked"] = False
                st["last_grasp_completion_time"] = None
                st["post_grasp_move_attempted"] = False
                self.get_logger().debug(f"[{ns}] Grasp lock released: executing Move to open")
                # 直接执行打开，不做上升沿限制
                max_width_val = st.get("max_width", 0.08)
                if not isinstance(max_width_val, (int, float)) or max_width_val <= 0:
                    max_width_val = 0.08
                max_width_val = float(max_width_val)
                target_width = max_width_val  # 打开到最大宽度
                self._send_goal(ns, position=target_width, max_effort=0.0)
                st["last_desired_state"] = 'open'
                st["prev_p"] = p
                st["last_command_time"] = now.nanoseconds / 1e9
                return

        # 上升沿检测（参考 old.py）：只有从 <=0.6 → >=0.7 才算显式打开
        if desired_state == 'open':
            prev_p = st.get("prev_p")
            if prev_p is not None and prev_p > RISING_EDGE_THRESHOLD:
                # 一直在高位，不当作意图打开
                st["prev_p"] = p
                return

        # 边沿触发（参考 old.py）：同状态不重复发送命令
        last_desired_state = st.get("last_desired_state")
        if desired_state == last_desired_state:
            st["prev_p"] = p
            return

        # 计算目标宽度
        max_width_val = st.get("max_width", 0.08)
        if not isinstance(max_width_val, (int, float)) or max_width_val <= 0:
            max_width_val = 0.08
        max_width_val = float(max_width_val)

        # 根据期望状态确定目标宽度
        if desired_state == 'close':
            target_width = 0.0
        else:  # open
            target_width = max_width_val  # 打开到最大宽度

        # 如果当前有正在执行的命令，等待完成（避免取消导致 "Command aborted" 错误）
        pending_action = st.get("pending_action")
        if pending_action is not None:
            # 等待当前命令完成，避免取消导致的错误
            return

        # 发送命令（使用滞回判定和边沿触发）
        if desired_state == 'close':
            self._send_goal(ns, position=0.0, max_effort=GRASP_FORCE)
        else:  # open
            self._send_goal(ns, position=target_width, max_effort=0.0)

        # 记录发送时间和状态
        current_time = now.nanoseconds / 1e9
        st["last_command_time"] = current_time
        st["prev_p"] = p
        st["last_desired_state"] = desired_state  # 记录期望状态（用于边沿触发）

        # 更新状态
        st["last_state"] = desired_state

    def _send_goal(self, ns: str, position: float, max_effort: float = 20.0) -> None:
        """发送目标位置命令（连续控制）"""
        st = self._arm_state[ns]
        use_grasp = position < GRASP_THRESHOLD

        if use_grasp:
            client: ActionClient = st["grasp_client"]
            goal = Grasp.Goal()
            goal.width = 0.0
            goal.speed = GRIPPER_SPEED
            goal.force = max_effort
            goal.epsilon.inner = 0.001
            goal.epsilon.outer = 0.06
            action_type = "grasp"
        else:
            client: ActionClient = st["move_client"]
            goal = Move.Goal()
            goal.width = position
            # 如果是 grasp 后的第一次 move，使用稍慢的速度以提高成功率
            if not st.get("post_grasp_move_attempted", False):
                goal.speed = 0.5  # 使用中等速度，提高成功率
                st["post_grasp_move_attempted"] = True
                self.get_logger().debug(f"[{ns}] Using slower speed (0.5) for post-grasp move")
            else:
                goal.speed = GRIPPER_SPEED  # 后续使用正常速度
            action_type = "move"

        if not client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(f"[{ns}] {action_type.capitalize()} server unavailable")
            return

        fut = client.send_goal_async(goal)
        st["pending_action"] = action_type
        fut.add_done_callback(lambda future, arm=ns: self._on_goal_sent(arm, future))

    def _cancel_pending_action(self, ns: str) -> None:
        """取消正在执行的命令（已弃用，保留用于兼容性）"""
        # 注意：当前实现中不再使用取消机制，改为等待命令完成
        pass

    def _on_goal_sent(self, ns: str, future) -> None:
        st = self._arm_state[ns]
        try:
            handle = future.result()
            if not handle.accepted:
                self.get_logger().error(f"[{ns}] Goal rejected: status={handle.status}")
                self._clear_pending_state(ns)
                return
            st["pending_goal_handle"] = handle
            get_result_future = handle.get_result_async()
            get_result_future.add_done_callback(lambda fut, arm=ns: self._on_result(arm, fut))
        except Exception as e:
            self.get_logger().error(f"[{ns}] Error in _on_goal_sent: {e}")
            self._clear_pending_state(ns)

    def _on_result(self, ns: str, future) -> None:
        st = self._arm_state[ns]
        try:
            result_response = future.result()
            if result_response is None:
                self.get_logger().debug(f"[{ns}] Result response is None")
                self._clear_pending_state(ns)
                return

            result = result_response.result
            action = st.get("pending_action", None)

            if action is None:
                # 可能是之前被取消的命令的回调，静默处理
                return

            self.get_logger().info(f"[{ns}] Result({action}): {result}")

            if action == "grasp":
                if bool(getattr(result, "success", False)):
                    st["grasp_locked"] = True
                    st["last_state"] = "close"
                    # 记录 grasp 完成时间，用于避免立即 move 失败
                    current_time_sec = self.get_clock().now().nanoseconds / 1e9
                    st["last_grasp_completion_time"] = current_time_sec
                    self.get_logger().info(f"[{ns}] ✅ Grasp success → locked, state=close")
                else:
                    st["grasp_locked"] = False
                    self.get_logger().warn(f"[{ns}] ⚠️ Grasp failed → unlocked")
            elif action == "move":
                if bool(getattr(result, "success", False)):
                    st["grasp_locked"] = False
                    st["last_state"] = "open"
                    st["post_grasp_move_attempted"] = True  # 标记已成功完成第一次 move
                    self.get_logger().info(f"[{ns}] ✅ Move success → unlocked")
                else:
                    # Move 失败时清理状态，并设置短暂延迟避免立即重试
                    error_msg = getattr(result, 'error', '')
                    self.get_logger().warn(f"[{ns}] ⚠️ Move failed: {error_msg}")
                    # 清理状态
                    st["grasp_locked"] = False
                    self._clear_pending_state(ns)
                    # 如果是 grasp 后的第一次 move 失败，重置标记以便重试时仍使用较慢速度
                    if not st.get("post_grasp_move_attempted", True):
                        st["post_grasp_move_attempted"] = False
                        self.get_logger().debug(f"[{ns}] Reset post_grasp_move_attempted for retry with slower speed")
                    # 处理所有类型的错误，设置延迟后重试
                    # 检查是否是 grasp 后的第一次 move 失败，如果是则使用更长的延迟
                    current_time_sec = self.get_clock().now().nanoseconds / 1e9
                    last_grasp_time = st.get("last_grasp_completion_time")

                    # 根据错误类型和上下文确定重试延迟
                    if "TCP connection" in error_msg or "interrupted" in error_msg:
                        # TCP 连接中断，使用较长的延迟（500ms）等待连接恢复
                        retry_delay = 0.5
                        self.get_logger().warn(f"[{ns}] TCP connection issue detected, using longer retry delay")
                    elif "Command failed" in error_msg or "Command aborted" in error_msg or error_msg == "":
                        # 命令失败、中止或空错误，根据上下文确定延迟
                        if last_grasp_time is not None:
                            time_since_grasp = current_time_sec - last_grasp_time
                            # 如果是 grasp 后 1 秒内的失败，使用更长的延迟（300ms）
                            if time_since_grasp < 1.0:
                                retry_delay = 0.3
                            else:
                                retry_delay = GRASP_POST_DELAY
                        else:
                            retry_delay = GRASP_POST_DELAY
                    else:
                        # 其他未知错误，使用默认延迟
                        retry_delay = GRASP_POST_DELAY

                    st["last_command_time"] = current_time_sec - MIN_INTERVAL_OPENING + retry_delay
            else:
                self.get_logger().debug(f"[{ns}] ⚠️ Unknown pending action: {action}")
        except Exception as e:
            self.get_logger().error(f"[{ns}] Error in _on_result: {e}")
        finally:
            # 确保清理状态（只清理匹配的 action）
            if action is not None and st.get("pending_action") == action:
                self._clear_pending_state(ns)

    def _joint_states_callback(self, ns: str, msg: JointState) -> None:
        """订阅joint_states，计算夹爪百分比并保存（由定时器定期发布）"""
        if len(msg.position) == 0:
            return

        st = self._arm_state[ns]

        # 保存最新的 joint_state（用于定时器发布）
        st["last_joint_state"] = msg

        idx = 0
        current_width = 2 * float(msg.position[idx])
        max_width = st.get("max_width", 0.0)

        # 计算并保存百分比
        st["last_gripper_percent"] = self._calculate_gripper_percent(current_width, max_width)

    def _gello_gripper_state_callback(self, ns: str, msg: Float32) -> None:
        """订阅 gello 夹爪状态，保存最新的状态值"""
        st = self._arm_state[ns]
        st["last_gello_gripper_state"] = self._normalize_percent(float(msg.data))

    def _publish_gripper_state_periodic(self, ns: str) -> None:
        """定时器回调：定期发布夹爪状态（JointState 格式，position 为百分比 0.0-1.0）
        将两个对称关节合并为一个虚拟关节 fr3_gripper_joint
        """
        st = self._arm_state[ns]

        # 创建新的 JointState 消息
        state_msg = JointState()
        state_msg.header = Header()
        state_msg.header.stamp = self.get_clock().now().to_msg()

        # 获取最新的 joint_state
        last_joint_state = st.get("last_joint_state")
        if last_joint_state is not None and isinstance(last_joint_state, JointState):
            # 设置 frame_id
            state_msg.header.frame_id = last_joint_state.header.frame_id if last_joint_state.header.frame_id else ""

            # 计算百分比并转换 position 值（打开是1，关闭是0）
            if len(last_joint_state.position) > 0:
                idx = 0
                current_width = 2 * float(last_joint_state.position[idx])  # 总宽度 = 2 * 单侧关节位置
                max_width = st.get("max_width", 0.0)
                if isinstance(max_width, (int, float)) and max_width > 0:
                    st["last_gripper_percent"] = self._calculate_gripper_percent(current_width, max_width)
                    gripper_percent = st["last_gripper_percent"]

                    # 合并为一个虚拟关节，并添加 gello 夹爪状态
                    gello_gripper_state = st.get("last_gello_gripper_state", 0.0)
                    state_msg.name = ["fr3_gripper_joint", "fr3_exp_gripper_joint"]
                    state_msg.position = [gripper_percent, gello_gripper_state]
                    state_msg.velocity = [0.0, 0.0]
                    state_msg.effort = [0.0, 0.0]
                else:
                    # 如果 max_width 无效，使用原始位置值（仍然合并为一个关节，并添加 gello 夹爪状态）
                    state_msg.header.frame_id = last_joint_state.header.frame_id if last_joint_state.header.frame_id else ""
                    gello_gripper_state = st.get("last_gello_gripper_state", 0.0)
                    state_msg.name = ["fr3_gripper_joint", "fr3_exp_gripper_joint"]
                    if len(last_joint_state.position) > 0:
                        # 使用第一个关节的位置值
                        state_msg.position = [float(last_joint_state.position[0]), gello_gripper_state]
                    else:
                        state_msg.position = [0.0, gello_gripper_state]
                    state_msg.velocity = [0.0, 0.0]
                    state_msg.effort = [0.0, 0.0]
            else:
                # 没有位置数据，但添加 gello 夹爪状态
                state_msg.header.frame_id = ""
                gello_gripper_state = st.get("last_gello_gripper_state", 0.0)
                state_msg.name = ["fr3_gripper_joint", "fr3_exp_gripper_joint"]
                state_msg.position = [0.0, gello_gripper_state]
                state_msg.velocity = [0.0, 0.0]
                state_msg.effort = [0.0, 0.0]
        else:
            # 如果没有接收到 joint_state，创建一个默认的 JointState 消息，但包含 gello 夹爪状态
            state_msg.header.frame_id = ""
            gello_gripper_state = st.get("last_gello_gripper_state", 0.0)
            state_msg.name = ["fr3_gripper_joint", "fr3_exp_gripper_joint"]
            state_msg.position = [0.0, gello_gripper_state]
            state_msg.velocity = [0.0, 0.0]
            state_msg.effort = [0.0, 0.0]

        # 发布状态
        state_publisher = st.get("state_publisher")
        if state_publisher is not None:
            state_publisher.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MultiArmGripperClient()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
