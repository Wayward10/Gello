import time
from threading import Event, Lock, Thread
from typing import Protocol, Sequence

import numpy as np
from dynamixel_sdk.group_sync_read import GroupSyncRead
from dynamixel_sdk.group_sync_write import GroupSyncWrite
from dynamixel_sdk.packet_handler import PacketHandler
from dynamixel_sdk.port_handler import PortHandler
from dynamixel_sdk.robotis_def import (
    COMM_SUCCESS,
    DXL_HIBYTE,
    DXL_HIWORD,
    DXL_LOBYTE,
    DXL_LOWORD,
)

# Constants
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_POSITION = 116
LEN_GOAL_POSITION = 4
ADDR_PRESENT_POSITION = 132
LEN_PRESENT_POSITION = 4
TORQUE_ENABLE = 1
TORQUE_DISABLE = 0


class DynamixelDriverProtocol(Protocol):
    def set_joints(self, joint_angles: Sequence[float]):
        """Set the joint angles for the Dynamixel servos.

        Args:
            joint_angles (Sequence[float]): A list of joint angles.
        """
        ...

    def torque_enabled(self) -> bool:
        """Check if torque is enabled for the Dynamixel servos.

        Returns:
            bool: True if torque is enabled, False if it is disabled.
        """
        ...

    def set_torque_mode(self, enable: bool):
        """Set the torque mode for the Dynamixel servos.

        Args:
            enable (bool): True to enable torque, False to disable.
        """
        ...

    def get_joints(self) -> np.ndarray:
        """Get the current joint angles in radians.

        Returns:
            np.ndarray: An array of joint angles.
        """
        ...

    def close(self):
        """Close the driver."""


class FakeDynamixelDriver(DynamixelDriverProtocol):
    def __init__(self, ids: Sequence[int]):
        self._ids = ids
        self._joint_angles = np.zeros(len(ids), dtype=int)
        self._torque_enabled = False

    def set_joints(self, joint_angles: Sequence[float]):
        if len(joint_angles) != len(self._ids):
            raise ValueError(
                "The length of joint_angles must match the number of servos"
            )
        if not self._torque_enabled:
            raise RuntimeError("Torque must be enabled to set joint angles")
        self._joint_angles = np.array(joint_angles)

    def torque_enabled(self) -> bool:
        return self._torque_enabled

    def set_torque_mode(self, enable: bool):
        self._torque_enabled = enable

    def get_joints(self) -> np.ndarray:
        return self._joint_angles.copy()

    def close(self):
        pass


class DynamixelDriver(DynamixelDriverProtocol):
    def __init__(
        self, ids: Sequence[int], port: str = "/dev/GELLO_RIGHT", baudrate: int = 57600
    ):
        """Initialize the DynamixelDriver class.

        Args:
            ids (Sequence[int]): A list of IDs for the Dynamixel servos.
            port (str): The USB port to connect to the arm.
            baudrate (int): The baudrate for communication.
        """
        self._ids = ids
        # 初始化为零数组，避免 get_joints() 等待
        self._joint_angles = np.zeros(len(ids), dtype=int)
        self._lock = Lock()
        self._read_error_count = 0
        self._max_read_errors = 100  # 连续错误次数阈值
        self._read_success = False  # 标记是否成功读取过

        # Initialize the port handler, packet handler, and group sync read/write
        self._portHandler = PortHandler(port)
        self._packetHandler = PacketHandler(2.0)
        self._groupSyncRead = GroupSyncRead(
            self._portHandler,
            self._packetHandler,
            ADDR_PRESENT_POSITION,
            LEN_PRESENT_POSITION,
        )
        self._groupSyncWrite = GroupSyncWrite(
            self._portHandler,
            self._packetHandler,
            ADDR_GOAL_POSITION,
            LEN_GOAL_POSITION,
        )

        # Open the port and set the baudrate
        if not self._portHandler.openPort():
            raise RuntimeError("Failed to open the port")

        if not self._portHandler.setBaudRate(baudrate):
            raise RuntimeError(f"Failed to change the baudrate, {baudrate}")

        # Add parameters for each Dynamixel servo to the group sync read
        for dxl_id in self._ids:
            if not self._groupSyncRead.addParam(dxl_id):
                raise RuntimeError(
                    f"Failed to add parameter for Dynamixel with ID {dxl_id}"
                )

        # Disable torque for each Dynamixel servo
        self._torque_enabled = False
        try:
            self.set_torque_mode(self._torque_enabled)
        except Exception as e:
            print(f"port: {port}, {e}")

        self._stop_thread = Event()
        self._start_reading_thread()

    def set_joints(self, joint_angles: Sequence[float]):
        if len(joint_angles) != len(self._ids):
            raise ValueError(
                "The length of joint_angles must match the number of servos"
            )
        if not self._torque_enabled:
            raise RuntimeError("Torque must be enabled to set joint angles")

        for dxl_id, angle in zip(self._ids, joint_angles):
            # Convert the angle to the appropriate value for the servo
            position_value = int(angle * 2048 / np.pi)

            # Allocate goal position value into byte array
            param_goal_position = [
                DXL_LOBYTE(DXL_LOWORD(position_value)),
                DXL_HIBYTE(DXL_LOWORD(position_value)),
                DXL_LOBYTE(DXL_HIWORD(position_value)),
                DXL_HIBYTE(DXL_HIWORD(position_value)),
            ]

            # Add goal position value to the Syncwrite parameter storage
            dxl_addparam_result = self._groupSyncWrite.addParam(
                dxl_id, param_goal_position
            )
            if not dxl_addparam_result:
                raise RuntimeError(
                    f"Failed to set joint angle for Dynamixel with ID {dxl_id}"
                )

        # Syncwrite goal position
        dxl_comm_result = self._groupSyncWrite.txPacket()
        if dxl_comm_result != COMM_SUCCESS:
            raise RuntimeError("Failed to syncwrite goal position")

        # Clear syncwrite parameter storage
        self._groupSyncWrite.clearParam()

    def torque_enabled(self) -> bool:
        return self._torque_enabled

    def set_torque_mode(self, enable: bool):
        torque_value = TORQUE_ENABLE if enable else TORQUE_DISABLE
        with self._lock:
            for dxl_id in self._ids:
                dxl_comm_result, dxl_error = self._packetHandler.write1ByteTxRx(
                    self._portHandler, dxl_id, ADDR_TORQUE_ENABLE, torque_value
                )
                if dxl_comm_result != COMM_SUCCESS or dxl_error != 0:
                    print(dxl_comm_result)
                    print(dxl_error)
                    raise RuntimeError(
                        f"Failed to set torque mode for Dynamixel with ID {dxl_id}"
                    )

        self._torque_enabled = enable

    def _start_reading_thread(self):
        self._reading_thread = Thread(target=self._read_joint_angles)
        self._reading_thread.daemon = True
        self._reading_thread.start()

    def _read_joint_angles(self):
        # Continuously read joint angles and update the joint_angles array
        consecutive_errors = 0
        sleep_interval = 0.001  # 初始睡眠间隔 1ms

        retry_counter = 0  # 用于在错误过多时控制重试频率

        while not self._stop_thread.is_set():
            time.sleep(sleep_interval)

            # 如果错误过多，跳过串口调用，直接睡眠更长时间以减少 CPU 占用
            with self._lock:
                current_error_count = self._read_error_count

            if current_error_count > self._max_read_errors:
                # 错误过多时，大幅增加睡眠间隔，避免频繁尝试
                sleep_interval = 1.0  # 增加到 1 秒
                # 每 10 秒尝试一次（而不是完全停止），看看是否恢复
                retry_counter += 1
                if retry_counter % 10 != 0:
                    continue
                # 每 10 秒尝试一次读取
                retry_counter = 0  # 重置计数器

            # 尝试读取，不持有锁以减少锁竞争
            _joint_angles = np.zeros(len(self._ids), dtype=int)
            dxl_comm_result = self._groupSyncRead.txRxPacket()

            if dxl_comm_result != COMM_SUCCESS:
                consecutive_errors += 1
                # 更激进的睡眠间隔增长策略
                if consecutive_errors <= 10:
                    sleep_interval = 0.001  # 前 10 次错误保持 1ms
                elif consecutive_errors <= 50:
                    sleep_interval = 0.01   # 10-50 次错误增加到 10ms
                elif consecutive_errors <= 100:
                    sleep_interval = 0.05   # 50-100 次错误增加到 50ms
                else:
                    sleep_interval = 0.1   # 超过 100 次错误增加到 100ms

                # 更新错误计数（需要锁）
                with self._lock:
                    self._read_error_count = consecutive_errors

                # 每 100 次错误打印一次警告，避免日志刷屏
                if consecutive_errors % 100 == 0:
                    print(f"warning, comm failed (consecutive errors: {consecutive_errors}): {dxl_comm_result}")
                # 即使通信失败，也保持当前的 _joint_angles（不更新），避免频繁更新
                continue

            # 通信成功，重置错误计数和睡眠间隔
            consecutive_errors = 0
            sleep_interval = 0.001

            read_success = True
            for i, dxl_id in enumerate(self._ids):
                if self._groupSyncRead.isAvailable(
                    dxl_id, ADDR_PRESENT_POSITION, LEN_PRESENT_POSITION
                ):
                    angle = self._groupSyncRead.getData(
                        dxl_id, ADDR_PRESENT_POSITION, LEN_PRESENT_POSITION
                    )
                    angle = np.int32(np.uint32(angle))
                    _joint_angles[i] = angle
                else:
                    read_success = False
                    break

            # 只在成功读取时更新 _joint_angles（需要锁）
            if read_success:
                with self._lock:
                    self._joint_angles = _joint_angles
                    self._read_error_count = 0
                    self._read_success = True
            else:
                # 如果部分关节读取失败，不更新 _joint_angles，但也不抛出异常
                consecutive_errors += 1
                with self._lock:
                    self._read_error_count = consecutive_errors
            # self._groupSyncRead.clearParam() # TODO what does this do? should i add it

    def get_joints(self) -> np.ndarray:
        # Return a copy of the joint_angles array to avoid race conditions
        # 由于 _joint_angles 已初始化为零数组，不需要等待
        # 检查是否有读取错误，如果错误过多，直接返回零数组，避免不必要的计算
        if self._read_error_count > self._max_read_errors:
            # 返回预计算的零数组（避免每次创建新数组）
            return np.zeros(len(self._ids), dtype=np.float64)

        # 直接返回当前值（可能是零数组或上次成功读取的值）
        # 使用锁保护读取，避免竞争条件
        with self._lock:
            _j = self._joint_angles.copy()
        return _j / 2048.0 * np.pi

    def close(self):
        self._stop_thread.set()
        self._reading_thread.join()
        self._portHandler.closePort()
