from typing import Optional, Dict
import websocket
import json
import numpy as np
import cv2
import threading
import time


from .protocol import encode_image, decode_action


class WebsocketClient:
    def __init__(self, uri: str, connect_timeout: float = 5.0):
        self.uri = uri
        self.connect_timeout = float(connect_timeout)
        self.connection = None
        self.lock = threading.Lock()
        # 图像统计信息（用于调试）
        self.image_stats = {
            'camera_h': {'count': 0, 'last_update': 0, 'zero_count': 0},
            'camera_l': {'count': 0, 'last_update': 0, 'zero_count': 0},
            'camera_r': {'count': 0, 'last_update': 0, 'zero_count': 0}
        }
        self.step_count = 0
        self.log_freq = 50  # 每50步打印一次图像统计

    def connect(self) -> bool:
        """连接到WebSocket服务器"""
        try:
            # 如果已经连接，先关闭旧连接
            if self.connection is not None:
                try:
                    self.connection.close()
                except:
                    pass
                self.connection = None

            # 创建新的WebSocket连接
            self.connection = websocket.create_connection(self.uri, timeout=self.connect_timeout)
            print(f"成功连接到WebSocket服务器: {self.uri}")
            return True
        except websocket.WebSocketBadStatusException as e:
            print(f"WebSocket连接失败 - 服务器返回错误状态: {e}")
            self.connection = None
            return False
        except websocket.WebSocketAddressException as e:
            print(f"WebSocket连接失败 - 地址错误: {e}")
            self.connection = None
            return False
        except ConnectionRefusedError as e:
            print(f"WebSocket连接失败 - 连接被拒绝 (服务器可能未启动): {e}")
            self.connection = None
            return False
        except OSError as e:
            print(f"WebSocket连接失败 - 网络错误: {e}")
            self.connection = None
            return False
        except Exception as e:
            print(f"WebSocket连接失败 - 未知错误: {type(e).__name__}: {e}")
            self.connection = None
            return False

    def _is_zero_image(self, frame: np.ndarray) -> bool:
        """检查图像是否全为零（无效图像）"""
        if frame is None:
            return True
        if not isinstance(frame, np.ndarray):
            return True
        if frame.size == 0:
            return True
        # 检查是否所有像素值都接近0（允许小的数值误差）
        return np.allclose(frame, 0, atol=1)

    def send_observation(self, frames: Dict[str, np.ndarray], state: np.ndarray) -> bool:
        """发送观测数据到WebSocket服务器

        Args:
            frames: 图像字典，格式为 {"camera_h": RGB_array, ...}，RGB格式，uint8类型，形状(480, 640, 3)
            state: 26维状态向量，numpy数组

        Returns:
            bool: 成功返回True，失败返回False
        """
        if self.connection is None:
            return False
        try:
            with self.lock:
                current_time = time.time()
                # 确保图像格式正确（RGB, uint8）
                encoded_images = {}
                missing_cams = []
                zero_cams = []

                for cam in ['camera_h', 'camera_l', 'camera_r']:
                    frame = frames.get(cam)
                    try:
                        # 验证图像
                        if frame is None:
                            if self.step_count % self.log_freq == 0:
                                print(f"⚠️  警告: {cam} 图像为 None，使用零图像")
                            frame = np.zeros((480, 640, 3), dtype=np.uint8)
                            missing_cams.append(cam)

                        # 确保是numpy数组
                        elif not isinstance(frame, np.ndarray):
                            if self.step_count % self.log_freq == 0:
                                print(f"⚠️  警告: {cam} 图像不是numpy数组，使用零图像")
                            frame = np.zeros((480, 640, 3), dtype=np.uint8)
                            missing_cams.append(cam)

                        # 确保是3维数组
                        elif len(frame.shape) != 3:
                            if self.step_count % self.log_freq == 0:
                                print(f"⚠️  警告: {cam} 图像维度不正确 {frame.shape}，使用零图像")
                            frame = np.zeros((480, 640, 3), dtype=np.uint8)
                            missing_cams.append(cam)

                        # 确保有3个通道
                        elif frame.shape[2] != 3:
                            if self.step_count % self.log_freq == 0:
                                print(f"⚠️  警告: {cam} 图像通道数不正确 {frame.shape[2]}，使用零图像")
                            frame = np.zeros((480, 640, 3), dtype=np.uint8)
                            missing_cams.append(cam)

                        else:
                            # 检查图像是否全为零（无效图像）
                            if self._is_zero_image(frame):
                                if self.step_count % self.log_freq == 0:
                                    print(f"⚠️  警告: {cam} 图像全为零（无效图像）")
                                zero_cams.append(cam)
                                # 不替换为零图像，保持原样发送（让服务器知道图像无效）

                            # 确保是uint8类型
                            if frame.dtype != np.uint8:
                                frame = frame.astype(np.uint8)

                            # 确保尺寸正确
                            if frame.shape[:2] != (480, 640):
                                frame = cv2.resize(frame, (640, 480))

                            # 更新统计信息
                            self.image_stats[cam]['count'] += 1
                            self.image_stats[cam]['last_update'] = current_time
                            if self._is_zero_image(frame):
                                self.image_stats[cam]['zero_count'] += 1

                        encoded_images[cam] = encode_image(frame)

                    except Exception as e:
                        if self.step_count % self.log_freq == 0:
                            print(f"❌ 编码 {cam} 图像时出错: {e}，使用零图像")
                        # 使用零图像作为后备
                        zero_frame = np.zeros((480, 640, 3), dtype=np.uint8)
                        encoded_images[cam] = encode_image(zero_frame)
                        missing_cams.append(cam)

                # 打印图像统计信息（每 log_freq 步）
                if self.step_count % self.log_freq == 0:
                    print(f"\n📷 图像状态 (步骤 {self.step_count}):")
                    for cam in ['camera_h', 'camera_l', 'camera_r']:
                        stats = self.image_stats[cam]
                        age = current_time - stats['last_update'] if stats['last_update'] > 0 else float('inf')
                        zero_rate = (stats['zero_count'] / stats['count'] * 100) if stats['count'] > 0 else 0
                        status = "✓" if cam not in missing_cams and cam not in zero_cams else "✗"
                        print(f"  {status} {cam}: 接收{stats['count']}次, "
                              f"零图像率{zero_rate:.1f}%, "
                              f"最后更新{age:.2f}秒前")
                    if missing_cams:
                        print(f"  ⚠️  缺失图像: {missing_cams}")
                    if zero_cams:
                        print(f"  ⚠️  零图像: {zero_cams}")

                payload = {
                    "type": "observation",
                    "state": state.tolist(),
                    "images": encoded_images,
                }

                # 检查图像数据大小
                payload_size = len(json.dumps(payload))
                if self.step_count % self.log_freq == 0:
                    print(f"  📦 载荷大小: {payload_size / 1024:.2f} KB")

                self.connection.send(json.dumps(payload))
                self.step_count += 1
            return True
        except Exception as e:
            print(f"❌ 发送观测数据失败: {e}")
            import traceback
            traceback.print_exc()
            self.connection = None
            return False

    def receive_action(self) -> Optional[tuple[np.ndarray, int]]:
        """从WebSocket服务器接收动作数据

        Returns:
            (np.ndarray, int): 动作数据与chunk大小，如果连接失败返回None
        """
        if self.connection is None:
            return None
        try:
            with self.lock:
                # 设置合理的超时时间（推理可能需要几秒钟）
                self.connection.settimeout(10.0)
                response = self.connection.recv()
                if response:
                    action, chunk_size = decode_action(response)
                    return action, chunk_size
                return None
        except websocket.WebSocketTimeoutException:
            # 超时 - 服务器响应太慢，但不关闭连接，下次可以重试
            print(f"接收动作数据超时（服务器响应时间超过10秒，可能正在处理推理）")
            # 不设置 connection = None，保持连接以便重试
            return None
        except websocket.WebSocketConnectionClosedException:
            print(f"WebSocket连接已关闭")
            self.connection = None
            return None
        except Exception as e:
            print(f"接收动作数据失败: {type(e).__name__}: {e}")
            self.connection = None
            return None

    def disconnect(self):
        """断开连接"""
        if self.connection:
            try:
                with self.lock:
                    self.connection.close()
                print(f"已断开与WebSocket服务器的连接: {self.uri}")
            except Exception as e:
                print(f"断开连接时出错: {e}")
            finally:
                self.connection = None
