import base64
import json

import cv2
import numpy as np


def encode_image(frame: np.ndarray) -> str:
    """编码图像为Base64字符串
    输入frame应该是RGB格式的numpy数组 (H, W, 3)，uint8类型
    """
    # 验证输入
    if frame is None:
        raise ValueError("Frame is None")

    if not isinstance(frame, np.ndarray):
        raise ValueError(f"Frame must be numpy array, got {type(frame)}")

    # 确保是3维数组 (H, W, C)
    if len(frame.shape) != 3:
        raise ValueError(f"Frame must be 3D array (H, W, C), got shape {frame.shape}")

    # 确保有3个通道
    if frame.shape[2] != 3:
        raise ValueError(f"Frame must have 3 channels, got {frame.shape[2]} channels")

    # 确保是uint8类型
    if frame.dtype != np.uint8:
        frame = frame.astype(np.uint8)

    # 确保尺寸合理
    if frame.shape[0] == 0 or frame.shape[1] == 0:
        raise ValueError(f"Frame has invalid dimensions: {frame.shape}")

    # cv2.imencode 期望 BGR 格式，所以需要将 RGB 转换为 BGR
    try:
        frame_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    except cv2.error as e:
        raise ValueError(f"Failed to convert RGB to BGR: {e}, frame shape: {frame.shape}, dtype: {frame.dtype}")

    success, buf = cv2.imencode(".jpg", frame_bgr)
    if not success:
        raise RuntimeError("Failed to encode frame to JPEG")

    return base64.b64encode(buf).decode("ascii")


def decode_action(message: str) -> tuple[np.ndarray, int]:
    """解码动作消息，返回动作数组和chunk大小"""
    data = json.loads(message)
    if data.get("type") != "action":
        raise RuntimeError(f"Unexpected message type: {data.get('type')}")
    action_arr = np.asarray(data.get("action", []), dtype=np.float32)
    if action_arr.ndim == 1:
        chunk_size = 1
    elif action_arr.ndim == 2:
        chunk_size = int(data.get("chunk_size", action_arr.shape[0]))
    else:
        raise RuntimeError(f"Unsupported action array ndim: {action_arr.ndim}")
    if action_arr.size == 0 or action_arr.shape[-1] != 26:
        raise ValueError("Expected an action of shape (26,) or (N, 26)")
    if not np.all(np.isfinite(action_arr)):
        raise ValueError("Action contains non-finite values")
    return action_arr, chunk_size
