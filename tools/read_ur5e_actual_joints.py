#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
從 ROS2 bag 中讀取 JointState，輸出成 JSON / YAML。

- 如果 --bag 指向 .mcap 檔：使用 mcap_ros2 讀取
- 如果 --bag 指向 .db3 檔：使用 rosbag2_py (sqlite3) 讀取
"""

import argparse
import json
from pathlib import Path
from typing import List

from sensor_msgs.msg import JointState

try:
    from mcap_ros2.reader import read_ros2_messages
except ImportError:
    read_ros2_messages = None  # 只有讀 mcap 時才需要

try:
    import yaml  # 需要先 pip install pyyaml
except ImportError:
    yaml = None


# --------- 參數預設，可根據需要修改 ----------

# 預設：UR5e 的 MCAP 包
DEFAULT_TOPIC = "/right/ur5e/actual_joints"

# 輸出檔名
JSON_OUTPUT = "joints.json"
YAML_OUTPUT = "joints.yaml"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="從 ROS2 bag (MCAP 或 sqlite3) 中讀取 JointState 並輸出成 JSON/YAML。"
    )
    parser.add_argument(
        "--bag",
        type=str,
        required=True,
        help=f"bag 檔案路徑 (.mcap 或 .db3)",
    )
    parser.add_argument(
        "--topic",
        type=str,
        default=DEFAULT_TOPIC,
        help=f"要讀取的 JointState topic，預設: {DEFAULT_TOPIC}",
    )
    return parser.parse_args()


def read_from_mcap(bag_path: Path, topic: str) -> List[dict]:
    if read_ros2_messages is None:
        raise RuntimeError("未安裝 mcap-ros2-support，無法讀取 .mcap 檔。請先執行: pip install mcap-ros2-support")

    records: List[dict] = []

    with bag_path.open("rb") as f:
        # 簡單檢查 magic
        magic = f.read(8)
        f.seek(0)
        if magic.startswith(b"SQLite f"):
            raise RuntimeError(f"{bag_path} 看起來是 sqlite3 (.db3)，不是 MCAP。")

        for wrapped in read_ros2_messages(f, topics=[topic]):
            ros_msg: JointState = wrapped.ros_msg
            record = {
                "topic": wrapped.channel.topic,
                "log_time_ns": wrapped.log_time_ns,
                "publish_time_ns": wrapped.publish_time_ns,
                "stamp": {
                    "sec": ros_msg.header.stamp.sec,
                    "nanosec": ros_msg.header.stamp.nanosec,
                },
                "frame_id": ros_msg.header.frame_id,
                "name": list(ros_msg.name),
                "position": list(ros_msg.position),
                "velocity": list(ros_msg.velocity),
                "effort": list(ros_msg.effort),
            }
            records.append(record)

    return records


def read_from_db3(bag_path: Path, topic: str) -> List[dict]:
    """
    使用 rosbag2_py 直接讀 sqlite3 (.db3) bag。
    需要在 ROS2 環境中執行，並且已安裝 rosbag2_py。
    """
    try:
        import rclpy
        from rclpy.serialization import deserialize_message
        from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
    except ImportError as e:
        raise RuntimeError(
            "讀取 .db3 需要在 ROS2 環境下安裝 rosbag2_py 與 rclpy。"
        ) from e

    # bag_path 指向 .db3 檔，rosbag2 的 uri 是包含 metadata.yaml 的資料夾
    bag_dir = bag_path.parent

    storage_options = StorageOptions(
        uri=str(bag_dir),
        storage_id="sqlite3",
    )
    converter_options = ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )

    reader = SequentialReader()
    reader.open(storage_options, converter_options)

    records: List[dict] = []

    rclpy.init(args=None)
    try:
        while reader.has_next():
            topic_name, data, t = reader.read_next()
            if topic_name != topic:
                continue

            msg = deserialize_message(data, JointState)
            record = {
                "topic": topic_name,
                "log_time_ns": t,
                "publish_time_ns": t,  # sqlite bag 沒有單獨 publish_time，用 log_time 代替
                "stamp": {
                    "sec": msg.header.stamp.sec,
                    "nanosec": msg.header.stamp.nanosec,
                },
                "frame_id": msg.header.frame_id,
                "name": list(msg.name),
                "position": list(msg.position),
                "velocity": list(msg.velocity),
                "effort": list(msg.effort),
            }
            records.append(record)
    finally:
        rclpy.shutdown()

    return records


def main() -> None:
    args = parse_args()
    bag_path = Path(args.bag)

    if not bag_path.exists():
        raise FileNotFoundError(f"找不到檔案: {bag_path}")

    print(f"讀取 bag 檔案: {bag_path}")
    print(f"目標 topic: {args.topic}")

    if bag_path.suffix == ".mcap":
        records = read_from_mcap(bag_path, args.topic)
    elif bag_path.suffix == ".db3":
        records = read_from_db3(bag_path, args.topic)
    else:
        # 嘗試根據 magic 判斷
        with bag_path.open("rb") as f:
            magic = f.read(8)
        if magic.startswith(b"\x89MCAP"):
            records = read_from_mcap(bag_path, args.topic)
        elif magic.startswith(b"SQLite f"):
            records = read_from_db3(bag_path, args.topic)
        else:
            raise RuntimeError(f"無法判斷檔案格式: {bag_path}")

    print(f"共讀到 {len(records)} 筆 JointState 訊息。")

    # 存成 JSON
    with open(JSON_OUTPUT, "w", encoding="utf-8") as jf:
        json.dump(records, jf, ensure_ascii=False, indent=2)

    # 存成 YAML（如果有安裝 PyYAML）
    if yaml is not None:
        with open(YAML_OUTPUT, "w", encoding="utf-8") as yf:
            yaml.safe_dump(records, yf, allow_unicode=True, sort_keys=False)

    print(f"已輸出到 {JSON_OUTPUT}")
    if yaml is not None:
        print(f"已輸出到 {YAML_OUTPUT}")
    else:
        print("如需 YAML 輸出，請先安裝 PyYAML： pip install pyyaml")


if __name__ == "__main__":
    main()
