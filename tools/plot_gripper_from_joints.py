#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
從 actual_joints.json 中讀出所有關節的實際值與期望值，
假設 name 裡前一半是實際關節、後一半是 *_exp 關節，
在同一時間軸上畫出 7x1 子圖，一一對應。

使用方式：
    python plot_gripper_from_joints.py --file actual_joints.json
"""

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--file",
        type=str,
        default="actual_joints.json",
        help="JointState 資料的 JSON 檔路徑（預設: actual_joints.json）",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    json_path = Path(args.file)

    if not json_path.exists():
        raise FileNotFoundError(f"找不到檔案: {json_path}")

    print(f"讀取 {json_path} ...")
    with json_path.open("r", encoding="utf-8") as f:
        records = json.load(f)

    if not records:
        raise RuntimeError("JSON 檔案內沒有任何 JointState 資料。")

    # 以第一筆的 name 作為關節名稱來源
    first_names = records[0].get("name", [])
    if len(first_names) % 2 != 0:
        raise ValueError(
            f"name 長度不是偶數，無法一一對應實際與期望關節：len={len(first_names)}"
        )

    half = len(first_names) // 2
    actual_names = first_names[:half]
    exp_names = first_names[half:]

    if half != 7:
        print(f"注意：實際偵測到的關節對數為 {half}，將畫 {half}x1 子圖。")

    # 準備每個關節的 time / actual / exp 序列
    t_list: list[float] = []
    actual_series: list[list[float]] = [[] for _ in range(half)]
    exp_series: list[list[float]] = [[] for _ in range(half)]

    for rec in records:
        stamp = rec.get("stamp", {})
        sec = stamp.get("sec", 0)
        nsec = stamp.get("nanosec", 0)
        t = sec + nsec * 1e-9

        pos = rec.get("position", [])
        if len(pos) < 2 * half:
            # 這筆資料長度不夠，跳過
            continue

        t_list.append(t)
        for i in range(half):
            actual_series[i].append(pos[i])
            exp_series[i].append(pos[i + half])

    if not t_list:
        raise RuntimeError("沒有成功收集到任何一筆關節資料。")

    # 讓時間從 0 開始，所有子圖共用同一個時間座標
    t0 = t_list[0]
    t_list = [ti - t0 for ti in t_list]

    # 繪圖：half x 1 子圖（你這裡是 7x1）
    fig, axes = plt.subplots(half, 1, sharex=True, figsize=(10, 2 * half))

    # 當只有一個子圖時，axes 不是 list，所以統一轉成 list
    if half == 1:
        axes = [axes]

    for i in range(half):
        ax = axes[i]
        ax.plot(t_list, actual_series[i], label=actual_names[i], color="tab:blue")
        ax.plot(t_list, exp_series[i], label=exp_names[i], color="tab:orange")
        ax.set_ylabel(actual_names[i])
        ax.grid(True)
        ax.legend(loc="best", fontsize=8)

    axes[-1].set_xlabel("time since start [s]")
    fig.suptitle("Actual vs Expected Joint Positions")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
