"""从机器人 URDF（环境变量 ARM_URDF 指定）读左臂运动学链，按关节角算各关节轴、各连杆方向在世界坐标里的指向（X 前、Y 左、Z 上）。"""
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np

URDF = Path(os.environ.get("ARM_URDF", "robot.urdf"))      # 机器人模型不随仓库发布，自己指定
CHAIN = ["L_shoulder_pitch", "L_shoulder_roll", "L_shoulder_yaw", "L_elbow", "L_forearm_roll", "L_wrist_pitch"]


def rot(axis, ang):
    a = np.asarray(axis, float); a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def rpy(r, p, y):
    return rot([0, 0, 1], y) @ rot([0, 1, 0], p) @ rot([1, 0, 0], r)


def load_chain():
    root = ET.parse(URDF).getroot()
    js = {j.get("name"): j for j in root.findall("joint")}
    out = []
    for n in CHAIN:
        j = js[n]
        o = j.find("origin")
        xyz = np.array([float(v) for v in o.get("xyz").split()]) if o is not None else np.zeros(3)
        r = [float(v) for v in o.get("rpy").split()] if o is not None and o.get("rpy") else [0, 0, 0]
        ax = np.array([float(v) for v in j.find("axis").get("xyz").split()])
        out.append((n, xyz, rpy(*r), ax / np.linalg.norm(ax)))
    return out


def fk(q: dict):
    """q：{关节名: rad}。返回 {关节名: (原点, 世界轴向)}，以及每个关节坐标系的旋转。"""
    R, p = np.eye(3), np.zeros(3)
    res = {}
    for n, xyz, R0, ax in load_chain():
        p = p + R @ xyz
        R = R @ R0
        res[n] = (p.copy(), R @ ax)
        R = R @ rot(ax, q.get(n, 0.0))
    return res


if __name__ == "__main__":
    bench = {"L_shoulder_pitch": -0.0641, "L_shoulder_roll": 0.961, "L_shoulder_yaw": -1.4,
             "L_elbow": 0.0, "L_forearm_roll": -1.33}
    for name, q in (("URDF 零位", {}), ("台架零位（图四左手）", bench)):
        r = fk(q)
        print(name)
        for n in CHAIN:
            print(f"  {n:18s} 原点 {np.round(r[n][0], 4)}  轴向 {np.round(r[n][1], 3)}")
        ua = r["L_elbow"][0] - r["L_shoulder_yaw"][0]; fa = r["L_wrist_pitch"][0] - r["L_elbow"][0]
        print(f"  大臂方向 {np.round(ua / np.linalg.norm(ua), 3)}  小臂方向 {np.round(fa / np.linalg.norm(fa), 3)}")
