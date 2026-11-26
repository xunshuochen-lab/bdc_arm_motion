"""用复刻固件 + 拟合对象重放上一轮"目标 4096 阶跃"实测（PWM_ff=0），检验仿真可信度。

    python replay_step.py [实测 json]
实测 json 是固件调试时记录的阶跃响应（不随仓库发布），输出 figs/replay_step.png。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from fwsim import Firmware, Plant, run
from strategies import PLANT

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

default = HERE.parents[1] / "BDC_motor_C092_arm" / "MDK-ARM" / "debug_tools" / "arm_s4_candidate84_pos4096_r6.json"
path = Path(sys.argv[1]) if len(sys.argv) > 1 else default
data = json.loads(path.read_text(encoding="utf-8"))
s = data["samples"]
pos = np.array([x["position"] for x in s]); integ = np.array([x["integral"] for x in s])
th = np.array([x["t"] for x in s]); dt = (th[-1] - th[0]) / (len(s) - 1)   # 串口逐样本，约 1.42 ms
t_meas = np.arange(len(s)) * dt
kp, ki, KP, KD = data["gains"]

log = run(Firmware(kp, ki, KP, KD), Plant(**PLANT), lambda t, fb: (4096, 0, 0), 2.0)

fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
ax[0].plot(t_meas, pos, lw=1, label=f"实测 {path.stem}")
ax[0].plot(log["t"], log["pos"], lw=1, label="仿真")
ax[0].set_ylabel("位置 count"); ax[0].legend()
ax[1].plot(t_meas, integ, lw=1); ax[1].plot(log["t"], log["I"], lw=1); ax[1].set_ylabel("固件积分 I")
for a in ax:
    a.grid(alpha=0.3)
ax[0].set_xlim(0, 2.0)
fig.suptitle(f"目标 4096 阶跃重放（增益 {data['gains']}，对象 {PLANT}）", fontsize=9)
plt.tight_layout()
out = HERE / "figs" / "replay_step.png"
out.parent.mkdir(exist_ok=True)
plt.savefig(out, dpi=85)
print("图：", out)
