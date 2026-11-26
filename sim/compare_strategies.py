"""在"逐位复刻固件 + 拟合对象"上比较上位机策略，输出指标表和 figs/compare_strategies.png。

运行（需要 numpy / matplotlib）：
    python compare_strategies.py
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from strategies import DEG, G_TRUE, PLANT, identify, metrics, simulate

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

bad = dict(PLANT, Fc=PLANT["Fc"] * 0.7, Fs=PLANT["Fs"] * 0.7, b_v=PLANT["b_v"] * 1.3)
cases = [
    ("① 现状：只给 P_ref + V_ff", dict(kind="normal", mode="vff")),
    ("② + 模型 PWM 前馈（模型准确）", dict(kind="normal", mode="ff")),
    ("③ 前馈有误差（摩擦-30% 反电势+30% 重力-15%）+ 上位机反馈", dict(
        kind="normal", mode="ff_fb", model=bad, gravity_hat=G_TRUE * 0.85, kp=0.25, ki=1.0)),
    ("④ 同③，反馈加大 8 倍：误差小了但速度抖", dict(
        kind="normal", mode="ff_fb", model=bad, gravity_hat=G_TRUE * 0.85, kp=2.0, ki=10.0)),
    ("⑤ 同③，换分析盒链路（250 Hz、6 ms，假设值）", dict(
        kind="normal", mode="ff_fb", model=bad, gravity_hat=G_TRUE * 0.85, kp=0.25, ki=1.0, link="usb")),
]
logs = [(title, simulate(**kw)) for title, kw in cases]

# 用③的回包数据辨识一次，再用辨识后的模型重跑
est = identify([logs[2][1]])
fc = (est["Fc_pos"] + est["Fc_neg"]) / 2
learned = dict(PLANT, Fc=fc, Fs=bad["Fs"] * fc / bad["Fc"], b_v=est["b_v"])
print("辨识结果：" + ", ".join(f"{k}={v:.4g}" for k, v in est.items()), "（真值 Fc=250 b_v=0.02 G=600）")
logs.append(("⑥ 用③的回包数据辨识一次后重跑", simulate("normal", "ff_fb", model=learned, gravity_hat=est["G"],
                                                   kp=0.8, ki=4.0, seed=11)))
logs.append(("⑦ 慢速（峰值约 9°/s）：现状", simulate("slow", "vff")))
logs.append(("⑧ 慢速：辨识后的前馈 + 反馈", simulate("slow", "ff_fb", model=learned, gravity_hat=est["G"],
                                               kp=0.8, ki=4.0, seed=12)))

fig, axes = plt.subplots(len(logs), 2, figsize=(15, 2.6 * len(logs)))
for row, (title, log) in enumerate(logs):
    mt = metrics(log)
    print(f"{title}: 运动中最大误差 {mt['err_max']:.2f}°, 终点误差 {mt['err_end']:.2f}°, 平台 {mt['plateaus']} 次, "
          f"速度误差 RMS {mt['speed_rms']:.1f} raw, 固件积分峰值 {mt['integ_max']:.0f}")
    ax = axes[row, 0]
    ax.plot(log["t"], log["ref"] / DEG, "k--", lw=1, label="期望")
    ax.plot(log["t"], log["th"] / DEG, lw=1.2, label="实际")
    ax.set_ylabel("角度 °"); ax.grid(alpha=0.3); ax.legend(fontsize=7, loc="upper right")
    ax.set_title(f"{title}\n最大误差 {mt['err_max']:.1f}°   平台 {mt['plateaus']} 次", fontsize=9)
    ax = axes[row, 1]
    ax.plot(log["t"], log["vref"] * 0.703, "k--", lw=1, label="期望速度")
    ax.plot(log["t"], log["w"] * 0.703, lw=0.8, label="实际速度")
    ax.set_ylabel("°/s"); ax.grid(alpha=0.3); ax.legend(fontsize=7, loc="upper left")
    ax2 = ax.twinx()
    ax2.plot(log["t"], log["I"], color="tab:red", lw=0.6, alpha=0.7, label="固件积分 I")
    ax2.plot(log["t"], log["tf"], color="tab:green", lw=0.6, alpha=0.7, label="PWM_ff")
    ax2.set_ylabel("PWM"); ax2.legend(fontsize=7, loc="upper right")
plt.tight_layout()
out = HERE / "figs" / "compare_strategies.png"
out.parent.mkdir(exist_ok=True)
plt.savefig(out, dpi=72)
print("图：", out)
