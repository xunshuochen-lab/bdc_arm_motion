"""仿真用的对象参数、轨迹、上位机策略、评价指标和辨识。

PLANT 由 4096 阶跃实测（肩俯仰新电机、输出轴空载、7.3 V）网格拟合得到，只用于定性比较；
重力 G 是假设值（模拟带载俯仰关节），真实值要在手臂上辨识。
"""
from __future__ import annotations

import math

import numpy as np

from fwsim import TICK, Firmware, Plant, min_jerk, run

PLANT = dict(a_u=4000.0, b_v=0.02, Fc=250.0, Fs=380.0, ws=1500.0, noise=8.0)
GAINS = (63220, 50000, 2000, 30000)          # 肩俯仰现用 kp, ki, KP, KD
DEG = 32768 / 360.0
G_TRUE = 600.0


def trajectory(kind):
    if kind == "normal":     # 0→60°（1.5 s），停 1 s，再回 0°（1.5 s）
        segs, t_end = [(0.3, 1.5, 0, 60), (2.8, 1.5, 60, 0)], 5.0
    else:                    # 慢速：0→20° 用 4 s（峰值约 9°/s），停 1 s，回 0°
        segs, t_end = [(0.3, 4.0, 0, 20), (5.3, 4.0, 20, 0)], 10.0

    def ref(t):
        p, v, a = 0.0, 0.0, 0.0
        for t0, T, p0, p1 in segs:
            if t >= t0:
                p, v, a = min_jerk(t, t0, T, p0 * DEG, p1 * DEG)
        return p, v, a
    return ref, t_end


class Host:
    """mode：vff = 只给 P_ref+V_ff；ff = 再加模型 PWM 前馈；ff_fb = 再加上位机位置 PI（经 PWM_ff 下发）。"""

    def __init__(self, ref, mode, model, gravity_hat, kp=0.25, ki=0.0):
        self.ref, self.mode, self.m, self.g = ref, mode, model, gravity_hat
        self.kp, self.ki = kp, ki
        self.last_angle = None
        self.pos = 0
        self.integ = 0.0
        self.last_t = None

    def __call__(self, t, fb):
        p, v, a = self.ref(t)
        p_ref, v_ff = int(round(p)), int(round(v / 64.0))
        if self.mode == "vff":
            return p_ref, v_ff, 0
        m = self.m
        speed_meas = 0.0
        if fb is not None:
            angle = fb[1]
            if self.last_angle is None:
                self.last_angle = angle
            self.pos += (angle - self.last_angle + 16384) % 32768 - 16384
            self.last_angle = angle
            speed_meas = fb[2] * 64.0
        # 摩擦前馈：按期望速度方向；实测还没动起来时按静摩擦给（起步补偿），动起来后降到动摩擦
        fric = 0.0
        if abs(v) > 50:
            stiction = (m["Fs"] - m["Fc"]) * math.exp(-abs(speed_meas) / m["ws"])
            fric = math.copysign(m["Fc"] + stiction, v) * min(1.0, abs(v) / 400.0)
        u = fric + m["b_v"] * v + a / m["a_u"] + self.g(p)
        if self.mode == "ff_fb" and fb is not None:
            e = p - self.pos
            dt = 0.0 if self.last_t is None else t - self.last_t
            self.integ = max(-300.0, min(300.0, self.integ + self.ki * e * dt))
            u += self.kp * e + self.integ
        self.last_t = t
        return p_ref, v_ff, int(max(-3000, min(3000, round(u))))


LINKS = {
    "fast": (TICK, 0.0003, 0.0016),     # Linux 主控：800 Hz，命令约 0.3 ms 到达，反馈年龄约 1.6 ms
    "usb": (0.004, 0.002, 0.006),     # 分析盒（假设值，待 bench 实测）：250 Hz，命令 2 ms，反馈 6 ms
}


def simulate(kind, mode, model=None, gravity_hat=G_TRUE, link="fast", seed=1, **host_kw):
    ref, t_end = trajectory(kind)
    plant = Plant(G=G_TRUE, g_phase=-math.pi / 2, seed=seed, **PLANT)   # g = G*sin(角度)，0° 竖直下垂
    host = Host(ref, mode, model or dict(PLANT),
                lambda p: gravity_hat * math.sin(p / DEG * math.pi / 180), **host_kw)
    period, cmd_lat, fb_age = LINKS[link]
    log = run(Firmware(*GAINS), plant, host, t_end, host_period=period, cmd_latency=cmd_lat, fb_age=fb_age)
    log["ref"] = np.array([ref(t)[0] for t in log["t"]])
    log["vref"] = np.array([ref(t)[1] for t in log["t"]]) / 64.0
    return log


def metrics(log):
    e = (log["ref"] - log["th"]) / DEG
    moving = np.abs(log["vref"]) > 3
    # 平台：期望速度 > 3 raw 时，实际速度低于期望 10% 并持续 ≥ 40 ms
    stall = moving & (np.abs(log["w"]) < 0.1 * np.abs(log["vref"]))
    plateaus, cur = 0, 0
    for s in stall:
        cur = cur + 1 if s else 0
        if cur == int(0.04 / TICK):
            plateaus += 1
    vr, w = log["vref"][moving], log["w"][moving]
    return dict(err_max=float(np.max(np.abs(e[moving]))), err_end=float(abs(e[-1])), plateaus=plateaus,
                speed_rms=float(np.sqrt(np.mean((w - vr) ** 2))), integ_max=float(np.max(np.abs(log["I"]))))


def identify(logs):
    """u = Fc+*[w>0] - Fc-*[w<0] + b_v*w + a/a_u + G*sin(角度)，只用运动段最小二乘。
    u 是固件实际输出的 PWM：实机上用回包里的 PI 误差、积分加上已发的 PWM_ff 按固件整数运算复原。"""
    rows, ys = [], []
    for log in logs:
        w = log["w"] * 64.0
        a = np.gradient(w, TICK)
        ang = np.radians(log["th"] / DEG)
        moving = np.abs(w) > 1500
        rows.append(np.column_stack([(w > 0)[moving].astype(float), -(w < 0)[moving].astype(float),
                                     w[moving], a[moving], np.sin(ang[moving])]))
        ys.append(log["pwm"][moving])
    c, *_ = np.linalg.lstsq(np.vstack(rows), np.concatenate(ys), rcond=None)
    return dict(Fc_pos=c[0], Fc_neg=c[1], b_v=c[2], inv_au=c[3], G=c[4])
