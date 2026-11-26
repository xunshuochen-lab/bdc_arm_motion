"""一个关节的“一卡一冲”模型（由 analysis/stick_slip 从实机记录拟合；说明见 docs/identification.md）。

单位：角度 °（离机械零点）、速度 °/s、输出 PWM（正 = 往角度正方向推）。

    走着：加速度 = a·( u − g − b·v − 方向·(Fc + A·exp(−|v|/ws)) )
    g = (往上走着时的输出 + 往下走着时的输出) / 2，Fc = 两者之差的一半；两个输出由 level_fn(角度) 给（随姿势变）
    A = 这一次脱开时多出来的静摩擦，脱开后保持不变，直到下一次停住
    停住：|u − g| ≤ Fc + gap(停了多久) 就不动；gap = gap_max·倍数·(1 − exp(−停了多久/tau_dwell))，
          每次停住倍数重新抽（对数正态，gap_sigma），刚停下时 gap = 0（马上又能走），停久了才咬死
    输出到力矩有 delay 秒的纯延迟；编码器读数带白噪声 noise_deg（标准差）。
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np


class StickSlipJoint:
    def __init__(self, th_deg, level_fn, a, b, ws, gap_up, gap_dn, tau_dwell=0.06, gap_sigma=0.3, delay=0.012,
                 noise_deg=0.107, seed=1, dt=1.0 / 3200.0):
        self.th, self.w = float(th_deg), 0.0
        self.level_fn = level_fn
        self.a, self.b, self.ws = a, b, ws
        self.gap_up, self.gap_dn, self.tau_dwell, self.gap_sigma = gap_up, gap_dn, tau_dwell, gap_sigma
        self.noise_deg = noise_deg
        self.rng = np.random.default_rng(seed)
        self.dt = dt
        self.u_hist = deque([0.0] * max(1, int(round(delay / dt))))
        self.stuck, self.dwell, self.mult, self.A = True, 10.0, 1.0, 0.0
        self.levels = level_fn(self.th)
        self.n_stick = 0

    def set_levels(self):
        """每个固件节拍调一次就够（姿势变化慢）。"""
        self.levels = self.level_fn(self.th)

    def step(self, u):
        self.u_hist.append(float(u))
        u = self.u_hist.popleft()
        lup, ldn = self.levels
        g, fc = 0.5 * (lup + ldn), 0.5 * (lup - ldn)
        drive = u - g
        dt = self.dt
        if self.stuck:
            self.dwell += dt
            grow = 1.0 - math.exp(-self.dwell / self.tau_dwell)
            gap = (self.gap_up if drive > 0 else self.gap_dn) * self.mult * grow
            if abs(drive) <= fc + gap:
                return
            self.stuck, self.A = False, gap
            self.w = math.copysign(0.5, drive)
        s = 1.0 if self.w > 0 else -1.0
        fr = s * (fc + self.A * math.exp(-abs(self.w) / self.ws))
        w_new = self.w + self.a * (drive - self.b * self.w - fr) * dt
        if w_new * self.w <= 0.0:                       # 速度过零：停住，从 0 开始算停了多久
            self.w, self.stuck, self.dwell = 0.0, True, 0.0
            self.mult = float(np.clip(self.rng.lognormal(0.0, self.gap_sigma), 0.4, 2.2))
            self.n_stick += 1
            return
        self.w = w_new
        self.th += self.w * dt

    def read_deg(self) -> float:
        return self.th + float(self.rng.normal(0.0, self.noise_deg))
