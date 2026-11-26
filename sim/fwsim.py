"""固件逐位复刻（DC_Motor_ctrl.c / pid_T.c / pll_q15.c / position_q15.c，单电机）+ 简化电机对象 + 上位机。

对象（输出轴 count 为单位，u 为 PWM 计数）：
    dw/dt = a_u * (u - g(th) - b_v*w - F(w))，F 为 Stribeck 摩擦（静摩擦 Fs，动摩擦 Fc）；u=0 时按刹车（=0 电压）处理。
"""
from __future__ import annotations
import math
import numpy as np

TICK = 1.0 / 800.0


def i32(x: int) -> int:
    return ((int(x) + (1 << 31)) % (1 << 32)) - (1 << 31)


def i16(x: int) -> int:
    return ((int(x) + (1 << 15)) % (1 << 16)) - (1 << 15)


def sat16(x: int) -> int:
    return max(-32768, min(32767, int(x)))


def mulq15(a: int, b: int) -> int:
    p = a * b
    r = (p + 16384) >> 15 if p >= 0 else -(((-p) + 16384) >> 15)
    return sat16(r)


class Firmware:
    """单个电机的 800 Hz 控制，整数运算与 C 代码一致（int16 截断、死区清积分、10000 哨兵）。
    速度环按 2026-10-14 12:01 版 pid_T.c：int64 乘法、输出饱和到 int16；legacy_int32=True 复刻之前会溢出变号的版本
    （回放 10-14 之前的记录用）。"""

    def __init__(self, kp, ki, KP, KD, limit=5800, pll_kp=20480, pll_ki=250, legacy_int32=False):
        self.kp, self.ki, self.KP, self.KD, self.limit = kp, ki, KP, KD, limit
        self.pll_kp, self.pll_ki = pll_kp, pll_ki
        self.legacy_int32 = legacy_int32
        self.overflows = 0                      # error*kp 超出 int32 的次数（只有旧版固件会因此变号）
        self.active = False
        self.p_ref = self.v_ff = self.tf = 0
        self.angle_est = self.speed = self.pll_int = 0
        self.last_angle = 0
        self.pos = 0
        self.I = 0
        self.err = 0
        self.last_e = 0
        self.pwm = 0

    def command(self, p_ref, v_ff, tf):
        self.p_ref, self.v_ff, self.tf = int(p_ref), int(v_ff), int(tf)
        self.active = True

    def tick(self, angle: int) -> int:
        if not self.active:                     # STOP：每拍复位 PLL/位置/积分，刹车
            self.angle_est, self.speed, self.pll_int = angle, 0, 0
            self.last_angle, self.pos, self.I = angle, 0, 0
            self.pwm = 0
            return 0
        d = angle - self.last_angle
        if d > 16384:
            d -= 32768
        elif d < -16384:
            d += 32768
        self.pos += d
        self.last_angle = angle
        # PLL_Q15_Update
        e = angle - self.angle_est
        if e > 16384:
            e -= 32768
        elif e < -16384:
            e += 32768
        self.pll_int = sat16(self.pll_int + mulq15(self.pll_ki, e))
        self.speed = sat16(mulq15(self.pll_kp, e) + self.pll_int)
        nxt = self.angle_est + mulq15(2621, self.speed)
        if nxt >= 32768:
            nxt -= 32768
        elif nxt < 0:
            nxt += 32768
        self.angle_est = nxt
        # BDC_motor_PI_SPEED（motor 0）
        pe = self.p_ref - self.pos
        if -100 < pe < 100 and -100 < self.speed < 100:
            pe = 0
            self.I = 0
        if self.v_ff == 10000:
            self.v_ff = 0
            self.I = 0
        pe = i32(pe * self.KP) >> 15
        sp = i16(pe + (i32((pe - self.last_e) * self.KD) >> 15) + self.v_ff)
        self.last_e = pe
        sp = max(-1200, min(1200, sp))
        err = sp - self.speed
        self.err = err
        if abs(err * self.kp) >= (1 << 31):
            self.overflows += 1
        if self.legacy_int32:
            self.I += i32(err * self.ki) >> 20
            self.I = max(-self.limit, min(self.limit, self.I))
            out = i16((i32(err * self.kp) >> 20) + self.I)
        else:
            self.I += (err * self.ki) >> 20     # >> 向下取整：ki=20000 时正误差 <53 不积分，负误差至少 -1
            self.I = max(-self.limit, min(self.limit, self.I))
            out = sat16(((err * self.kp) >> 20) + self.I)
        crr = out + self.tf
        pwm = max(-6001, min(5999, crr))
        self.pwm = max(-5999, pwm)
        return self.pwm


class Plant:
    def __init__(self, a_u=1357.0, b_v=0.00403, Fc=416.0, Fs=520.0, ws=800.0, G=0.0, g_phase=0.0,
                 th0=10000.0, noise=8.0, seed=1, load_fn=None, tau_u=0.0, delay=0.0):
        """load_fn(相对起点的 count) -> 负载 PWM（给出时代替 G/g_phase）；tau_u：PWM→力矩的一阶滞后（s）；
        delay：PWM→力矩的纯延迟（s）。"""
        self.a_u, self.b_v, self.Fc, self.Fs, self.ws = a_u, b_v, Fc, Fs, ws
        self.G, self.g_phase = G, g_phase
        self.load_fn, self.tau_u, self.delay = load_fn, tau_u, delay
        self.u_eff = 0.0
        self.u_hist = []
        self.th0 = th0
        self.th, self.w, self.stuck = th0, 0.0, True
        self.noise = noise
        self.rng = np.random.default_rng(seed)

    def gravity(self, th):
        if self.load_fn is not None:
            return self.load_fn(th - self.th0)
        # 以起点为 0°，g = G*cos(关节角 + g_phase)；正值阻碍正向运动
        ang = (th - self.th0) * 2 * math.pi / 32768 + self.g_phase
        return self.G * math.cos(ang)

    def step(self, u, dt):
        if self.delay > 0:
            self.u_hist.append(u)
            n = int(round(self.delay / dt))
            u = self.u_hist[0] if len(self.u_hist) > n else 0.0
            if len(self.u_hist) > n:
                self.u_hist.pop(0)
        if self.tau_u > 0:
            self.u_eff += (u - self.u_eff) * min(1.0, dt / self.tau_u)
            u = self.u_eff
        drive = u - self.gravity(self.th)
        if self.stuck:
            if abs(drive) <= self.Fs:
                return
            self.stuck = False
        direction = math.copysign(1.0, self.w) if self.w != 0 else math.copysign(1.0, drive)
        fr = direction * (self.Fc + (self.Fs - self.Fc) * math.exp(-abs(self.w) / self.ws))
        acc = self.a_u * (drive - self.b_v * self.w - fr)
        w_new = self.w + acc * dt
        if self.w != 0 and (w_new > 0) != (self.w > 0) and abs(drive) <= self.Fs:
            self.w, self.stuck = 0.0, True
        else:
            self.w = w_new
        self.th += self.w * dt

    def angle_raw(self) -> int:
        return int(round(self.th + self.rng.normal(0.0, self.noise))) % 32768


def min_jerk(t, t0, T, p0, p1):
    if t <= t0:
        return p0, 0.0, 0.0
    if t >= t0 + T:
        return p1, 0.0, 0.0
    r = (t - t0) / T
    D = p1 - p0
    p = p0 + D * (10 * r**3 - 15 * r**4 + 6 * r**5)
    v = D / T * (30 * r**2 - 60 * r**3 + 30 * r**4)
    a = D / T**2 * (60 * r - 180 * r**2 + 120 * r**3)
    return p, v, a


def run(fw: Firmware, plant: Plant, host, t_end, host_period=TICK, cmd_latency=0.0003,
        fb_age=0.0015, substeps=16):
    """host(t, fb) -> (P_ref, V_ff, PWM_ff)；fb 为 fb_age 之前的 MCU 快照。"""
    n_ticks = int(t_end / TICK)
    log = {k: [] for k in ("t", "th", "w", "pwm", "I", "err", "pos", "speed", "p_ref", "v_ff", "tf")}
    snapshots = []          # (t, angle, speed, err, I)
    pending = []            # (到达时间, cmd)
    next_host = 0.0
    sub_dt = TICK / substeps
    for k in range(n_ticks):
        t = k * TICK
        while next_host <= t + 1e-12:
            fb = None
            for s in reversed(snapshots):
                if s[0] <= next_host - fb_age:
                    fb = s
                    break
            pending.append((next_host + cmd_latency, host(next_host, fb)))
            next_host += host_period
        while pending and pending[0][0] <= t:
            fw.command(*pending.pop(0)[1])
        angle = plant.angle_raw()
        u = fw.tick(angle)
        snapshots.append((t, angle, fw.speed, fw.err, fw.I))
        if len(snapshots) > 400:
            snapshots = snapshots[-200:]
        for _ in range(substeps):
            plant.step(u, sub_dt)
        log["t"].append(t); log["th"].append(plant.th - plant.th0); log["w"].append(plant.w / 64.0)
        log["pwm"].append(u); log["I"].append(fw.I); log["err"].append(fw.err)
        log["pos"].append(fw.pos); log["speed"].append(fw.speed)
        log["p_ref"].append(fw.p_ref); log["v_ff"].append(fw.v_ff); log["tf"].append(fw.tf)
    return {k: np.array(v, float) for k, v in log.items()}
