"""胸前乱动：两只手在胸前各自随机比划的连续轨迹编排（坐着）。

每个关节在“胸前”范围里各自随机挑目标和时间（两只手、各关节互不同步），用单调三次插值连起来（不冲过目标，
只在折返处停）。开头先弯肘到 25°、再抬肩滚转、再弯肘进到胸前，结尾反过来（不出贴腿姿势；肘伸直时肩滚转一动小臂会在齿轮间隙里弹）。整段每 0.05 s 用坐姿
仿真查外壳间距（≥ --clear mm，垂手时本来就近的不算）、按实机规则查贴腿 / 大臂负载 / 第四只肘负载；
不过就换一组随机数重来。过了以后写成动作数据格式的 CSV，再交给 csv_to_show.py --traj（限速、限加速度、
第二只肩俯仰换成读数）。

    python chest_random.py --seed 1                  # → ../shows/sim/chest_1.csv、chest_1_traj.json、hw/chest_1_traj_map.json
    python chest_random.py --seed 2 --duration 30 --tempo 1.3
    python chest_random.py --seed 1 --big            # 大幅度、更快、快慢段交替 → chest_big_1…
    python chest_random.py --seed 1 --big --slow     # 偏慢版（慢段 × 0.7、快段 × 1.5、没有速度下限）→ chest_big_slow_1…

范围（实机角度）：肩滚转往前；第二只肩俯仰 15～28、第四只肩俯仰固定 18（第四只肩滚转超过 30° 时
肩俯仰不能动）；肘 第二只 90～106、第四只 90～108；肩滚转 30～40；大臂 第二只 −15～+5（到 −30
就顶住）、第四只 −35～−10；小臂 ±40。两只肘的负载系数在乱动段 ≤ 0.85（--kmax；小臂往上斜，不在接近水平的地方往上抬）。

--big：肩滚转 25～55、第二只肩俯仰 15～40、肘 70～108（肘 ≥ 122 − 肩滚转，负载系数不超过 --kmax）、大臂 第二只 −18～+20、
第四只 −35～+25、小臂 ±60；平均速度上限约 1.3 倍；乱动段分成 2.5～4.5 s 一段，慢段 × 1.0、快段 × 1.6 交替（--vary），每一下的平均速度不低于
肩滚转 35、肩俯仰 25、肘 40、大臂 40、小臂 50 °/s（再慢一卡一冲），
慢段里关节偶尔停 0.3～0.7 s。先生成、检查右手（左手垂着），再生成左手和右手一起检查（两只手离得多近）。
"""
from __future__ import annotations

import argparse
import csv
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "win"))
import show_sim as ss  # noqa: E402
import show_random as sr  # noqa: E402
from csv_to_show import MAP  # noqa: E402

FPS = 60
SIDE = {"2": "R", "4": "L"}
RANGE = {
    "2": {"shoulder_roll": (30, 40), "shoulder_pitch": (15, 28), "elbow": (90, 106), "upper_arm": (-15, 5), "forearm": (-40, 40)},
    "4": {"shoulder_roll": (30, 40), "shoulder_pitch": (18, 18), "elbow": (90, 108), "upper_arm": (-35, -10), "forearm": (-40, 40)},
}
KMAX = 0.85          # 肘负载系数上限（--kmax）（乱动段，两只都查；第二只借用第四只的公式，同一套实机角度）：11-06 胸前乱动
                     # 第四只在 0.91、第二只在 0.82～0.87 往上抬推不动（PWM 2700～2900）
VAVG = {"shoulder_roll": 70, "shoulder_pitch": 40, "elbow": 80, "upper_arm": 80, "forearm": 110}   # °/s：两个目标之间的平均速度上限
HOME = {"shoulder_roll": 0, "shoulder_pitch": 10, "elbow": 10, "upper_arm": 0, "forearm": 0}
PRE = {"shoulder_roll": 0, "shoulder_pitch": 14, "elbow": 25, "upper_arm": 0, "forearm": 0}       # 先弯肘到 25°（垂着），齿轮咬住一边
ENTRY = {"shoulder_roll": 30, "shoulder_pitch": 18, "elbow": 25, "upper_arm": 0, "forearm": 0}     # 再抬肩滚转：进出胸前的过渡姿势
# 肘伸直（10°）时负载很小、在齿轮间隙里，肩滚转一起步就把小臂甩得来回弹（第二只每次 6～18°、第四只 11-06 15:28 5.8～22°）
T_PRE, T_IN, T_RAND = 0.6, 1.4, 2.4              # s：弯肘、到过渡姿势、开始乱动
X_ENTRY, X_PRE, X_HOME = 1.0, 1.6, 2.2           # s：乱动结束后 回到过渡姿势、放下肩滚转（肘 25°）、肘伸回
CONVERT = ["--traj", "--fps", str(FPS), "--limit", "shoulder_pitch=15:75,a4_upper_arm=-35:80,a2_upper_arm=-15:80",
           "--cap", "a2_elbow=200/90"]
RANGE_BIG = {
    "2": {"shoulder_roll": (25, 55), "shoulder_pitch": (15, 40), "elbow": (70, 108), "upper_arm": (-18, 20), "forearm": (-60, 60)},
    "4": {"shoulder_roll": (25, 55), "shoulder_pitch": (18, 18), "elbow": (70, 108), "upper_arm": (-35, 25), "forearm": (-60, 60)},
}
VAVG_BIG = {"shoulder_roll": 90, "shoulder_pitch": 50, "elbow": 105, "upper_arm": 105, "forearm": 145}
VCAP_BIG = {"forearm": 120}                      # °/s：--big 平均速度的绝对上限（小臂峰值约 180；假手臂滞后 75 ms，230°/s 时落后 15° 中止）
SUM_MIN = 122                                    # --big：肘的目标 ≥ 它 − 肩滚转（小臂比水平高约 30°，负载系数约 ≤ 0.85）
SECTION = (2.5, 4.5)                             # s：--big 快慢段长度
HOLD_P = 0.15                                    # --big 慢段里一个目标“原地停”的概率
FLOOR_BIG = {"shoulder_roll": 35, "shoulder_pitch": 25, "elbow": 40, "upper_arm": 40, "forearm": 50}
# °/s：--big 每一下动作（两个目标之间）的平均速度下限：再慢一卡一冲（11-06 15:44 慢段参考 11～31°/s，卡的比例是快段的 2～4 倍）
CONVERT_BIG = ["--traj", "--fps", str(FPS), "--limit", "shoulder_pitch=15:75,a4_upper_arm=-35:80,a2_upper_arm=-18:80",
               "--cap", "a2_elbow=200/90"]


def knots_for(rng, real, lo, hi, dur, tempo, vavg=None, lo_at=None, vcap=1e9, hold_p=0.0, vfloor=0.0):
    """一个关节的 (时间, 角度)：过渡 → 乱动（各自的时间点）→ 过渡 → 回零。
    tempo：数或 t → 倍数；lo_at：t → 这一时刻的下限（--big 的肘）；vcap：平均速度上限；hold_p：慢段里原地停的概率。"""
    vavg = vavg or VAVG
    tp_at = tempo if callable(tempo) else (lambda t: tempo)
    lo_of = (lambda t: max(lo, lo_at(t))) if lo_at else (lambda t: lo)
    ts, vs = [0.0, T_PRE, T_IN], [HOME[real], PRE[real], ENTRY[real]]
    if hi - lo < 1e-6:                            # 固定的关节（第四只肩俯仰）
        ts += [T_RAND + dur + X_ENTRY, T_RAND + dur + X_PRE, T_RAND + dur + X_HOME]
        vs += [ENTRY[real], PRE[real], HOME[real]]
        return ts, vs
    t, v = T_RAND, rng.uniform(lo_of(T_RAND), hi)
    if real == "elbow":                          # 弯肘进胸前：小臂接近水平（负载最大）那段快速通过，过了再减速
        e0 = ENTRY[real]
        ts += [T_IN + 0.2, T_IN + 0.75]
        vs += [e0 + 0.15 * (v - e0), e0 + 0.9 * (v - e0)]
    ts.append(t), vs.append(v)
    end = T_RAND + dur
    while True:
        tp = tp_at(t)
        dt = rng.uniform(0.45, 1.1) / tp
        nv = v
        if hold_p and tp < 1 and rng.uniform() < hold_p:   # 慢段里原地停一下
            dt = rng.uniform(0.3, 0.7)
        else:
            lo_t = lo_of(t + dt)
            for _ in range(20):                   # 至少走范围的 40%
                nv = rng.uniform(lo_t, hi)
                if abs(nv - v) >= 0.4 * (hi - lo_t):
                    break
        dt = max(dt, abs(nv - v) / min(vavg[real] * tp, vcap))
        if vfloor and nv != v:                    # 不慢于下限（至少 0.3 s 一下）
            dt = min(dt, max(abs(nv - v) / vfloor, 0.3))
        if t + dt > end - 0.45:
            break
        t, v = t + dt, nv
        ts.append(t), vs.append(v)
    ts += [end, end + X_ENTRY, end + X_PRE, end + X_HOME]
    vs += [rng.uniform(lo_of(end), hi), ENTRY[real], PRE[real], HOME[real]]
    return ts, vs


def generate(rng, dur, tempo):
    """{(手臂, 关节): 每帧角度}。"""
    n = int(round((T_RAND + dur + X_HOME) * FPS)) + 1
    tt = np.arange(n) / FPS
    out = {}
    for arm, rg in RANGE.items():
        for real, (lo, hi) in rg.items():
            ts, vs = knots_for(rng, real, lo, hi, dur, tempo)
            out[(arm, real)] = PchipInterpolator(ts, vs)(np.minimum(tt, ts[-1]))
    return tt, out


def tempo_plan(seed, dur, base, vary):
    """--big：乱动段分成 2.5～4.5 s 一段，慢、快交替；返回 (t → 倍数, [(起, 止, 倍数)])。"""
    rng = np.random.default_rng(seed * 7919 + 1)
    secs, t, k = [], T_RAND, int(rng.integers(2))
    while t < T_RAND + dur:
        d = rng.uniform(*SECTION)
        secs.append((t, min(t + d, T_RAND + dur), base * vary[k % 2]))
        t, k = t + d, k + 1
    def at(x):
        for a, b, f in secs:
            if x < b:
                return f
        return secs[-1][2]
    return at, secs


def generate_arm(rng, arm, dur, tempo_at):
    """--big：一只手臂 {(手臂, 关节): 每帧角度}；肘的下限跟着肩滚转（≥ SUM_MIN − 肩滚转）。"""
    from csv_to_show import CAP
    n = int(round((T_RAND + dur + X_HOME) * FPS)) + 1
    tt = np.arange(n) / FPS
    out, roll = {}, None
    for real, (lo, hi) in RANGE_BIG[arm].items():
        cap = CAP[arm][real]
        cap = min(cap) if isinstance(cap, tuple) else cap
        lo_at = (lambda t: SUM_MIN - float(roll(t))) if real == "elbow" else None
        ts, vs = knots_for(rng, real, lo, hi, dur, tempo_at, VAVG_BIG, lo_at, min(0.6 * cap, VCAP_BIG.get(real, 1e9)), HOLD_P,
                           FLOOR_BIG.get(real, 0.0))
        f = PchipInterpolator(ts, vs)
        if real == "shoulder_roll":
            roll = f
        out[(arm, real)] = f(np.minimum(tt, ts[-1]))
    return tt, out


class Checker:
    def __init__(self, clear_mm):
        ss.SIT.update({k: math.radians(v) for k, v in ss.SIT_POSE.items()})
        self.m = ss.build_model()
        self.sim = ss.SimArms(self.m)
        self.clr = ss.Clearance(self.m, self.sim.d, ["L", "R"])
        self.sim.set_pose({})
        self.base = self.clr.measure()
        self.clear = clear_mm / 1000.0

    def check(self, tt, ang, rand, kmax=KMAX, every=3):
        """返回 (第一处问题 or None, 最小间距 mm, 最近处说明)。ang 里没有的手臂按垂着算、不查规则。"""
        worst, self.rand, self.kmax = (1.0, ""), rand, kmax
        arms = sorted({a for a, _ in ang})
        for i in range(0, len(tt), every):
            for arm in arms:
                r, p, e, u = (ang[(arm, x)][i] for x in ("shoulder_roll", "shoulder_pitch", "elbow", "upper_arm"))
                if p < sr.PITCH_BODY2_FAST and e > sr.ELBOW_BODY2 and r < sr.ROLL_BODY2_FAST and u < sr.UA_BODY2:
                    return f"{tt[i]:.2f} s 第{arm}只贴腿姿势", 0, ""
                lim = sr.UA_LOAD4 if arm == "4" else sr.UA_LOAD3
                if sr.ua_load3(r, p, e, u, arm) > lim:
                    return f"{tt[i]:.2f} s 第{arm}只大臂负载 {sr.ua_load3(r, p, e, u, arm):.2f}", 0, ""
                if arm == "4" and e > 15 and sr.elbow_load4(r, p, e, u) < 0.08:
                    return f"{tt[i]:.2f} s 第四只肘负载 {sr.elbow_load4(r, p, e, u):+.2f}", 0, ""
                if self.rand[0] <= tt[i] <= self.rand[1] and sr.elbow_load4(r, p, e, u) > self.kmax:
                    return f"{tt[i]:.2f} s 第{arm}只肘负载 {sr.elbow_load4(r, p, e, u):.2f}（> {self.kmax}）", 0, ""
        for i in range(0, len(tt), every):
            self.sim.set_pose({(SIDE[a], real): float(v[i]) for (a, real), v in ang.items()})
            for k, v in self.clr.measure().items():
                if v < self.base.get(k, 1.0) - 0.002 and v < worst[0]:
                    worst = (v, f"{tt[i]:.1f} s {ss.SIDE_LABEL[k[0]]}{ss.PROBE_LABEL[k[1]]}离{k[2]}")
                    if v < self.clear:
                        return f"{worst[1]} {v * 1000:.1f} mm", v * 1000, worst[1]
        return None, worst[0] * 1000, worst[1]


def write_csv(path, tt, ang):
    sides = {"R": "2", "L": "4"}
    head = ["Frame"] + [f"{s}_{MAP[real][0]}" for s in ("L", "R") for real in MAP]
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(head)
        for i in range(len(tt)):
            w.writerow([i] + [f"{MAP[real][1] * ang[(sides[s], real)][i]:.4f}" for s in ("L", "R") for real in MAP])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--duration", type=float, default=20.0, help="乱动的时长 s（另加进出各 2 s）")
    ap.add_argument("--tempo", type=float, default=1.0, help="快慢倍数：目标之间的时间 ÷ 倍数、平均速度上限 × 倍数")
    ap.add_argument("--clear", type=float, default=20.0, help="外壳最小间距 mm（实机跟踪误差 + 肘 5° 间隙）")
    ap.add_argument("--tries", type=int, default=200)
    ap.add_argument("--kmax", type=float, default=KMAX, help="乱动段两只肘的负载系数上限（约 sin(肩滚转 + 肘)；0.9 左右往上抬推不动）")
    ap.add_argument("--big", action="store_true", help="大幅度、更快、快慢段交替（范围见上），输出名 chest_big_<种子>")
    ap.add_argument("--vary", default="1.0,1.6", help="--big 的 慢,快 倍数（乘在 --tempo 上）")
    ap.add_argument("--slow", action="store_true", help="--big 的偏慢版：慢段 × 0.7、快段 × 1.5、没有速度下限，输出名 chest_big_slow_<种子>")
    a = ap.parse_args()
    rand = (T_RAND, T_RAND + a.duration)
    chk = Checker(a.clear)
    if not a.big:
        name = f"chest_{a.seed}" + (f"_t{a.tempo:g}" if a.tempo != 1.0 else "")
        convert = CONVERT
        for k in range(a.tries):
            rng = np.random.default_rng(a.seed * 1000 + k)
            tt, ang = generate(rng, a.duration, a.tempo)
            bad, mn, where = chk.check(tt, ang, rand, a.kmax)
            if bad is None:
                print(f"第 {k + 1} 组随机数通过：外壳最小间距 {mn:.0f} mm（{where}），贴腿、大臂负载、肘负载（乱动段 ≤ {a.kmax}）都在规则内", flush=True)
                break
            print(f"  第 {k + 1} 组不过：{bad}")
        else:
            raise SystemExit(f"{a.tries} 组都不过，换个种子或放宽 --clear")
    else:
        name = f"chest_big_{'slow_' if a.slow else ''}{a.seed}" + (f"_t{a.tempo:g}" if a.tempo != 1.0 else "")
        if a.slow:
            a.vary = "0.7,1.5"
            FLOOR_BIG.clear()
        convert = CONVERT_BIG
        vary = [float(x) for x in a.vary.split(",")]
        tempo_at, secs = tempo_plan(a.seed, a.duration, a.tempo, vary)
        print("快慢段：" + "、".join(f"{x0:.1f}～{x1:.1f} s ×{f:g}" for x0, x1, f in secs))
        ang = None
        for k2 in range(a.tries):
            tt, A2 = generate_arm(np.random.default_rng(a.seed * 1000 + k2), "2", a.duration, tempo_at)
            bad, mn, where = chk.check(tt, A2, rand, a.kmax)
            if bad is not None:
                print(f"  右手第 {k2 + 1} 组不过：{bad}")
                continue
            for k4 in range(max(1, a.tries // 4)):
                _, A4 = generate_arm(np.random.default_rng(a.seed * 1000 + 500000 + k2 * 1000 + k4), "4", a.duration, tempo_at)
                bad, mn, where = chk.check(tt, {**A2, **A4}, rand, a.kmax)
                if bad is None:
                    ang = {**A2, **A4}
                    print(f"右手第 {k2 + 1} 组、左手第 {k4 + 1} 组通过：外壳最小间距 {mn:.0f} mm（{where}），"
                          f"贴腿、大臂负载、肘负载（乱动段 ≤ {a.kmax}）都在规则内", flush=True)
                    break
                print(f"  右手第 {k2 + 1} 组 + 左手第 {k4 + 1} 组不过：{bad}")
            if ang is not None:
                break
        else:
            raise SystemExit(f"{a.tries} 组都不过，换个种子或放宽 --clear")
    out = HERE.parent / "shows" / "sim" / f"{name}.csv"
    write_csv(out, tt, ang)
    print(f"{out}（动作数据格式，{FPS} 帧/s，{tt[-1]:.1f} s）")
    subprocess.run([sys.executable, str(HERE / "csv_to_show.py"), str(out)] + convert + ["--name", name], check=True)


if __name__ == "__main__":
    main()
