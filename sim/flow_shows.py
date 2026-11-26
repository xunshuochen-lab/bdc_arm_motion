"""连贯的表演编排（连续轨迹，--arm 24：a2_ = 第二只 = 右手，a4_ = 第四只 = 左手）→ ../shows/sim/flow_*_traj.json（仿真，真实角度）
和 ../shows/sim/hw/flow_*_traj_map.json（实机，第二只肩俯仰换成读数）。

    python flow_shows.py                     # 全部：各段单独一份 + 整场连起来（flow_all），原速和 0.8 倍速彩排（_x0.8）
    python show_sim.py ../shows/sim/flow_all_traj.json --arm 24 --sheet

和 sim_shows.py（一步一步走）的区别——让动作像人、不像机器人：
- 关键帧之间用单调三次插值（PCHIP）：经过中间关键帧不停，只在往回走（极值）和故意停住的地方速度为 0；不会冲过关键帧。
- 关节先后跟随：肩先动，大臂晚 0.04 s、肘晚 0.07 s、小臂晚 0.12 s（同一个姿势里各关节不同时出发、同时到）。
- 两只手一起做时左手晚 0.05 s。
- 段与段之间不回零位，直接从上一段的姿势接到下一段。
最后用 csv_to_show.follow / follow_pair 按实机速度、加速度上限跟随（第四只肩俯仰只在肩滚转 ±30° 以内动），
csv_to_show.write_traj 逐点复查实机规则；本文件另查：肩俯仰在动时肘 ≥ 25°、第二只肘手臂往前抬起（肩滚转 > 45°）时往下伸
不超过 100 °/s（11-06 舞蹈 128 °/s 冲到 316～330 °/s 中止）、第二只肘不停在 51～62°、大臂 ≥ −20°（第二只往里 −30° 顶住）。
角度约定同 sim_shows.py：垂下 0；肩滚转 + 往前、肩俯仰 + 往外、大臂 + 往外转、肘 + 弯、小臂 + 往外。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.interpolate import PchipInterpolator

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "win"))
import csv_to_show as cs  # noqa: E402
import show_merge as sm  # noqa: E402
import show_random as sr  # noqa: E402

J5 = ("shoulder_roll", "shoulder_pitch", "elbow", "upper_arm", "forearm")
ARM = {"R": "2", "L": "4"}
HOME = {"shoulder_roll": 0.0, "shoulder_pitch": 10.0, "elbow": 10.0, "upper_arm": 0.0, "forearm": 0.0}
_phys, _read, _lo, _h2 = sm.a2_pitch_tables()
A2_PITCH_HOME = round(sm.interp(_h2, _read, _phys), 2)   # 第二只回零读数 +2 对应的真实角度（≈ 9.06°），首尾用它，换成读数正好 +2、不慢慢爬


def home_of(side, j):
    return A2_PITCH_HOME if (side == "R" and j == "shoulder_pitch") else HOME[j]


LAG = {"shoulder_roll": 0.0, "shoulder_pitch": 0.0, "upper_arm": 0.04, "elbow": 0.07, "forearm": 0.12}
LR_LAG = 0.05                       # 两只一起做时左手晚这么多
RANGE = {"shoulder_roll": (-35, 102), "shoulder_pitch": (9, 70), "elbow": (10, 110), "upper_arm": (-20, 60), "forearm": (-60, 85)}
DT = 0.01
CAP = {"2": dict(cs.CAP["2"], elbow=(200, 130)), "4": dict(cs.CAP["4"], elbow=(170, 140))}   # 肘 (往上, 往下)
A2_ELBOW_DOWN_FWD = 100.0           # 第二只手臂往前抬起（肩滚转 > 45）时肘往下伸的上限 °/s
TEMPO = 1.0


class Flow:
    def __init__(self, name, title, desc):
        self.name, self.title, self.desc = name, title, desc
        self.keys = {(s, j): [(0.0, home_of(s, j))] for s in "RL" for j in J5}
        self.notes = []

    def cur(self, side, j):
        return self.keys[(side, j)][-1][1]

    def _key(self, side, j, t, v):
        ks = self.keys[(side, j)]
        lo, hi = RANGE[j]
        if not lo <= v <= hi:
            raise SystemExit(f"{self.name}: {side} {j} → {v} 超出 {lo}..{hi}")
        t = max(t, ks[-1][0] + 0.03)
        ks.append((t, float(v)))
        return t

    def go(self, t, side, pose, dur, note=None):
        """各关节从现在的值走到 pose：肩在 t 出发、t + dur 到，远端关节按 LAG 晚一点；side 'B' = 两只（左手晚 LR_LAG）。
        关节上一个关键帧早于出发时刻就先补一个“原地”关键帧（从静止起步）；正好接上的直接流过去。返回到达时刻（肩）。"""
        t, dur = t / TEMPO, dur / TEMPO
        if note:
            self.notes.append((t, note))
        for s in ("R", "L") if side == "B" else side:
            off = LR_LAG if side == "B" and s == "L" else 0.0
            for j, v in pose.items():
                t0 = t + off + LAG[j]
                ks = self.keys[(s, j)]
                if abs(v - ks[-1][1]) < 0.3:
                    continue
                if ks[-1][0] < t0 - 0.06:
                    self._key(s, j, t0, ks[-1][1])
                self._key(s, j, t0 + dur, v)
        return (t + dur) * TEMPO

    def osc(self, t, side, joint, vals, half, note=None):
        """joint 依次经过 vals（每 half 秒一个），用于挥手、扇翅膀、摆臂。返回最后一个到达时刻。"""
        for k, v in enumerate(vals):
            self.go(t + k * half, side, {joint: v}, half, note=note if k == 0 else None)
        return t + len(vals) * half

    def hold_all(self, t):
        """所有关节在 t 之前保持（给下一段一个干净的起点，用得少：停住看着像机器人）。"""
        for (s, j), ks in self.keys.items():
            if ks[-1][0] < t / TEMPO:
                ks.append((t / TEMPO, ks[-1][1]))

    def series(self):
        T = max(ks[-1][0] for ks in self.keys.values()) + 0.3
        n = int(round(T / DT)) + 1
        tt = np.arange(n) * DT
        out = {}
        for (s, j), ks in self.keys.items():
            ks = [(-1.0, ks[0][1])] + ks + [(ks[-1][0] + 1.0, ks[-1][1])]   # 首尾各加一个原地关键帧：PCHIP 端点斜率不是 0，不加会在最后一帧急停
            ts, vs = zip(*ks)
            if len(ts) == 3:
                out[(s, j)] = np.full(n, vs[0])
                continue
            f = PchipInterpolator(ts, vs, extrapolate=False)
            y = f(np.clip(tt, ts[0], ts[-1]))
            out[(s, j)] = y
        return out


def elbow_zone(e, v):
    """第二只肘往上（11-06 实机）：76～81° 慢下来就卡住（PWM 3000 推不动）、80° 以上静止往上起步要约 3000、51～62° 停住再往上吃力。
    规则：每段往上（> 3°）从 ≤ 50 或 63～68 起步（有助跑），停在 ≤ 73 或 ≥ 94。"""
    out, i, n = [], 0, len(e)
    while i < n:
        if v[i] > 3:
            j = i
            while j < n and v[j] > 3:
                j += 1
            s0, s1 = e[i], e[j - 1]
            if s1 - s0 > 3:
                if 50.5 < s0 < 63 or (s0 > 68.5 and s1 > 74):
                    out.append(f"从 {s0:.0f}° 往上起步（{i * DT:.1f} s，要从 ≤ 50 或 63～68 起步）")
                if 73.5 < s1 < 93.5:
                    out.append(f"往上停在 {s1:.0f}°（{(j - 1) * DT:.1f} s，76～90 会卡）")
            i = j
        else:
            i += 1
    return out


def checks(TRAJ, name):
    """本文件另加的规则（write_traj 查贴腿、大臂负载、第四只肘负载、肩俯仰在动时肩滚转）。"""
    bad = []
    for s, arm in ARM.items():
        g = {j: np.array(TRAJ[f"a{arm}_{j}"]) for j in J5}
        v = {j: np.gradient(g[j], DT) for j in J5}
        n = len(g["elbow"])
        side = "右手（第二只）" if arm == "2" else "左手（第四只）"
        m = (np.abs(v["shoulder_pitch"]) > 20) & (g["elbow"] < 25)
        if m.any():
            bad.append(f"{side} 肩俯仰在动时肘 < 25°：{m.sum() * DT:.2f} s（{np.argmax(m) * DT:.1f} s 起）")
        m = (np.abs(v["shoulder_pitch"]) > 20) & (np.abs(g["shoulder_roll"]) > 40)
        if m.any():
            bad.append(f"{side} 肩俯仰在动时 |肩滚转| > 40°：{m.sum() * DT:.2f} s（{np.argmax(m) * DT:.1f} s 起）")
        m = (g["upper_arm"] < -35) & (v["elbow"] > 20)
        if m.any():
            bad.append(f"{side} 大臂 < −35° 时肘往上：{m.sum() * DT:.2f} s")
        if arm == "2":
            m = (g["shoulder_roll"] > 45) & (v["elbow"] < -A2_ELBOW_DOWN_FWD)
            if m.any():
                bad.append(f"右手肘在手臂往前抬起时往下伸 > {A2_ELBOW_DOWN_FWD:g} °/s：{m.sum() * DT:.2f} s"
                           f"（{np.argmax(m) * DT:.1f} s 起，最快 {-v['elbow'][m].min():.0f}）")
            m = (g["elbow"] >= 51) & (g["elbow"] <= 62) & (np.abs(v["elbow"]) < 8)
            run = best = 0
            for x in m:
                run = run + 1 if x else 0
                best = max(best, run)
            if best * DT > 0.15:
                bad.append(f"右手肘在 51～62° 停了 {best * DT:.2f} s")
            for msg in elbow_zone(g["elbow"], v["elbow"]):
                bad.append("右手肘" + msg)
            if g["upper_arm"].min() < -20.05:
                bad.append(f"右手大臂到 {g['upper_arm'].min():.1f}°（< −20）")
        for j in J5:
            print(f"    {side} {j:15s} {g[j].min():+7.1f}～{g[j].max():+7.1f}°  最快 {np.abs(v[j]).max():5.0f} °/s", end="")
            print("" if j != "shoulder_pitch" else f"（肩俯仰）")
    print(f"  {name} 规则复查：" + ("通过" if not bad else "\n    !!! " + "\n    !!! ".join(bad)))


def maxdev(out, y):
    """跟随结果离插值目标最远的 (度, 时刻)。"""
    y = y + [y[-1]] * (len(out) - len(y))
    i = max(range(len(out)), key=lambda k: abs(out[k] - y[k]))
    return abs(out[i] - y[i]), i * DT


def build(f: Flow):
    ser = f.series()
    TRAJ = {}
    dev = []
    for s, arm in ARM.items():
        for j in J5:
            if arm == "4" and j in ("shoulder_roll", "shoulder_pitch"):
                continue
            y = list(ser[(s, j)])
            out = cs.follow(y, 1 / DT, DT, home_of(s, j), 0.0, CAP[arm][j], cs.ACCEL[arm][j])
            TRAJ[f"a{arm}_{j}"] = out
            dev.append(maxdev(out, y) + (f"a{arm}_{j}",))
        yr, yp = list(ser[("L", "shoulder_roll")]), list(ser[("L", "shoulder_pitch")])
    R4, P4 = cs.follow_pair(yr, yp, 1 / DT, DT, HOME["shoulder_roll"], HOME["shoulder_pitch"], 0.0,
                            CAP["4"]["shoulder_roll"], CAP["4"]["shoulder_pitch"],
                            cs.ACCEL["4"]["shoulder_roll"], cs.ACCEL["4"]["shoulder_pitch"], sr.ROLL_FOR_PITCH4)
    TRAJ["a4_shoulder_roll"], TRAJ["a4_shoulder_pitch"] = R4, P4
    for k, y in (("a4_shoulder_roll", yr), ("a4_shoulder_pitch", yp)):
        o = TRAJ[k]
        dev.append(maxdev(o, y) + (k,))
    big = [f"{k} {d:.1f}°（{ti:.1f} s）" for d, ti, k in sorted(dev, reverse=True) if d > 3]
    nm = f.name + (f"_x{TEMPO:g}" if TEMPO != 1.0 else "")
    print(f"{nm}：跟随后离关键帧插值最远 " + ("都 ≤ 3°" if not big else "、".join(big)))
    n = max(len(v) for v in TRAJ.values())
    joints = cs.proto.load_arms({x: cs.CFG / f"arm{x}" / "joints.csv" for x in ("2", "4")})
    lim = {j.name: (j.min_deg + cs.at.LIMIT_MARGIN_DEG, j.max_deg - cs.at.LIMIT_MARGIN_DEG) for j in joints}
    for k in TRAJ:                                   # 跟随到终点会略冲过一点（回零时肘 9.8°）：夹在 arm_test 允许的范围里
        lo, hi = lim[k]
        TRAJ[k] = [min(hi, max(lo, x)) for x in TRAJ[k] + [TRAJ[k][-1]] * (n - len(TRAJ[k]))]
    checks(TRAJ, nm)
    cs.write_traj(TRAJ, DT, nm, SimpleNamespace(csv=Path("flow_shows.py"), fps=1 / DT, lead=0.0))
    title = f.title + (f"（{TEMPO:g} 倍速彩排）" if TEMPO != 1.0 else "") + "（连贯，连续轨迹）"
    info = (f.desc + " 由 sim/flow_shows.py 生成（关键帧 PCHIP 插值、关节先后跟随、连续轨迹）。"
            + ("提示：" + "；".join(f"{t:.1f}s {x}" for t, x in f.notes) if f.notes else ""))
    for p, extra in ((cs.SHOWS / "sim" / f"{nm}_traj.json", ""),
                     (cs.SHOWS / "sim" / "hw" / f"{nm}_traj_map.json", "（第二只肩俯仰已换成读数）")):
        d = json.loads(p.read_text(encoding="utf-8"))
        d["title"], d["说明"] = title + extra, info
        p.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")


# ---------------------------------------------------------------- 各段（从当前姿势接过去，返回结束时刻）

OPEN = {"shoulder_roll": 0, "shoulder_pitch": 60, "elbow": 35, "upper_arm": 0, "forearm": 60}   # 张开双臂、手心朝前
GUIDE = {"shoulder_roll": 22, "shoulder_pitch": 45, "elbow": 30, "upper_arm": 30, "forearm": 75}  # “这边请”：侧前方、手心朝上
WAVE = {"shoulder_roll": 55, "upper_arm": 42, "forearm": -26, "elbow": 72}                      # 挥手：手在头旁边，肘 45↔72 摆
WAVE_LO = 45                        # 11-06 第二只肘往上 76～81° 会卡住（慢下来就停，PWM 3000 也推不动）：挥手整段在 72° 以下


def lift_elbow(f, t, side="B", to=35, dur=0.4):
    """肩俯仰要动前肘先弯到 ≥ 30（肘伸直时肩俯仰在动会把肘甩起来）。"""
    need = [s for s in (("R", "L") if side == "B" else side) if f.cur(s, "elbow") < to - 3]
    for s in need:
        f.go(t + (LR_LAG if side == "B" and s == "L" else 0), s, {"elbow": to}, dur)
    return t + (dur * 0.75 if need else 0)


def hello(f, t):
    t = lift_elbow(f, t, "B", 35, 0.45)
    f.go(t, "R", {"shoulder_pitch": 32}, 0.55, note="举起右手")
    te = f.go(t + 0.2, "R", WAVE, 0.8)
    half = 0.42                                   # 肘 45↔72：第二只手臂抬起时往下伸 ≤ 100 °/s
    f.osc(te, "R", "elbow", [WAVE_LO, WAVE["elbow"]] * 5, half, note="你好！")
    f.osc(te, "R", "forearm", [-12, -26] * 5, half)
    tl = te + 3 * half - 1.0                      # 左手到 72 时右手正好在 45：反相
    f.go(tl, "L", {"shoulder_pitch": 32}, 0.45, note="大家好！")
    f.go(tl + 0.35, "L", WAVE, 0.65)
    t2 = f.osc(te + 3 * half, "L", "elbow", [WAVE_LO, WAVE["elbow"]] * 3 + [WAVE_LO], half)
    f.osc(te + 3 * half, "L", "forearm", [-12, -26] * 3 + [-12], half)
    return max(t2, te + 10 * half)


def welcome(f, t):
    t = lift_elbow(f, t)
    r0 = max(abs(f.cur(s, "shoulder_roll")) for s in "RL")
    f.go(t, "B", {"shoulder_roll": 0, "upper_arm": 0}, 0.5, note="欢迎！")
    f.go(t + 0.1, "B", {"elbow": OPEN["elbow"], "forearm": OPEN["forearm"]}, 0.9)
    e = f.go(t + (0.35 if r0 > 40 else 0.25), "B", {"shoulder_pitch": OPEN["shoulder_pitch"]}, 0.75)   # 第四只肩俯仰等肩滚转回到 30 以内
    tg = e + 0.35
    f.go(tg, "R", GUIDE, 0.75, note="这边请～")
    f.go(tg + 1.05, "R", OPEN, 0.7)
    f.go(tg + 1.3, "L", GUIDE, 0.75)
    e = f.go(tg + 2.35, "L", OPEN, 0.7)
    e = f.go(e - 0.1, "B", {"shoulder_pitch": 68, "forearm": 82, "elbow": 28}, 0.5, note="欢迎欢迎！")
    return e + 0.4


FLAP_ELBOW = 50                     # 11-06 用户：肘再往里弯一点（原来 35）；不到第二只的紧段 51～62
FLAP_UA = 35                        # 肘弯 50、肩俯仰 64 时大臂 0° 负载 0.68（第四只上限 0.6）；大臂往外转 35° → 约 0.5，小臂往外上翘

def flap(f, t):
    t = lift_elbow(f, t, "B", 30, 0.4)          # 肘伸直时先弯到 30（肩俯仰要动）；已经 ≥ 27 就不等
    f.go(t, "B", {"shoulder_roll": 0, "upper_arm": FLAP_UA, "elbow": FLAP_ELBOW}, 0.6)   # 大臂外转和肘弯一起、第一下往下扇时完成
    seq = [(28, 0.95), (64, 0.95), (28, 0.95), (64, 0.9), (38, 0.5), (64, 0.5), (38, 0.5), (64, 0.5), (38, 0.5), (64, 0.5), (38, 0.5), (60, 0.5), (30, 0.7)]
    tt = t
    for k, (p, h) in enumerate(seq):
        f.go(tt, "B", {"shoulder_pitch": p}, h, note="慢慢扇～" if k == 0 else ("快扇！" if k == 4 else None))
        f.go(tt + 0.05, "B", {"forearm": -15 if p < 45 else 35}, h)   # 小臂跟着翻（再按 LAG 晚 0.12 s）
        tt += h
    return tt


def run(f, t):
    t = lift_elbow(f, t, "B", 35)
    f.go(t, "B", {"elbow": 95, "forearm": 0, "upper_arm": 0}, 0.6, note="预备")   # 停在 95（不停在第二只的卡点 76～90）
    e = f.go(t + 0.15, "B", {"shoulder_pitch": 20, "shoulder_roll": 0}, 0.5)
    half = 0.66
    amps = [12, 22, 30, 30, 30, 30, 30, 30, 22, 12]
    for k, a in enumerate(amps):
        sg = 1 if k % 2 == 0 else -1
        f.go(e + k * half, "R", {"shoulder_roll": sg * a}, half, note="跑！" if k == 0 else None)
        f.go(e + k * half, "L", {"shoulder_roll": -sg * a}, half)
    e += len(amps) * half
    return f.go(e, "B", {"shoulder_roll": 0}, 0.45)


def cheer(f, t):
    t = lift_elbow(f, t, "B", 45, 0.4)
    f.go(t, "B", {"elbow": 72, "forearm": 0, "upper_arm": 0}, 0.5)
    e = f.go(t + 0.15, "B", {"shoulder_pitch": 30}, 0.45)
    e = f.go(e + 0.2, "B", {"shoulder_roll": 60}, 0.5, note="准备")
    up, down = {"shoulder_roll": 100, "elbow": 40}, {"shoulder_roll": 60, "elbow": 72}   # 肘 40↔72：不进第二只的紧段（51～62 停）和卡点（76～90）；
    # 11-06 15:38 整场：从 48 往上弯只有 3° 助跑，第二只在 57° 卡住、落后 12.7°（其余各段 ≤ 9.5°）→ 从 40 起
    half = 0.75
    for k in range(4):
        a, b = ("R", "L") if k % 2 == 0 else ("L", "R")
        f.go(e, a, up, half, note="加油！" if k == 0 else None)
        f.go(e, b, down, half)
        e += half
    e = f.go(e, "B", {"shoulder_roll": 98, "elbow": 45, "forearm": 30}, 0.85, note="耶～")
    e = f.osc(e, "B", "forearm", [-30, 30, -30, 30, 0], 0.5)
    return e


def boxing(f, t):
    """肘一直 95°（第二只肘往上 76～90° 会卡住：护脸时从 45° 一口气弯上去，之后不再往上弯）；出拳用肩滚转和大臂。"""
    t = lift_elbow(f, t, "B", 45, 0.4)
    if f.cur("L", "shoulder_pitch") != 30:
        f.go(t, "B", {"shoulder_roll": min(20, f.cur("R", "shoulder_roll"))}, 0.4)
        t = f.go(t + 0.2, "B", {"shoulder_pitch": 30}, 0.45)
    if min(f.cur(s, "shoulder_roll") for s in "RL") > 65:
        # 从“加油”举高的姿势接过来：肘在 45° 扛着重力停了好几秒，直接往上弯起步推不动（11-06 15:23 整场 0.8 倍第四只肘中止）。
        # 先往下沉一点、肘顺着重力伸 8°（蓄力），再一口气弯上去
        el = {s: max(30, f.cur(s, "elbow") - 8) for s in "RL"}
        f.go(t, "R", {"shoulder_roll": 70, "elbow": el["R"]}, 0.35)
        t = f.go(t + LR_LAG, "L", {"shoulder_roll": 70, "elbow": el["L"]}, 0.35) - LR_LAG
    guard = {"shoulder_roll": 55, "elbow": 95, "forearm": 0}
    e = f.go(t, "B", guard, 0.6, note="护脸")
    e = f.go(e - 0.2, "B", {"upper_arm": -15}, 0.4) + 0.15
    back = {"shoulder_roll": 55, "upper_arm": -15, "forearm": 0}
    for k, side in enumerate(("R", "L", "R", "L")):            # 勾拳：大臂往外转蓄力，再往里横扫，小臂跟着拧
        o = f.go(e, side, {"shoulder_roll": 60, "upper_arm": 20, "forearm": 15}, 0.35, note="勾拳！" if k == 0 else None)
        o = f.go(o, side, {"shoulder_roll": 72, "upper_arm": -15, "forearm": -25}, 0.35)
        e = f.go(o, side, back, 0.4) - 0.2
    e += 0.3
    for side in ("R", "L"):                                    # 上勾拳：肩往下沉再往上送
        o = f.go(e, side, {"shoulder_roll": 35, "upper_arm": 0}, 0.4, note="上勾拳！" if side == "R" else None)
        o = f.go(o, side, {"shoulder_roll": 75}, 0.45)
        e = f.go(o + 0.1, side, back, 0.5) - 0.3
    return e + 0.5


def finale(f, t):
    """张开双臂亮相，再收回零位。"""
    f.go(t, "B", {"shoulder_roll": 12, "upper_arm": 0}, 0.55, note="亮相～")
    f.go(t + 0.05, "B", {"elbow": 35, "forearm": 60}, 1.0)
    e = f.go(t + 0.35, "B", {"shoulder_pitch": 60}, 0.75)
    return home(f, e + 0.9)


def home(f, t):
    """回零位：肘先到 35～60、小臂大臂肩滚转回 0；再放下肩俯仰（肘 ≥ 25）；最后伸直肘。"""
    rmax = max(abs(f.cur(s, "shoulder_roll")) for s in "RL")
    dur = max(0.7, 1.5 * rmax / 120)                                    # 肩滚转峰速 ≤ 120 °/s
    for s in "RL":
        f.go(t, s, {"forearm": 0, "upper_arm": 0, "shoulder_roll": 0, "elbow": max(35, min(f.cur(s, "elbow"), 50))}, dur)
    wide = rmax > 25                                                    # 第四只肩俯仰只在肩滚转 ±30 以内动：等肩滚转回来
    tp = t + (dur - 0.05 if wide else 0.45)
    f.go(tp, "R", {"shoulder_pitch": A2_PITCH_HOME}, 0.9)
    e = f.go(tp + LR_LAG, "L", {"shoulder_pitch": HOME["shoulder_pitch"]}, 0.9) - LR_LAG
    return f.go(e - 0.15, "B", {"elbow": HOME["elbow"]}, 0.7)


SEGMENTS = {
    "hello": ("打招呼", "右手举起来挥手，左手跟上，两手反相一起挥", hello),
    "welcome": ("欢迎", "两臂张开（手心朝前）→ 右手、左手先后“这边请” → 再张开", welcome),
    "flap": ("扇翅膀", "肘弯 50°、大臂往外转 35°，两臂在身体两侧上下扇，小臂跟着翻；先慢后快", flap),
    "run": ("跑步摆臂", "肘弯 90，两只手反相前后摆，幅度由小到大再变小", run),
    "cheer": ("加油", "左右交替往前上方举拳，再两手举高摇", cheer),
    "boxing": ("拳击", "护脸 → 左右勾拳 → 右、左上勾拳", boxing),
}


def make_one(key):
    title, desc, fn = SEGMENTS[key]
    f = Flow(f"flow_{key}", title, desc + "，收回。")
    home(f, fn(f, 0.3))
    build(f)


def make_all():
    order = ["hello", "welcome", "flap", "run", "cheer", "boxing"]
    f = Flow("flow_all", "整场表演：" + " → ".join(SEGMENTS[k][0] for k in order) + " → 亮相",
             "各段直接接上、不回零位：" + "；".join(SEGMENTS[k][1] for k in order) + "；最后张开双臂亮相，收回。")
    t = 0.3
    for k in order:
        t = SEGMENTS[k][2](f, t)
    finale(f, t)
    build(f)


if __name__ == "__main__":
    only = sys.argv[1:]
    for TEMPO in (1.0, 0.8):
        for k in SEGMENTS:
            if not only or k in only:
                make_one(k)
        if not only or "all" in only:
            make_all()
