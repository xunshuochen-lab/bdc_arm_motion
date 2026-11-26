"""生成仿真编排（两只手臂 --arm 24：a2_ = 第二只 = 右手，a4_ = 第四只 = 左手）→ ../shows/sim/*.json。
姿势用实机角度（°）：垂下 0；肩滚转 + 往前、肩俯仰 + 往外、大臂 + 往外转、肘 + 弯、小臂 + 往外。两只手臂角度约定互为镜像，
同一组角度给两只手 = 左右对称的动作。

    python sim_shows.py                                  # 生成全部（原速 + 0.8 倍速彩排 _x0.8）
    python show_sim.py ../shows/sim/hello.json           # 仿真看效果 + 间距检查 + 实机规则检查

速度、加速度按第四只快速联动（show_random --fast --arm 4，11-05 实机跑完）的范围取（两只镜像时第四只更弱）。
编排规则：手不碰身体（show_sim 外壳间距 ≥ 15 mm）；show_random.check_arm2 的实机规则（大臂负载、手压大腿、
第四只肩俯仰只在肩滚转 ±30 以内动、第四只肘负载 K ≥ 0.1 → 手臂不举过水平）；肩俯仰动时肘 ≥ 25°；肘不在 75° 以上静止往上起步。
这些编排只在仿真里看过，没有上实机（mapcheck 是用来上实机对角度的）。
"""
from __future__ import annotations

import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "shows" / "sim"
ARM = {"R": "a2", "L": "a4"}
HOME = {"shoulder_roll": 0.0, "shoulder_pitch": 10.0, "elbow": 10.0, "upper_arm": 0.0, "forearm": 0.0}   # 实机回零位置
ACC = {"shoulder_roll": 1200, "shoulder_pitch": 700, "elbow": 1300, "upper_arm": 1300, "forearm": 1600}
VMAX = {"shoulder_roll": 140, "shoulder_pitch": 90, "elbow": 160, "upper_arm": 150, "forearm": 200}
VMIN = {"shoulder_roll": 60, "shoulder_pitch": 45, "elbow": 60, "upper_arm": 40, "forearm": 40}   # 峰速低了实机会一卡一冲
RANGE = {"shoulder_roll": (-40, 105), "shoulder_pitch": (10, 90), "elbow": (10, 110), "upper_arm": (-75, 75), "forearm": (-75, 75)}
TEMPO = 1.0          # 速度上限倍数：彩排版 0.8（VMAX × 0.8，VMIN 不变，所以不会有慢到一卡一冲的步），输出名带 _x0.8


def vmax(joint):
    return VMAX[joint] * TEMPO


def move_time(d, v, a):
    """平滑加减速（同 arm_test.Move smooth）走 d° 用的时间。"""
    v = min(v, math.sqrt(d * a / 2.0))
    return 2 * v / a + d / v


def vp_for(T, d, a):
    """用时 T 走 d° 的峰速：T = 2vp/a + d/vp；T 太短时返回最快能到的峰速。"""
    disc = T * T - 8.0 * d / a
    if disc < 0:
        return math.sqrt(d * a / 2.0)
    return (T - math.sqrt(disc)) * a / 4.0


class Show:
    def __init__(self, name, title, desc, frac=0.85):
        self.name, self.title, self.desc, self.frac = name, title, desc, frac
        self.cur = {(s, j): v for s in "LR" for j, v in HOME.items()}
        self.free = {k: 0.0 for k in self.cur}
        self.steps = []

    def move(self, t, side, joint, to, T=None, speed=None, accel=None, note=None):
        """side：'R' / 'L' / 'B'（两只同样的角度 = 镜像）。给 T 按 T 秒走完；都不给按 VMAX × frac。返回走完的时刻。"""
        end, noted = t, False
        for s in ("R", "L") if side == "B" else side:
            lo, hi = RANGE[joint]
            if not lo <= to <= hi:
                raise SystemExit(f"{self.name}: {s} {joint} → {to} 超出 {lo}..{hi}")
            key = (s, joint)
            p0 = self.cur[key]
            d = abs(to - p0)
            if d < 0.5:
                continue
            a = accel or ACC[joint]
            v = speed or (vp_for(T, d, a) if T else vmax(joint) * self.frac)
            v = min(max(v, VMIN[joint]), vmax(joint))
            dur = move_time(d, v, a)
            start = max(t, self.free[key])
            if start > t + 0.02:
                print(f"  {self.name}: {s} {joint} 在 {t:.2f}s 还没空（{self.free[key]:.2f}s 才空），会晚开始")
            if joint == "elbow" and to > p0 > 76:
                print(f"  {self.name}: {s} 肘从 {p0:.0f}° 往上起步（实机第二只 75° 以上静止往上难起步）")
            if joint == "elbow" and 51 <= to <= 62:
                print(f"  {self.name}: {s} 肘停在 {to:.0f}°（第二只肘往上的紧段 51～62°，停在里面再往上起步很吃力）")
            if joint == "upper_arm" and to < -25:
                print(f"  {self.name}: {s} 大臂到 {to:.0f}°（第二只 11-05 修过后往里到约 −29.5° 就推不动）")
            self.free[key], self.cur[key] = start + dur, to
            st = {"at": round(t, 2), "joint": f"{ARM[s]}_{joint}", "to": round(float(to), 1), "speed": round(v, 1)}
            if accel:
                st["accel"] = accel
            if note and not noted:
                st["note"], noted = note, True
            self.steps.append(st)
            end = max(end, start + dur)
        return end

    def pose(self, t, side, pose, T=None, note=None, frac=None):
        """各关节一起出发、一起到（最慢的关节按 VMAX × frac 定时间，或给 T）；返回走完的时刻。"""
        frac = frac or self.frac
        if T is None:
            T = 0.0
            for s in ("R", "L") if side == "B" else side:
                for j, v in pose.items():
                    d = abs(v - self.cur[(s, j)])
                    if d >= 0.5:
                        T = max(T, move_time(d, vmax(j) * frac, ACC[j]))
        end, n0 = t, len(self.steps)
        for j, v in pose.items():
            end = max(end, self.move(t, side, j, v, T=T, note=note if len(self.steps) == n0 else None))
        return end

    def home(self, t, side="B", note="收回", frac=0.85):
        """回零位：小臂、大臂、肩滚转先回（肘停在 30～60°）；再放下肩俯仰（肘 ≥ 25°），最后伸直肘。返回走完的时刻。"""
        end = t
        for s in ("R", "L") if side == "B" else side:
            e1 = self.pose(t, s, {"forearm": 0, "upper_arm": 0, "shoulder_roll": 0,
                                  "elbow": max(30, min(self.cur[(s, "elbow")], 45))}, note=note, frac=frac)
            e2 = self.pose(e1, s, {"shoulder_pitch": HOME["shoulder_pitch"]}, frac=frac)
            end = max(end, self.pose(e2 - 0.1, s, {"elbow": HOME["elbow"]}, frac=frac))
            note = None
        return end

    def save(self):
        OUT.mkdir(parents=True, exist_ok=True)
        acc = {f"{ARM[s]}_{j}": a for s in "RL" for j, a in ACC.items()}
        used = {st["joint"] for st in self.steps}          # 编排没动到的关节也给一步“停在回零位置”：arm_test 只回零、
        for s in "RL":                                      # 只给编排里有的关节加补偿，--return-joint a2_forearm 也要它在
            for j, v in HOME.items():
                if f"{ARM[s]}_{j}" not in used:
                    self.steps.append({"at": 0.0, "joint": f"{ARM[s]}_{j}", "to": v, "speed": 30.0})
        reh = TEMPO != 1.0
        data = {"title": self.title + (f"（{TEMPO:g} 倍速彩排）" if reh else ""),
                "说明": self.desc + (f" 彩排版：速度上限 × {TEMPO:g}。" if reh else "") + " 由 sim/sim_shows.py 生成，只在仿真里看过（sim/show_sim.py）。",
                "accel": acc, "steps": sorted(self.steps, key=lambda s: s["at"])}
        p = OUT / f"{self.name}{f'_x{TEMPO:g}' if reh else ''}.json"
        p.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"{p.name}: {len(self.steps)} 步，约 {max(self.free.values()):.1f} s")


# 常用姿势（每只手臂自己的坐标，左右手给同样的数 = 镜像）
WAVE_UP = {"shoulder_pitch": 32}                                                           # 先抬肩俯仰（肩滚转还在 0）
WAVE = {"shoulder_roll": 39, "upper_arm": 42, "forearm": -26, "elbow": 107}                # 第二只实机挥手姿势（arm2_wave）
OPEN = {"shoulder_pitch": 60, "elbow": 30}                                                 # 张开双臂（手心朝前 = 小臂 60）
GUIDE = {"shoulder_roll": 25, "shoulder_pitch": 45, "elbow": 30, "upper_arm": 30, "forearm": 70}   # “这边请”：手在侧前方、手心朝上
SHRUG = {"shoulder_pitch": 40, "elbow": 90, "upper_arm": 60, "forearm": 70}                # 摊手、手心朝上


def hello():
    s = Show("hello", "打招呼：挥手 → 两手一起挥",
             "右手抬到第二只实机挥手姿势，肘 70↔107 快挥三下（往上都从 70° 起步）；左手也抬起来，两只手反相一起挥两下，收回。")
    s.pose(0.0, "B", {"elbow": 30}, T=0.35)
    e = s.pose(0.1, "R", WAVE_UP, note="举起右手")
    t = s.pose(e - 0.1, "R", WAVE) + 0.05
    for k in range(3):
        t = s.move(t, "R", "elbow", 70, note="你好！" if k == 0 else None)
        t = s.move(t, "R", "elbow", 107)
    e = s.pose(t - 0.4, "L", WAVE_UP, note="大家好！")
    tl = s.pose(e - 0.1, "L", WAVE)
    tr = t
    for k in range(2):                      # 反相：右手往下时左手往上
        tr = s.move(tr, "R", "elbow", 70)
        tl = s.move(max(tl, tr - 0.25), "L", "elbow", 70)
        tr = s.move(tr, "R", "elbow", 107)
        tl = s.move(tl, "L", "elbow", 107)
    t = max(tl, tr) + 0.2
    s.pose(t, "B", {"upper_arm": 0, "forearm": 0, "elbow": 45}, note="收回")
    e = s.pose(t + 0.15, "B", {"shoulder_roll": 0})
    s.home(e, note=None)
    s.save()


def welcome():
    s = Show("welcome", "欢迎：张开双臂 → 这边请",
             "两臂往两侧张开、手心朝前（欢迎），右手收到侧前方、手心朝上往外一送（这边请），左手同样做一遍，再一起张开，收回。")
    s.pose(0.0, "B", {"elbow": 30}, T=0.35)
    e = s.pose(0.15, "B", {**OPEN, "forearm": 60}, note="欢迎！")
    t = e + 0.5
    for side in ("R", "L"):
        e = s.pose(t, side, GUIDE, note="这边请～")
        t = s.pose(e + 0.4, side, {"shoulder_roll": 0, "upper_arm": 0, **OPEN, "forearm": 60}) + 0.1
    e = s.pose(t, "B", {"shoulder_pitch": 70, "forearm": 75}, note="欢迎欢迎！")
    e = s.pose(e + 0.1, "B", {"shoulder_pitch": 55, "forearm": 45})
    e = s.pose(e + 0.05, "B", {"shoulder_pitch": 70, "forearm": 75})
    s.home(e + 0.5)
    s.save()


def cheer():
    s = Show("cheer", "加油：左右交替出拳 → 双手举高摇",
             "肩俯仰先到 30，两臂往前抬到出拳准备；左右交替快速出拳：一只手往前上方伸直（滚转 100、肘 20），另一只收到脸旁（滚转 60、肘 90）共 6 下；"
             "再两手一起往前上方举高（滚转 100），小臂快速来回转（摇手），收回。")
    s.pose(0.0, "B", {"elbow": 45})
    e = s.pose(0.1, "B", {"shoulder_pitch": 30})
    t = s.pose(e, "B", {"shoulder_roll": 60, "elbow": 90}, note="准备") + 0.1
    up, down = {"shoulder_roll": 100, "elbow": 20}, {"shoulder_roll": 60, "elbow": 90}
    for k in range(6):
        a, b = ("R", "L") if k % 2 == 0 else ("L", "R")
        e1 = s.pose(t, a, up, note="加油！" if k % 2 == 0 else None)
        e2 = s.pose(t, b, down)
        t = max(e1, e2) + 0.05
    t = s.pose(t + 0.1, "B", {"shoulder_roll": 100, "elbow": 20, "forearm": 50}, note="耶～") + 0.05
    for k in range(3):
        t = s.move(t, "B", "forearm", -50)
        t = s.move(t, "B", "forearm", 50)
    e = s.pose(t + 0.1, "B", {"forearm": 0, "elbow": 40, "shoulder_roll": 30}, frac=0.7)
    s.home(e)
    s.save()


def boxing():
    s = Show("boxing", "拳击：护脸 → 左右直拳 → 上勾拳",
             "两拳抬到下巴前（护脸）；左右交替直拳往前打（滚转 85、肘 20）再收回，共 6 拳；右、左各一记上勾拳（肘弯着往上甩），收回。")
    guard = {"shoulder_roll": 55, "elbow": 105, "upper_arm": -20}
    jab = {"shoulder_roll": 85, "elbow": 20, "upper_arm": 0}
    e = s.pose(0.0, "B", {"elbow": 45})
    e = s.pose(0.1, "B", {"shoulder_pitch": 25})
    e = s.pose(max(e, s.free[("R", "elbow")]), "B", {"shoulder_roll": 55, "elbow": 105}, note="护脸")
    t = s.pose(e, "B", {"upper_arm": -20}) + 0.3          # 大臂等肩滚转到前面再往里转（贴腿规则）
    for k in range(6):
        side = "R" if k % 2 == 0 else "L"
        e = s.pose(t, side, jab, frac=1.0, note="直拳！" if k == 0 else None)
        t = s.pose(e + 0.02, side, guard, frac=1.0) - 0.25
    t += 0.5
    for side in ("R", "L"):
        e = s.pose(t, side, {"shoulder_roll": 30, "elbow": 75, "upper_arm": 0}, frac=1.0, note="上勾拳！" if side == "R" else None)
        e = s.pose(e + 0.02, side, {"shoulder_roll": 95}, frac=1.0)
        t = s.pose(e + 0.15, side, guard) + 0.1
    s.home(t + 0.3)
    s.save()


def run():
    s = Show("run", "跑步摆臂",
             "肩俯仰 20、肘弯 90°，两只手的肩滚转 ±30 反相快速前后摆（每摆约 0.65 s）10 次，最后收回。")
    e1 = s.pose(0.0, "B", {"elbow": 90}, note="预备")
    e = max(e1, s.pose(0.25, "B", {"shoulder_pitch": 25}))
    s.move(e, "R", "shoulder_roll", 30, note="跑！")
    t = s.move(e, "L", "shoulder_roll", -30)
    for k in range(10):
        sg = -1 if k % 2 == 0 else 1
        s.move(t, "R", "shoulder_roll", 30 * sg, speed=vmax("shoulder_roll"))
        t = s.move(t, "L", "shoulder_roll", -30 * sg, speed=vmax("shoulder_roll"))
    e = s.move(t, "B", "shoulder_roll", 0, note="停")
    s.home(e + 0.2, note=None)
    s.save()


def flap():
    s = Show("flap", "小鸟扇翅膀",
             "肘微弯 30，两臂一起往外侧上下扇（肩俯仰 20↔70），小臂跟着翻；先慢扇两下再快扇四下，收回。")
    s.pose(0.0, "B", {"elbow": 30}, T=0.35)
    t = s.pose(0.1, "B", {"shoulder_pitch": 25}, note="准备") + 0.1
    for k in range(6):
        fr = 0.6 if k < 2 else 1.0
        t = s.pose(t, "B", {"shoulder_pitch": 70, "forearm": 40}, frac=fr, note="慢慢扇～" if k == 0 else ("快扇！" if k == 2 else None))
        t = s.pose(t, "B", {"shoulder_pitch": 25, "forearm": -20}, frac=fr)
    s.home(t + 0.3, note=None)
    s.save()


def robot():
    s = Show("robot", "机械舞 → 耸肩",
             "一顿一顿的机械动作：双手前平举 → 小臂竖起 → 小臂转 → 一只手竖着、另一只往下打直（交替四下）→ 再前平举、竖起；最后摊手耸肩（不知道～），收回。")
    fwd = {"shoulder_roll": 90, "elbow": 15}
    upr = {"elbow": 80}
    s.pose(0.0, "B", {"elbow": 30}, T=0.35)
    e = s.pose(0.1, "B", {"shoulder_pitch": 25})
    t = s.pose(e, "B", fwd, frac=1.0, note="前平举") + 0.35
    t = s.pose(t, "B", upr, frac=1.0, note="竖起") + 0.35
    t = s.pose(t, "B", {"forearm": 60}, frac=1.0, note="转") + 0.25
    t = s.pose(t, "B", {"forearm": -40}, frac=1.0) + 0.25
    t = s.pose(t, "B", {"forearm": 0}, frac=1.0) + 0.3
    for side in ("R", "L", "R", "L"):        # 一只手竖着、另一只往下打直，交替
        other = "L" if side == "R" else "R"
        e1 = s.pose(t, side, {"shoulder_roll": 30, "elbow": 15}, frac=1.0, note="咔！" if side == "R" else "嚓！")
        e2 = s.pose(t, other, {"shoulder_roll": 90, "elbow": 80}, frac=1.0)
        t = max(e1, e2) + 0.3
    t = s.pose(t, "B", fwd, frac=1.0, note="前平举") + 0.3
    t = s.pose(t, "B", upr, frac=1.0) + 0.4
    e = s.pose(t, "B", {"shoulder_roll": 20, "elbow": 45, "forearm": 0}, frac=0.8)
    e = s.pose(e, "B", {"shoulder_roll": 0})
    t = s.pose(e, "B", SHRUG, note="不知道～") + 0.2
    for k in range(2):
        t = s.pose(t, "B", {"elbow": 70, "forearm": 45}, frac=1.0)
        t = s.pose(t + 0.02, "B", {"elbow": 90, "forearm": 70}, frac=1.0)
    s.home(t + 0.4)
    s.save()


def mapcheck():
    """上实机对角度用：两只手同时、一次只动一个关节，慢、停得久，和仿真视频对照方向和幅度。"""
    s = Show("mapcheck", "对角度：一次动一个关节",
             "两只手同时（镜像）一次只动一个关节、每个停 1.5 s：肘 +70 → 肩俯仰 +50 → 肩滚转 +40（肩俯仰 25）→ 肘 80 时大臂 +40 → 小臂 +45。"
             "实机跑它，同时看仿真视频：方向不对 = show_sim.py 的 MAP 符号反了；幅度不对 = 零位或减速比。", frac=0.7)
    seq = [
        ({"elbow": 70}, "肘 +70：小臂往前弯起来", {"elbow": 30}),
        ({"shoulder_pitch": 50}, "肩俯仰 +50：往外侧抬（离开身体）", {"shoulder_pitch": 25}),
        ({"shoulder_roll": 40}, "肩滚转 +40：整只手往前抬（肩俯仰停在 25）", {"shoulder_roll": 0}),
        ({"elbow": 80}, "肘弯到 80（准备看大臂、小臂）", None),
        ({"upper_arm": 40}, "大臂 +40：小臂往外转（手离开身体）", {"upper_arm": 0}),
        ({"forearm": 45}, "小臂 +45：手往外转", {"forearm": 0}),
    ]
    s.pose(0.0, "B", {"elbow": 30}, note="零位：两手垂下（肩俯仰、肘 +10），肘先弯到 30")
    t = 1.5
    for go, note, back in seq:
        t = s.pose(t, "B", go, note=note) + 1.5
        if back:
            t = s.pose(t, "B", back) + 0.6
    s.home(t + 0.3, frac=0.7)
    s.save()


if __name__ == "__main__":
    for TEMPO in (1.0, 0.8):                       # 原速 + 0.8 倍速彩排（mapcheck 本来就慢，只出原速）
        for f in (hello, welcome, cheer, boxing, run, flap, robot) + ((mapcheck,) if TEMPO == 1.0 else ()):
            f()
