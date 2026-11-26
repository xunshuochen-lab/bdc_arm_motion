"""第二只手臂大臂往里转到读数 −30° 会顶住（2026-11-06，joints.csv 下限 −30，编排目标最低 −20°）。
把已有编排里第二只大臂往里（负角度）的部分压到 −20° 以内，往外（正角度）不动；每步的速度、加速度按走的距离同比缩放，
所以每步用的时间、各关节的先后和同时到达基本不变（平滑 Move：距离、速度、加速度同乘 r，时间不变；压得太慢的步保底 40°/s，会早到）。

    python show_ua_limit.py ../shows/arm2_random_3.json ../shows/dual24_mirror_big_fast_9.json ...   # 原地改写，原文件先备份
    python show_ua_limit.py --check ../shows/*.json                                                   # 只列出要改的

- 单只第二只的编排（关节名不带前缀）：压 upper_arm。
- 两只手臂（a2_/a4_）：两只的大臂目标一样（镜像、轮唱）时两只用同一个比例一起压，保持对称；不一样（各跳各的）时只压 a2_。
- 先按比例压：u ≥ 0 不变，u < 0 时 u × k，k = 下限 / 这只手臂编排里最负的大臂目标。
  按比例压会让大臂少往里转，手臂抬起、肘弯着时大臂负载可能变大；如果因此多出原来没有的规则问题，改用截断（−20～0° 原样，更负的截到 −20°）。
- 每次都从备份的原文件重新做（可以重复运行，不会越压越小）。原文件备份在 ../shows/arm2_before_ua_limit/。
- 复查用 show_random.check_arm2，门槛按编排名里的生成方式选（同 show_random：tempo/fast/mix/high 用快速门槛），
  原文件本来就有的问题标“原来就有”。
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import shutil
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_protocol as proto  # noqa: E402
import arm_test as at  # noqa: E402

BACKUP = HERE.parent / "shows" / "arm2_before_ua_limit"
UA_VMIN = 40.0          # 11-06 第二只大臂实测到 40°/s 不卡；更慢没测过


def ua_floor():
    """第二只大臂编排目标的下限：joints.csv 下限 + LIMIT_MARGIN_DEG（现在 −30 + 10 = −20）。"""
    j = {x.name: x for x in proto.load_joints(HERE.parent / "config" / "arm2" / "joints.csv")}["upper_arm"]
    return j.min_deg + at.LIMIT_MARGIN_DEG


def compress(data, joints, lo, mode):
    """joints：要压的大臂关节名（同一个映射）。mode：'scale' 按比例 / 'clamp' 截断。返回 (新 data, 说明)；不用压时说明为 None。"""
    umin = min([0.0] + [st["to"] for st in data["steps"] if st["joint"] in joints])
    if umin >= lo - 1e-9:
        return data, None
    k = lo / umin
    f = (lambda u: u if u >= 0 else u * k) if mode == "scale" else (lambda u: max(u, lo))
    acc = data.get("accel", {})
    cur = {j: 0.0 for j in joints}                        # 大臂回零目标是 0°
    steps = []
    for st in sorted(data["steps"], key=lambda s: s["at"]):
        j = st["joint"]
        if j not in joints:
            steps.append(st)
            continue
        d0 = abs(st["to"] - cur[j])
        r = abs(f(st["to"]) - f(cur[j])) / d0 if d0 > 1e-6 else 1.0
        a0 = st.get("accel", acc.get(j, 400.0))
        new = dict(st, to=round(f(st["to"]), 1), speed=round(max(st["speed"] * r, min(st["speed"], UA_VMIN)), 1))
        new["accel"] = round(max(a0 * r, min(a0, 300.0)))
        steps.append(new)
        cur[j] = st["to"]
    how = f"负角度 ×{k:.2f}" if mode == "scale" else f"截到 {lo:g}°"
    note = (f" show_ua_limit.py：第二只大臂往里压到 {lo:g}° 以内（最负 {umin:+g}°，{how}，"
            f"{'两只一起压，' if len(joints) > 1 else ''}速度、加速度按距离同比缩放）。")
    return dict(data, steps=steps, 说明=data.get("说明", "") + note), f"最负 {umin:+.1f}° → {lo:+g}°（{how}）"


def which(data):
    """这个编排要压哪些大臂；None = 没有第二只大臂。"""
    names = {st["joint"] for st in data["steps"]}
    if "a2_upper_arm" in names:
        if "a4_upper_arm" in names:
            seq = lambda j: [st["to"] for st in sorted(data["steps"], key=lambda s: s["at"]) if st["joint"] == j]  # noqa: E731
            return ["a2_upper_arm", "a4_upper_arm"] if seq("a2_upper_arm") == seq("a4_upper_arm") else ["a2_upper_arm"]
        return ["a2_upper_arm"]
    if "upper_arm" in names and not any(n[:1] == "a" and n[2:3] == "_" for n in names):
        return ["upper_arm"]
    return None


def thresholds(name):
    """按编排名里的生成方式选复查门槛（同 show_random.main）。"""
    import show_random as sr
    tempo, fast, mix, high = ("tempo" in name, "fast" in name, "mix" in name, "high" in name)
    rb = sr.ROLL_BODY2_FAST if (tempo or fast or mix or high) else sr.ROLL_BODY2
    pb = sr.PITCH_BODY2_FAST if (fast or mix or high) else sr.PITCH_BODY2
    return rb, pb, (0.1 if fast else 0.0)


def recheck(name, data, joints):
    """按各自手臂的规则复查，返回 {手臂: [带 !!! 的行]}。"""
    import show_random as sr
    rb, pb, kw = thresholds(name)
    out = {}
    with tempfile.TemporaryDirectory() as tmp:
        if joints == ["upper_arm"]:
            halves = [("2", data)]
        else:
            halves = []
            for x in ("2", "4"):
                pre = f"a{x}_"
                halves.append((x, {"accel": {k[3:]: v for k, v in data.get("accel", {}).items() if k.startswith(pre)},
                                   "steps": [dict(st, joint=st["joint"][3:]) for st in data["steps"] if st["joint"].startswith(pre)]}))
        for x, h in halves:
            if not h["steps"]:
                continue
            p = Path(tmp) / f"arm{x}.json"
            p.write_text(json.dumps(h, ensure_ascii=False), encoding="utf-8")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                sr.check_arm2(p, rb, pb, x, k_warn=kw)
            out[x] = [ln.strip().replace("——换个种子", "") for ln in buf.getvalue().splitlines() if "!!!" in ln]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("shows", nargs="+")
    ap.add_argument("--check", action="store_true", help="只列出要改的，不写文件")
    a = ap.parse_args()
    lo = ua_floor()
    for s in a.shows:
        p = Path(s)
        src = BACKUP / p.name if (BACKUP / p.name).exists() else p            # 每次都从原文件重新做
        orig = json.loads(src.read_text(encoding="utf-8"))
        joints = which(orig)
        if not joints:
            continue
        new, how = compress(orig, joints, lo, "scale")
        if how is None:
            continue
        if a.check:
            print(f"{p.name}: {'、'.join(joints)} {how}")
            continue
        before = recheck(p.stem, orig, joints)
        after = recheck(p.stem, new, joints)
        added = [x for x in after if after[x] and not before.get(x)]
        if added:                                                           # 按比例压多出了原来没有的问题 → 试截断
            new2, how2 = compress(orig, joints, lo, "clamp")
            after2 = recheck(p.stem, new2, joints)
            if not [x for x in after2 if after2[x] and not before.get(x)]:
                new, how, after = new2, how2, after2
        BACKUP.mkdir(parents=True, exist_ok=True)
        if not (BACKUP / p.name).exists():
            shutil.copy2(p, BACKUP / p.name)
        p.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding="utf-8")
        msgs = []
        for x, lines in after.items():
            tag = "原来就有" if before.get(x) else "新出现"
            msgs += [f"第{'二' if x == '2' else '四'}只（{tag}）：{ln}" for ln in lines]
        print(f"{p.name}: {'、'.join(joints)} {how}" + ("；复查通过" if not msgs else "\n    " + "\n    ".join(msgs)))


if __name__ == "__main__":
    main()
