"""把两只手臂各自的编排合成一个两只手臂一起跑的编排（arm_test.py show --arm 24 用；--arm 23 只剩假手臂）。

    python show_merge.py --a2 ../shows/arm2_random_fast_5.json --a4 ../shows/arm4_random_fast_3.json
    python show_merge.py --a2 ../shows/arm4_random_fast_big_2.json --a4 ../shows/arm4_random_fast_big_2.json --out ../shows/dual24_mirror_fast_big_2.json
    python show_merge.py --a2 ../shows/arm2_random_3.json --a3 ../shows/arm3_random_1.json --a3-delay 1.0
    python show_merge.py --a2 ../shows/arm4_random_big_fast_mirror_9.json --a2-pitch-map --a4 ../shows/arm4_random_big_fast_mirror_9.json --out ../shows/dual24_mirror_big_fast_9_map.json

关节名加前缀 a2_ / a4_（或 a3_），两边的时刻原样保留（--a2-delay / --a4-delay 让某一只晚开始），accel 表合并。
两只手臂角度约定相同（垂下 0、肩滚转往前、肩俯仰往外、肘弯、大臂往外为正），所以两边给同一个编排就是镜像动作。
合成第二、四只时，按各自手臂的规则复查各自那一半（大臂负载、贴腿、第四只肘的负载、第二只肘的紧段 51～62° 不停）。
两只手臂之间会不会碰到要自己看。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path


CFG = Path(__file__).resolve().parent.parent / "config"


def interp(x, xs, ys):
    """分段线性（xs 递增，表外按两端线段外推）。"""
    i = max(1, min(len(xs) - 1, next((k for k in range(1, len(xs)) if x <= xs[k]), len(xs) - 1)))
    x0, x1, y0, y1 = xs[i - 1], xs[i], ys[i - 1], ys[i]
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def a2_pitch_tables():
    """config/arm2/pitch_map.json → (真实角表, 第二只读数表, 编排目标最低读数, 回零读数)。读数按 joints.csv 现在的零点、减速比、方向算。"""
    import arm_test as at
    proto = at.proto
    m = json.loads((CFG / "arm2" / "pitch_map.json").read_text(encoding="utf-8"))["shoulder_pitch"]
    j = {x.name: x for x in proto.load_joints(CFG / "arm2" / "joints.csv")}["shoulder_pitch"]
    flip = (lambda r: (-r) % proto.ENCODER_COUNTS) if j.direction == -1 else (lambda r: r)   # 表里是总线原始值，零点已按方向取反
    return m["phys"], [j.raw_to_deg(flip(r)) for r in m["raw"]], j.min_deg + at.LIMIT_MARGIN_DEG, at.home_deg(j)


def map_a2_pitch(path, out_path):
    """按真实角度写的编排（如第四只的镜像编排）→ 第二只能跑的编排：肩俯仰目标换成第二只的读数，
    速度、加速度按这一步读数和真实角度的比例缩放（走完的时间不变，两只手臂仍同时到）。其他关节不变。"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    phys, read, lo, home = a2_pitch_tables()
    f = lambda a: max(lo, interp(a, phys, read))      # arm_test 编排目标不低于 joints.csv 下限 + 10°（下限 −8 → 读数 +2°，真实约 9°）
    acc0 = data.get("accel", {}).get("shoulder_pitch", 400.0)
    cur = interp(home, read, phys)          # 第二只回零停的读数对应的真实角
    low = [st["to"] for st in data["steps"] if st["joint"] == "shoulder_pitch" and interp(st["to"], phys, read) < lo]
    if low:
        print(f"!!! 第二只肩俯仰有 {len(low)} 步低于读数 {lo:+g}°（真实 {interp(lo, read, phys):.1f}°），换算后停在那里："
              + "、".join(f"真实 {x:g}°" for x in low[:5]))
    steps = []
    for st in data["steps"]:
        if st["joint"] != "shoulder_pitch":
            steps.append(st)
            continue
        r0, r1 = f(cur), f(st["to"])
        k = abs(r1 - r0) / abs(st["to"] - cur) if abs(st["to"] - cur) > 1e-6 else 1.0
        k = max(k, 0.3)
        steps.append(dict(st, to=round(r1, 1), speed=round(st["speed"] * k, 1), accel=round(st.get("accel", acc0) * k)))
        cur = st["to"]
    out = dict(data, title=f"{data.get('title', Path(path).stem)}（第二只肩俯仰按真实角度换算）",
               说明=data.get("说明", "") + " show_merge.py --a2-pitch-map：肩俯仰按 config/arm2/pitch_map.json 换成第二只的读数，速度、加速度同比缩放。",
               steps=steps)
    Path(out_path).write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    return out_path


def load(path, prefix, delay):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    steps = []
    for st in data.get("steps", []):
        st = dict(st, joint=prefix + st["joint"], at=round(float(st["at"]) + delay, 3))
        steps.append(st)
    accel = {prefix + n: a for n, a in data.get("accel", {}).items()}
    return data.get("title", Path(path).stem), steps, accel


def check_halves(a2_path, a4_path):
    """第二只那一半按第二只的规则、第四只那一半按第四只的规则复查（show_random 的复查，含收尾回零）。"""
    import show_random as sr
    print("第二只那一半：")
    sr.check_arm2(a2_path, sr.ROLL_BODY2_FAST, sr.PITCH_BODY2_FAST, "2")
    tight = [st for st in json.loads(Path(a2_path).read_text(encoding="utf-8"))["steps"]
             if st["joint"] == "elbow" and sr.ELBOW_TIGHT2[0] <= st["to"] <= sr.ELBOW_TIGHT2[1]]
    if tight:
        print(f"!!! 第二只的肘有 {len(tight)} 步停在紧段 {sr.ELBOW_TIGHT2[0]}～{sr.ELBOW_TIGHT2[1]}°（"
              + "、".join(f"{st['at']:g} s 到 {st['to']}°" for st in tight[:4]) + "）——换个种子")
    else:
        print("  肘不停在 51～62° 紧段；大臂负载、贴腿超了的话上面会有警告")
    print("第四只那一半：")
    sr.check_arm2(a4_path, sr.ROLL_BODY2_FAST, sr.PITCH_BODY2_FAST, "4")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--a2", required=True, help="第二只手臂的编排（关节名不带前缀）")
    other = ap.add_mutually_exclusive_group(required=True)
    other.add_argument("--a4", help="第四只手臂的编排（关节名不带前缀）；和 --a2 给同一个文件＝镜像动作")
    other.add_argument("--a3", help="第三只手臂的编排（第三只已烧坏，只能配 --fake）")
    ap.add_argument("--a2-delay", type=float, default=0.0, help="第二只手臂晚开始多少秒")
    ap.add_argument("--a4-delay", "--a3-delay", dest="b_delay", type=float, default=0.0, help="第四（三）只手臂晚开始多少秒")
    ap.add_argument("--a2-pitch-map", action="store_true",
                    help="--a2 给的是按真实角度写的编排（如第四只的镜像编排）：第二只的肩俯仰按 config/arm2/pitch_map.json 换成它的读数，"
                         "换好的单只编排另存为 arm2map_<原名>.json")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    arm_b, path_b = ("4", a.a4) if a.a4 else ("3", a.a3)
    if a.a2_pitch_map:
        mapped = Path(a.a2).with_name(f"arm2map_{Path(a.a2).name}")
        a.a2 = str(map_a2_pitch(a.a2, mapped))
        print(f"第二只肩俯仰换算好的编排：{mapped}")
    t2, s2, acc2 = load(a.a2, "a2_", a.a2_delay)
    tb, sb, accb = load(path_b, f"a{arm_b}_", a.b_delay)
    steps = sorted(s2 + sb, key=lambda st: st["at"])
    out = a.out or Path(a.a2).with_name(f"dual{'24' if arm_b == '4' else ''}_{Path(a.a2).stem}__{Path(path_b).stem}.json")
    who = "第四只" if arm_b == "4" else "第三只"
    data = {"title": f"两只手臂：{t2} + {tb}",
            "说明": f"show_merge.py 合成：第二只 {Path(a.a2).name}（晚 {a.a2_delay:g} s）+ {who} {Path(path_b).name}（晚 {a.b_delay:g} s）。"
                    f"用 arm_test.py show --arm 2{arm_b} 运行，show_preview.py --arm 2{arm_b} 预览。",
            "accel": {**acc2, **accb}, "steps": steps}
    out.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{out}：{len(steps)} 步（第二只 {len(s2)}、{who} {len(sb)}）")
    if arm_b == "4":
        check_halves(a.a2, path_b)


if __name__ == "__main__":
    main()
