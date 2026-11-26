"""编排整体加快（或放慢）：每步的时刻 ÷ 倍数、速度 × 倍数、加速度 × 倍数²。
各关节走的路线、先后顺序、到的姿态完全不变，只是整段按比例变快（时长 ÷ 倍数），所以 show_random 的姿态规则照样满足；
速度更高以后补偿跟不跟得上要实测。生成后打印各关节的最高峰速，按 arm_test.py show 的规则（峰速 ≤ 0.8 × --max-speed）检查。

    python show_speed.py ../shows/arm2_random_3.json --scale 1.3 --arm 2     # 生成 ../shows/arm2_random_3_x1.3.json
    python show_speed.py ../shows/arm2_wave.json --scale 1.2 --arm 2 --max-speed 250
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_protocol as proto  # noqa: E402
import arm_test as at  # noqa: E402


def scale_show(data: dict, k: float) -> dict:
    out = dict(data)
    out["title"] = f"{data.get('title', '编排')} ×{k:g}"
    out["说明"] = (data.get("说明", "") + f" show_speed.py --scale {k:g}：时刻 ÷{k:g}、速度 ×{k:g}、加速度 ×{k * k:g}，路线不变。").strip()
    out["accel"] = {n: round(a * k * k) for n, a in data.get("accel", {}).items()}
    steps = []
    for st in data["steps"]:
        s = dict(st, at=round(st["at"] / k, 3), speed=round(st["speed"] * k, 1))
        if "accel" in st:
            s["accel"] = round(st["accel"] * k * k)
        steps.append(s)
    out["steps"] = steps
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("script")
    ap.add_argument("--scale", type=float, required=True, help="倍数：1.3 = 快 30%（时长 ÷1.3）；小于 1 = 放慢")
    ap.add_argument("--arm", choices=["1", "2", "3", "4"], default="1")
    ap.add_argument("--max-speed", type=float, default=250.0, help="准备用的 arm_test.py --max-speed（检查峰速 ≤ 0.8 倍）")
    ap.add_argument("--out", type=Path, help="输出文件（默认原文件名加 _x倍数）")
    a = ap.parse_args()
    if not 0.3 <= a.scale <= 2.0:
        raise SystemExit("--scale 放在 0.3～2.0")
    src = Path(a.script)
    out = a.out or src.with_name(f"{src.stem}_x{a.scale:g}.json")
    data = scale_show(json.loads(src.read_text(encoding="utf-8")), a.scale)
    out.write_text(json.dumps(data, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")

    joints = proto.load_joints(HERE.parent / "config" / f"arm{a.arm}" / "joints.csv") if a.arm != "1" else proto.load_joints()
    for name, path in (("原来", src), (f"×{a.scale:g}", out)):
        _, steps = at.load_show(path, joints, 400.0)
        home = {j.name: at.home_deg(j) for j in joints if any(s.joint.name == j.name for s in steps)}
        plan = at.plan_show(steps, home)
        peak = {}
        for st, (_, _, _, vp) in zip(steps, plan):
            peak[st.joint.label] = max(peak.get(st.joint.label, 0.0), vp)
        print(f"{name}：约 {max(t1 for _, t1, _, _ in plan):.1f} s；各关节最高峰速 "
              + "、".join(f"{k} {v:.0f}" for k, v in peak.items()) + " °/s")
    worst = max(peak.values())
    print(f"写好：{out}")
    if worst > 0.8 * a.max_speed:
        print(f"!!! 最高峰速 {worst:.0f}°/s 超过 0.8 × {a.max_speed:g}：arm_test.py show 会拒绝，换小一点的倍数或加大 --max-speed")


if __name__ == "__main__":
    main()
