"""把一份连续轨迹编排按时间拉长（只伸缩时间，关节角度序列不变），用来做同一个动作的几档速度。

    python traj_scale.py ../shows/sim/chest_big_2_traj.json --scale 0.8 0.6 --mark "乱动段=4.4:24.4"
    #   → ../shows/sim/chest_big_2_x0.8_traj.json、chest_big_2_x0.6_traj.json（仿真，真实角度）
    #     ../shows/sim/hw/chest_big_2_x0.8_traj_map.json、…（实机；从 hw/chest_big_2_traj_map.json 缩放）
    #     原速那两份文件里也写进 marks（内容不变）

- 0.8 = 0.8 倍速（时间 ÷ 0.8）。实机文件直接从原速的实机文件缩放（第二只肩俯仰已经是读数），所以同一动作进度下各关节目标相同。
- --mark "名字=起:止[+起:止…]"：评分分段（原速的轨迹时间 s），写进各档文件的 "marks"（时间跟着缩放），
  analyze_run.py / analyze_multi.py 会按分段再评一遍。原文件里已有的 marks 也一起缩放。
- 生成后核对：按相同进度取 2000 个点，比较各关节目标的最大差。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def scale_series(v, f):
    v = np.asarray(v, float)
    n = len(v)
    m = int(np.ceil((n - 1) / f)) + 1
    x = np.minimum(np.arange(m) * f, n - 1)
    return np.interp(x, np.arange(n), v)


def parse_marks(items):
    out = []
    for it in items or []:
        name, _, rest = it.partition("=")
        spans = [[float(x) for x in sp.split(":")] for sp in rest.split("+")]
        out.append({"name": name.strip(), "spans": spans})
    return out


def process(path: Path, scales, marks, tag):
    d = json.loads(path.read_text(encoding="utf-8"))
    dt = d["traj"]["dt"]
    J = d["traj"]["joints"]
    have = {m["name"] for m in d.get("marks", [])}
    d["marks"] = d.get("marks", []) + [m for m in marks if m["name"] not in have]
    path.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")
    n = max(len(v) for v in J.values())
    out = []
    for f in scales:
        e = json.loads(json.dumps(d))
        e["title"] = d["title"] + f"（{f:g} 倍速）"
        e["说明"] = (d.get("说明", "") + f" traj_scale.py 把时间拉长到 1/{f:g}（{f:g} 倍速），关节角度序列不变。").strip()
        e["traj"]["joints"] = {k: [round(float(x), 3) for x in scale_series(v, f)] for k, v in J.items()}
        e["marks"] = [{**m, "spans": [[round(a / f, 3), round(b / f, 3)] for a, b in m["spans"]]} for m in d["marks"]]
        stem = path.name.replace("_traj_map.json", "").replace("_traj.json", "")
        p2 = path.with_name(f"{stem}_x{f:g}_traj" + ("_map" if path.name.endswith("_map.json") else "") + ".json")
        p2.write_text(json.dumps(e, ensure_ascii=False), encoding="utf-8")
        # 核对：相同进度下目标一致
        u = np.linspace(0, 1, 2000)
        worst = 0.0
        for k, v in J.items():
            a = np.interp(u * (len(v) - 1), np.arange(len(v)), v)
            w = e["traj"]["joints"][k]
            b = np.interp(u * (len(v) - 1) / f, np.arange(len(w)), w)
            worst = max(worst, float(np.abs(a - b).max()))
        vmax = max(float(np.abs(np.diff(w)).max()) / dt for w in e["traj"]["joints"].values())
        out.append((p2, (len(next(iter(e["traj"]["joints"].values()))) - 1) * dt, worst, vmax))
    print(f"{tag} {path.name}：{(n - 1) * dt:.1f} s，分段 {[m['name'] for m in d['marks']]}")
    for p2, T, worst, vmax in out:
        print(f"   → {p2.name}：{T:.1f} s，同一进度下各关节目标最大差 {worst:.3f}°，最快 {vmax:.0f}°/s")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("traj", type=Path, help="shows/sim/<名>_traj.json（仿真用的那份；实机那份在 hw/ 下自动找）")
    ap.add_argument("--scale", type=float, nargs="+", default=[0.8, 0.6], help="几倍速（< 1 = 放慢）")
    ap.add_argument("--mark", action="append", help="评分分段：名字=起:止[+起:止…]（原速的轨迹时间 s），可给多次")
    a = ap.parse_args()
    if any(not 0.2 <= f <= 1.0 for f in a.scale):
        raise SystemExit("--scale 只支持 0.2～1.0（放慢；加快会超过原来检查过的速度）")
    marks = parse_marks(a.mark)
    process(a.traj, a.scale, marks, "仿真")
    hw = a.traj.parent / "hw" / a.traj.name.replace("_traj.json", "_traj_map.json")
    if hw.exists():
        process(hw, a.scale, marks, "实机")
    else:
        print(f"没有 {hw}，只做了仿真那份")


if __name__ == "__main__":
    main()
