"""仿真编排（shows/sim/*.json，按真实角度写）→ 实机用的编排（shows/sim/hw/<名>_map.json）。

    python to_hw.py                       # shows/sim 下全部（含 0.8 倍速彩排版 *_x0.8）
    python to_hw.py hello hello_x0.8      # 只做这几个

每个编排：
1. 拆成第二只、第四只两半，第二只的肩俯仰按 config/arm2/pitch_map.json 换成它的读数（同 show_merge.py --a2-pitch-map：
   第二只肩俯仰编码器和真实角度不是线性的，不换算时同一个数第二只抬得更高；速度、加速度同比缩放，两只同时到），
   再合成 --arm 24 编排，加 "a2_pitch_map": true（show_sim.py 画的时候换回真实角度）；
2. 两半各按自己手臂的规则复查（show_merge.check_halves：大臂负载、贴腿、第二只肘紧段 51～62°、第四只肘负载、肩俯仰/滚转），
   有 !!! 的打印出来；
3. 最后打印上实机的命令（先 mapcheck，再每个先 0.8 倍速彩排、再原速）。
彩排版由 sim_shows.py 按速度上限 × 0.8 生成（不是整段放慢，所以不会有慢到一卡一冲的步）。
"""
from __future__ import annotations

import contextlib
import io
import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "win"))
import show_merge as sm  # noqa: E402

SRC = HERE.parent / "shows" / "sim"
OUT = SRC / "hw"
RUN = ('python arm_test.py show --arm 24 --script ../shows/sim/hw/{f} --home-max-deg 95 --home-speed 40 --home-accel 200 '
       '--home-hold 0.3 --return-joint "a2_forearm=10/20" --return-to-start --dwell 0.5 --max-deg 110 --max-speed 300 '
       '--track-max-deg 15 --track-max-joint "a2_shoulder_pitch=16,a4_shoulder_pitch=13"')


def split(data, pre):
    return {"title": data.get("title", ""), "说明": data.get("说明", ""),
            "accel": {k[len(pre):]: v for k, v in data.get("accel", {}).items() if k.startswith(pre)},
            "steps": [dict(st, joint=st["joint"][len(pre):]) for st in data["steps"] if st["joint"].startswith(pre)]}


def convert(name):
    data = json.loads((SRC / f"{name}.json").read_text(encoding="utf-8"))
    with tempfile.TemporaryDirectory() as tmp:
        a2, a4, a2m = (Path(tmp) / f"{name}_{x}.json" for x in ("a2", "a4", "a2map"))
        a2.write_text(json.dumps(split(data, "a2_"), ensure_ascii=False), encoding="utf-8")
        a4.write_text(json.dumps(split(data, "a4_"), ensure_ascii=False), encoding="utf-8")
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            sm.map_a2_pitch(a2, a2m)
            _, s2, acc2 = sm.load(a2m, "a2_", 0.0)
            _, s4, acc4 = sm.load(a4, "a4_", 0.0)
            sm.check_halves(a2m, a4)
        log = buf.getvalue()
    merged = {"title": f"{data['title']}（实机：第二只肩俯仰已换算）",
              "说明": data.get("说明", "") + " sim/to_hw.py：第二只肩俯仰按 config/arm2/pitch_map.json 换成读数（同 show_merge.py --a2-pitch-map）。",
              "a2_pitch_map": True,
              "accel": {**acc2, **acc4}, "steps": sorted(s2 + s4, key=lambda st: st["at"])}
    OUT.mkdir(parents=True, exist_ok=True)
    out = OUT / f"{name}_map.json"
    out.write_text(json.dumps(merged, ensure_ascii=False, indent=1), encoding="utf-8")
    bad = [ln.strip() for ln in log.splitlines() if "!!!" in ln]
    top = max(st["speed"] for st in merged["steps"])
    print(f"{out.name:24s} 最高峰速 {top:5.0f}°/s（--max-speed 300 允许 240）" + ("" if not bad else "\n    " + "\n    ".join(bad)))
    return bool(bad)


def main():
    names = sys.argv[1:] or sorted(p.stem for p in SRC.glob("*.json")    # 只转 sim_shows.py 生成的（别的工具也往这里放文件）
                                   if "sim/sim_shows.py" in json.loads(p.read_text(encoding="utf-8")).get("说明", ""))
    bad = any([convert(n) for n in names])
    print("\n复查：" + ("有 !!! 的先别上实机" if bad else "两只手臂各自的规则都通过"))
    print("\n上实机（在 arm_host\\win 下；先跑 mapcheck，再每个先 0.8 倍速彩排、再原速）：")
    order = (["mapcheck"] if "mapcheck" in names else []) + [n for n in names if n != "mapcheck"]
    for n in order:
        print("  " + RUN.format(f=f"{n}_map.json"))


if __name__ == "__main__":
    main()
