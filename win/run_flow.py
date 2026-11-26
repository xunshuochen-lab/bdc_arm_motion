"""连贯表演（flow_*）一次跑完：按顺序跑，每段先 0.8 倍彩排再原速。每次照常要输入两次 yes；某次中止就停下，告诉你怎么接着跑。

    python run_flow.py                              # 扇翅膀 → 加油 → 拳击 → 打招呼 → 欢迎 → 整场
    python run_flow.py --from boxing                # 从某段接着跑
    python run_flow.py --only all                   # 只跑某几段：--only "run,all"
    python run_flow.py --no-rehearsal               # 不跑 0.8 倍，直接原速
    python run_flow.py --from cheer --after-power-cycle   # 中止、两只手臂断电重启后接着跑

编排在 ../shows/sim/hw/flow_<段>[_x0.8]_traj_map.json（sim/flow_shows.py 生成）；参数同 README.md「快速开始」里的编排命令。
上电前两只手臂垂下、两只的肘抬到约 +15°。
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHOWS = HERE.parent / "shows" / "sim" / "hw"
NAMES = {"run": "跑步摆臂", "flap": "扇翅膀", "cheer": "加油", "boxing": "拳击", "hello": "打招呼", "welcome": "欢迎", "all": "整场"}
DEFAULT = ["flap", "cheer", "boxing", "hello", "welcome", "all"]        # 跑步摆臂 11-06 已跑过（0.8 倍 + 原速）
FLAGS = ["--home-max-deg", "95", "--home-speed", "40", "--home-accel", "200", "--home-hold", "0.3",
         "--return-joint", "a2_forearm=10/20", "--return-to-start", "--dwell", "0.5", "--max-deg", "110", "--max-speed", "350",
         "--track-max-deg", "15", "--track-max-joint", "a2_shoulder_pitch=16,a4_shoulder_pitch=13"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", help="只跑这些段（逗号分开）：" + "、".join(NAMES))
    ap.add_argument("--from", dest="start", help="从这一段开始（默认顺序里）")
    ap.add_argument("--no-rehearsal", action="store_true", help="不跑 0.8 倍彩排")
    ap.add_argument("--after-power-cycle", action="store_true", help="上次中止后已断电重启（只加给第一次）")
    ap.add_argument("--fake", action="store_true", help="假手臂（试流程）")
    a = ap.parse_args()
    seq = [x.strip() for x in a.only.split(",")] if a.only else list(DEFAULT)
    for x in seq:
        if x not in NAMES:
            raise SystemExit(f"没有这一段：{x}（可选：{', '.join(NAMES)}）")
    if a.start:
        if a.start not in seq:
            raise SystemExit(f"--from {a.start} 不在要跑的段里：{', '.join(seq)}")
        seq = seq[seq.index(a.start):]
    runs = [(x, sfx) for x in seq for sfx in (("",) if a.no_rehearsal else ("_x0.8", ""))]
    for x, sfx in runs:
        p = SHOWS / f"flow_{x}{sfx}_traj_map.json"
        if not p.exists():
            raise SystemExit(f"找不到 {p}（先在 sim 目录跑 python flow_shows.py）")
    print("要跑：" + " → ".join(f"{NAMES[x]}{'（0.8 倍）' if s else ''}" for x, s in runs))
    first = True
    for i, (x, sfx) in enumerate(runs, 1):
        cmd = [sys.executable, "arm_test.py", "show", "--arm", "24", "--script", f"../shows/sim/hw/flow_{x}{sfx}_traj_map.json", *FLAGS]
        if a.fake:
            cmd.append("--fake")
        if first and a.after_power_cycle:
            cmd.append("--after-power-cycle")
        first = False
        print(f"\n===== {i}/{len(runs)}：{NAMES[x]}{'（0.8 倍彩排）' if sfx else '（原速）'} =====", flush=True)
        rc = subprocess.call(cmd, cwd=HERE)
        if rc != 0:
            print(f"\n!!! {NAMES[x]}{'（0.8 倍）' if sfx else ''} 没有正常结束（退出码 {rc}），后面的不跑了。")
            print(f"    中止的话：两只手臂断电重启（上电前肘抬到约 +15°），再接着跑：")
            print(f"    python run_flow.py --from {x} --after-power-cycle" + (f" --only \"{','.join(seq)}\"" if a.only else ""))
            sys.exit(rc)
    print("\n全部正常结束。")


if __name__ == "__main__":
    main()
