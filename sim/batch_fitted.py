"""成批跑“拟合模型 + 上位机程序”（sim/fitted_arm.py），几条同时跑，结果（标签 → 记录编号、怎么结束的）写成 JSON。

    python batch_fitted.py <批次.json> [--par 6]

批次.json：[{"label": "基线 s2", "script": "sweep_chest_exit40", "set": "a2_elbow.traj_observe=1,…", "env": {"FITTED_SEED": "2"}}, …]
script 写 shows/sim/hw 下的名字（不带 _traj_map.json）。公共参数同真机命令（见 COMMON）。结果写到 <批次>_out.json。
每条都加 --after-power-cycle（几条同时跑时假手臂的会话状态会互相看到“运行中”）；全部跑完后把假手臂的会话状态文件删掉。
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
WIN = ROOT / "win"
BASE_SET = ("a2_elbow.traj_stiction=1500/200,a2_elbow.traj_stick_ramp=0.06,a2_elbow.overspeed_brake=6,a2_elbow.overspeed_band=60,"
            "a4_elbow.overspeed_brake=6,a4_elbow.overspeed_band=60,a2_elbow.traj_observe=1")
COMMON = ["--home-max-deg", "95", "--home-speed", "40", "--home-accel", "200", "--home-hold", "0.3", "--return-joint", "a2_forearm=10/20",
          "--return-to-start", "--dwell", "0.5", "--max-deg", "110", "--max-speed", "350", "--track-max-deg", "15",
          "--track-max-joint", "a2_shoulder_pitch=16,a4_shoulder_pitch=13", "--after-power-cycle"]


def main():
    batch = Path(sys.argv[1])
    par = int(sys.argv[sys.argv.index("--par") + 1]) if "--par" in sys.argv else 6
    jobs = json.loads(batch.read_text(encoding="utf-8"))
    out, running, queue = {}, [], list(jobs)
    last_start = 0.0
    while queue or running:
        if queue and len(running) < par and time.time() - last_start >= 2.5:      # 错开启动：记录文件名按秒取
            job = queue.pop(0)
            sset = BASE_SET + ("," + job["set"] if job.get("set") else "")
            cmd = [sys.executable, str(HERE / "fitted_arm.py"), "show", "--arm", "24", "--script", f"../shows/sim/hw/{job['script']}_traj_map.json",
                   "--set", sset] + COMMON + job.get("args", [])
            env = dict(os.environ, PYTHONIOENCODING="utf-8", **job.get("env", {}))
            log = batch.with_name(f"{batch.stem}_{len(out) + len(running)}.txt")
            p = subprocess.Popen(cmd, cwd=WIN, env=env, stdin=subprocess.PIPE, stdout=open(log, "w", encoding="utf-8"), stderr=subprocess.STDOUT)
            p.stdin.write(b"yes\nyes\n")
            p.stdin.flush()
            running.append((job, p, log))
            last_start = time.time()
        for item in list(running):
            job, p, log = item
            if p.poll() is not None:
                running.remove(item)
                txt = log.read_text(encoding="utf-8", errors="replace")
                m = re.findall(r"run_show_(\d{8}_\d{6})\.csv", txt)
                end = "正常结束" if "测试完成" in txt else ("中止" if "中止" in txt else "？")
                out[job["label"]] = {"rid": m[-1] if m else None, "end": end, "exit": p.returncode}
                print(job["label"], out[job["label"]], flush=True)
        time.sleep(0.2)
    batch.with_name(batch.stem + "_out.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    for a in ("arm2", "arm4"):                     # 假手臂的会话状态：删掉 = 干净
        st = ROOT / "logs" / a / "fake" / "session_state.json"
        if st.exists():
            st.unlink()


if __name__ == "__main__":
    main()
