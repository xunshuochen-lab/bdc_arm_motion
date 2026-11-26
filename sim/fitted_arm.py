"""把拟合好的关节模型接进 arm_test.py 的假手臂位置上：上位机程序一行不改，照常算补偿、发 0x301、收回包、写记录。

    cd ../win
    python ../sim/fitted_arm.py show --arm 24 --script ../shows/sim/hw/sweep_chest_exit40_traj_map.json --set "…" …（其余参数同真机命令）

- 自动加 --fake：记录写到 logs/arm24/fake/，不碰真机，也不动真机的会话状态。
- 有模型的关节（现在只有 a2_elbow）：固件逐位复刻（fwsim.Firmware，800 Hz）+ joint_plant.StickSlipJoint；回包里的
  速度、速度环误差、积分都是复刻固件算出来的。其余关节照旧按一阶惯性跟参考（没有摩擦）。
- 模型参数：sim/plant/plant_<关节名>.json。环境变量 FITTED_POSE 选哪个姿势的标定（默认 A = 胸前；C = 打招呼）；
  FITTED_SEED 换随机数；FITTED_SET="gap_up=500,delay=0.008" 临时改几个数（试灵敏度用）。
  FITTED_FW="kp=7500000,pll_kp=30000" 临时改复刻固件的增益（kp、ki = 速度环，KP、KD = 位置环，pll_kp、pll_ki = 测速），只在模型里改。
- 走着时的输出（往上 / 往下）：扫描的角度范围里用拟合的直线；范围外用上位机自己的负载模型（重力 + 摩擦，随姿势变）平移接上。
"""
from __future__ import annotations

import ctypes
import json
import os
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "win"))
sys.path.insert(0, str(HERE))
import arm_protocol as proto  # noqa: E402
import arm_test as at  # noqa: E402
import fwsim  # noqa: E402
from joint_plant import StickSlipJoint  # noqa: E402

MODEL_DIR = HERE / "plant"
TICK = fwsim.TICK
SUB = 4


class FittedArm(at.FakeArm):
    def __init__(self, joints, stick_deg=0.0):
        super().__init__(joints, 0.0)
        self.by_id = {j.reply_id: j for j in joints}
        self.fitted = {}                      # reply_id → dict(fw, plant, acc)
        pose = os.environ.get("FITTED_POSE", "A")
        seed = int(os.environ.get("FITTED_SEED", "1"))
        over = dict(kv.split("=") for kv in os.environ.get("FITTED_SET", "").split(",") if "=" in kv)
        for j in joints:
            f = MODEL_DIR / f"plant_{j.name}.json"
            if not f.exists():
                continue
            if j.direction == -1:
                raise SystemExit(f"{j.label}：direction −1 的关节还没接模型")
            cfg = json.loads(f.read_text(encoding="utf-8"))
            prm = {**cfg["plant"], **cfg["poses"][pose].get("plant", {})}
            prm.update({k: float(v) for k, v in over.items() if k in prm})
            ff = at.load_ff_config(ROOT / "config" / f"arm{j.arm}" / "host_ff.json")[j.base_name]
            th0 = (self.angle[j.reply_id] - j.zero_raw) * j.deg_per_count
            plant = StickSlipJoint(th0, self._level_fn(j, ff, cfg["poses"][pose]), seed=seed, dt=TICK / SUB, **prm)
            fwo = {k: int(float(v)) for k, v in (kv.split("=") for kv in os.environ.get("FITTED_FW", "").split(",") if "=" in kv)}
            fw = fwsim.Firmware(fwo.get("kp", j.fw_spd_kp), fwo.get("ki", j.fw_spd_ki), fwo.get("KP", j.fw_pos_kp), fwo.get("KD", j.fw_pos_kd),
                                limit=j.i_limit, pll_kp=fwo.get("pll_kp", 20480), pll_ki=fwo.get("pll_ki", 250))
            self.fitted[j.reply_id] = dict(fw=fw, plant=plant, acc=0.0, cmd=None)
            print(f"拟合模型：{j.label}（姿势 {pose}，种子 {seed}）{prm}" + (f"，固件改动 {fwo}" if fwo else ""))

    # ---- 其它关节的实际角度（离机械零点），给负载模型用
    def _abs_deg(self, j):
        if j.reply_id in self.fitted:
            return self.fitted[j.reply_id]["plant"].th
        if j.zero_raw is None:
            return None
        if j.direction == -1:
            return -(self.angle[j.reply_id] - (-j.zero_raw) % 32768) * j.deg_per_count
        return (self.angle[j.reply_id] - j.zero_raw) * j.deg_per_count

    def _level_fn(self, j, ff, pose):
        lo, hi = pose["range"]
        (u0, u1), (d0, d1), mid = pose["up"], pose["dn"], pose["mid"]
        mates = [x for x in self.joints if x.arm == j.arm and x.reply_id != j.reply_id]

        def host(th, others):
            g = ff.static(th, others)
            return (g + ff.const_fric(1, th, others) + ff.fric_extra(th, 1, others),
                    g - ff.const_fric(-1, th, others) - ff.fric_extra(th, -1, others))

        def fn(th):
            others = {x.base_name: self._abs_deg(x) for x in mates}
            others[j.base_name] = th
            thc = min(hi, max(lo, th))
            fu, fd = u0 + u1 * (thc - mid), d0 + d1 * (thc - mid)
            if lo <= th <= hi:
                return fu, fd
            hu, hd = host(th, others)
            hcu, hcd = host(thc, others)
            return hu + (fu - hcu), hd + (fd - hcd)
        return fn

    def transmit(self, msg_ptr, count, timeout_ms=100):
        msg = msg_ptr._obj
        vals = proto.struct.unpack("<32h", bytes(msg.Data[:64]))
        now = time.perf_counter()
        dt = now - self.last
        self.last = now
        with self.lock:
            frames = {}
            for j in self.joints:
                rid = j.reply_id
                if rid in self.fitted:
                    m = self.fitted[rid]
                    fw, plant = m["fw"], m["plant"]
                    m["acc"] += min(dt, 0.25)
                    n = int(m["acc"] / TICK)
                    m["acc"] -= n * TICK
                    for _ in range(n):                      # 先按上一帧的指令走到现在
                        plant.set_levels()
                        raw_i = int(round(j.zero_raw + plant.read_deg() / j.deg_per_count)) % 32768
                        u = fw.tick(raw_i)
                        for _ in range(SUB):
                            plant.step(u)
                    self.angle[rid] = j.zero_raw + plant.th / j.deg_per_count
                    raw = int(round(j.zero_raw + plant.read_deg() / j.deg_per_count)) % 32768
                    data = proto.struct.pack("<4h", raw, fw.speed, max(-32768, min(32767, fw.err)), max(-32768, min(32767, fw.I)))
                    fw.command(vals[j.slot], vals[j.slot + 1], vals[j.slot + 2])     # 回包发出后新指令才生效
                else:
                    target = self.origin[rid] + vals[j.slot]
                    old = self.angle[rid]
                    self.angle[rid] = old + (target - old) * min(1.0, dt / 0.08)
                    spd = (self.angle[rid] - old) / max(dt, 1e-4) / 64
                    data = proto.struct.pack("<4h", int(round(self.angle[rid])) % 32768, int(max(-32768, min(32767, spd))), 0, 0)
                buf = frames.setdefault(j.rx_id, bytearray(16))
                buf[j.fb_offset:j.fb_offset + 8] = data
            stamp = int((now - self.t0) * 1e6)
            for rid, buf in frames.items():
                self.pending.append((now + 0.0008, rid, bytes(buf), stamp))
        return count

    def receive(self, buf, max_items, timeout_ms):
        deadline = time.perf_counter() + timeout_ms / 1000
        while True:
            now = time.perf_counter()
            with self.lock:
                ready = [p for p in self.pending if p[0] <= now][:max_items]
                self.pending = [p for p in self.pending if p not in ready]
            if ready or now >= deadline:
                break
            time.sleep(0.0005)
        for i, (_, rid, data, stamp) in enumerate(ready):
            buf[i].ID, buf[i].FrameType, buf[i].DLC, buf[i].TimeStamp = rid, 0x0C, 10, stamp
            ctypes.memmove(buf[i].Data, data, len(data))
        return len(ready)

    def timing_text(self):
        return "假总线 + 拟合的关节模型（sim/fitted_arm.py）"


if __name__ == "__main__":
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    at.FakeArm = FittedArm
    at.interrupt_on_signals()
    argv = [a.replace("，", ",") for a in sys.argv[1:]]
    if "--fake" not in argv:
        argv.append("--fake")
    code = at.run(at.make_parser().parse_args(argv))
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
